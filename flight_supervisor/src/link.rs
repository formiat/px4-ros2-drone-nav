//! The supervisor's MAVLink side (`docs/supervisor_interface.md`): what it reads on the autopilot's onboard link
//! and what it writes there. It is a component of the vehicle's system; the autopilot forwards between this
//! link and the station's. Every message is one of MAVLink's common set. Nothing here arms the vehicle or asks
//! the autopilot for a mode: the only message addressed to the autopilot is a parameter read.

use mavlink::dialects::common::{
    BATTERY_STATUS_DATA, COMMAND_ACK_DATA, COMMAND_INT_DATA, COMMAND_LONG_DATA, HEARTBEAT_DATA,
    MavAutopilot, MavCmd, MavFrame, MavMessage, MavModeFlag, MavParamType, MavResult, MavSeverity,
    MavState, MavType, NAMED_VALUE_INT_DATA, PARAM_REQUEST_READ_DATA, PARAM_VALUE_DATA,
    STATUSTEXT_DATA,
};
use mavlink::error::MessageReadError;
use mavlink::{MavHeader, MavlinkReader, write_v2_msg};

/// `MAV_COMP_ID_AUTOPILOT1`.
pub const AUTOPILOT_COMPONENT: u8 = 1;
/// `MAV_COMP_ID_ONBOARD_COMPUTER`: the supervisor.
pub const SUPERVISOR_COMPONENT: u8 = 191;
/// The autopilot's parameter the lost station is read by.
pub const STATION_LOSS_PARAMETER: &str = "COM_DL_LOSS_T";
/// The frames one datagram is read for: the autopilot packs a few, never this many.
const FRAMES_A_DATAGRAM: usize = 64;
/// `STATUSTEXT`'s text field.
const TEXT_CHUNK: usize = 50;

/// The autopilot's local frame against the stack's map (the launch's `px4_local_origin_*_m` and
/// `px4_to_map_m*`, as the stack's own `Px4MapFrameTransform`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub origin: [f64; 3],
    /// Row-major: the map's x and y of the autopilot's north and east.
    pub to_map: [f64; 4],
}

impl Frame {
    pub fn local_ned_to_map(&self, north_m: f64, east_m: f64, down_m: f64) -> [f64; 3] {
        [
            self.origin[0] + self.to_map[0] * north_m + self.to_map[1] * east_m,
            self.origin[1] + self.to_map[2] * north_m + self.to_map[3] * east_m,
            self.origin[2] - down_m,
        ]
    }
}

/// The supervisor's answer to a station's command.
#[derive(Clone, Debug, PartialEq)]
pub enum Answer {
    /// Understood: the text goes to the stack on the operator's channel (specification K31).
    Accepted(String),
    /// Understood and kept: a patrol's waypoint, passed with the patrol.
    Kept,
    Denied,
    Unsupported,
}

impl Answer {
    pub fn result(&self) -> MavResult {
        match self {
            Self::Accepted(_) | Self::Kept => MavResult::MAV_RESULT_ACCEPTED,
            Self::Denied => MavResult::MAV_RESULT_DENIED,
            Self::Unsupported => MavResult::MAV_RESULT_UNSUPPORTED,
        }
    }
}

/// What the supervisor reads on the link.
#[derive(Clone, Debug, PartialEq)]
pub enum Heard {
    /// The autopilot's heartbeat: armed or not, and PX4's mode.
    Autopilot { armed: bool, custom_mode: u32 },
    /// The autopilot's battery: percents left (-1: none), seconds left (0: none).
    Battery {
        remaining_percent: i8,
        time_remaining_s: i32,
    },
    /// The autopilot's `COM_DL_LOSS_T`, seconds.
    StationLossTimeout(f64),
    /// A ground station's heartbeat.
    Station,
    /// A command addressed to the supervisor, with the answer it gets; `repeat` is the sender's own word that it
    /// sends the command again (`COMMAND_LONG`'s confirmation).
    Command {
        sender: (u8, u8),
        command: MavCmd,
        repeat: bool,
        answer: Answer,
    },
}

/// A new goal in the autopilot's local frame, as the stack takes it.
fn goal(command: &COMMAND_INT_DATA, frame: &Frame) -> Answer {
    if command.frame != MavFrame::MAV_FRAME_LOCAL_NED || !command.z.is_finite() {
        return Answer::Denied;
    }
    let [x, y, z] = frame.local_ned_to_map(
        f64::from(command.x) * 1.0e-4,
        f64::from(command.y) * 1.0e-4,
        f64::from(command.z),
    );
    Answer::Accepted(format!("goal {x:.3} {y:.3} {z:.3}"))
}

/// The inspection (roadmap item 47): the object's box, its centre and half-extents in the autopilot's local frame,
/// and the distance it is looked at from, as the stack takes them: the box's corners in the map frame.
fn inspect(command: &COMMAND_INT_DATA, frame: &Frame) -> Answer {
    let half = [command.param1, command.param2, command.param3];
    if command.frame != MavFrame::MAV_FRAME_LOCAL_NED
        || !command.z.is_finite()
        || half
            .iter()
            .any(|extent| !(extent.is_finite() && *extent > 0.0))
        || !(command.param4.is_finite() && command.param4 > 0.0)
    {
        return Answer::Denied;
    }
    let centre = [
        f64::from(command.x) * 1.0e-4,
        f64::from(command.y) * 1.0e-4,
        f64::from(command.z),
    ];
    let low = frame.local_ned_to_map(
        centre[0] - f64::from(half[0]),
        centre[1] - f64::from(half[1]),
        centre[2] - f64::from(half[2]),
    );
    let high = frame.local_ned_to_map(
        centre[0] + f64::from(half[0]),
        centre[1] + f64::from(half[1]),
        centre[2] + f64::from(half[2]),
    );
    // The frame may turn or reflect an axis: each corner takes its axis's least and greatest.
    let [x0, y0, z0] = [0, 1, 2].map(|axis| low[axis].min(high[axis]));
    let [x1, y1, z1] = [0, 1, 2].map(|axis| low[axis].max(high[axis]));
    Answer::Accepted(format!(
        "inspect {x0:.3} {y0:.3} {z0:.3} {x1:.3} {y1:.3} {z1:.3} {:.3}",
        command.param4
    ))
}

/// The patrol's route as its waypoints arrive (roadmap item 47): the station sends each with its index and the
/// route's number of points, then the patrol, which is passed once the route is whole.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PatrolRoute {
    points: Vec<Option<[f64; 3]>>,
}

/// The largest route a station may give: a patrol is a few points round a place.
const PATROL_POINTS: usize = 64;

impl PatrolRoute {
    fn keep(&mut self, command: &COMMAND_INT_DATA, frame: &Frame) -> Answer {
        let (index, count) = (command.param1, command.param2);
        if command.frame != MavFrame::MAV_FRAME_LOCAL_NED
            || !command.z.is_finite()
            || index.fract() != 0.0
            || count.fract() != 0.0
            || !(1.0..=PATROL_POINTS as f32).contains(&count)
            || !(0.0..count).contains(&index)
        {
            return Answer::Denied;
        }
        // A route of another length is a new route.
        if self.points.len() != count as usize {
            self.points = vec![None; count as usize];
        }
        self.points[index as usize] = Some(frame.local_ned_to_map(
            f64::from(command.x) * 1.0e-4,
            f64::from(command.y) * 1.0e-4,
            f64::from(command.z),
        ));
        Answer::Kept
    }

    fn patrol(&self, command: &COMMAND_LONG_DATA) -> Answer {
        let (laps, period_s, count) = (command.param1, command.param2, command.param3);
        let whole: Option<Vec<[f64; 3]>> = self.points.iter().copied().collect();
        match whole {
            Some(route)
                if !route.is_empty()
                    && count == route.len() as f32
                    && laps >= 0.0
                    && laps.fract() == 0.0
                    && period_s >= 0.0
                    && period_s.is_finite() =>
            {
                let points: Vec<String> = route
                    .iter()
                    .map(|[x, y, z]| format!("{x:.3} {y:.3} {z:.3}"))
                    .collect();
                Answer::Accepted(format!(
                    "patrol {laps:.0} {period_s:.1} {}",
                    points.join(" ")
                ))
            }
            _ => Answer::Denied,
        }
    }
}

fn answer_int(command: &COMMAND_INT_DATA, frame: &Frame, route: &mut PatrolRoute) -> Answer {
    match command.command {
        MavCmd::MAV_CMD_DO_REPOSITION => goal(command, frame),
        MavCmd::MAV_CMD_WAYPOINT_USER_1 => route.keep(command, frame),
        MavCmd::MAV_CMD_SPATIAL_USER_2 => inspect(command, frame),
        _ => Answer::Unsupported,
    }
}

fn answer_long(command: &COMMAND_LONG_DATA, route: &PatrolRoute) -> Answer {
    match command.command {
        MavCmd::MAV_CMD_USER_1 => route.patrol(command),
        // Hold; "continue" says nothing of where to: the next command does.
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE if command.param1 == 0.0 => {
            Answer::Accepted("stop".to_string())
        }
        MavCmd::MAV_CMD_DO_PAUSE_CONTINUE => Answer::Denied,
        MavCmd::MAV_CMD_NAV_LAND => Answer::Accepted("land".to_string()),
        MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => Answer::Accepted("home".to_string()),
        // A goal is a position in the local frame, which only `COMMAND_INT` names.
        MavCmd::MAV_CMD_DO_REPOSITION => Answer::Denied,
        _ => Answer::Unsupported,
    }
}

fn interpret(
    header: MavHeader,
    message: &MavMessage,
    system_id: u8,
    frame: &Frame,
    route: &mut PatrolRoute,
) -> Option<Heard> {
    let from_autopilot =
        header.system_id == u32::from(system_id) && header.component_id == AUTOPILOT_COMPONENT;
    let sender = (u8::try_from(header.system_id).ok()?, header.component_id);
    let to_supervisor = |target_system: u8, target_component: u8| {
        target_system == system_id && target_component == SUPERVISOR_COMPONENT
    };
    match message {
        MavMessage::HEARTBEAT(heartbeat) if from_autopilot => Some(Heard::Autopilot {
            armed: heartbeat
                .base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
            custom_mode: heartbeat.custom_mode,
        }),
        MavMessage::HEARTBEAT(heartbeat) if heartbeat.mavtype == MavType::MAV_TYPE_GCS => {
            Some(Heard::Station)
        }
        MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            id: 0,
            battery_remaining,
            time_remaining,
            ..
        }) if from_autopilot => Some(Heard::Battery {
            remaining_percent: *battery_remaining,
            time_remaining_s: *time_remaining,
        }),
        MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_id,
            param_value,
            param_type,
            ..
        }) if from_autopilot && param_id.to_str() == Ok(STATION_LOSS_PARAMETER) => {
            // PX4 carries an integer parameter as the integer's bytes in the float field.
            Some(Heard::StationLossTimeout(match param_type {
                MavParamType::MAV_PARAM_TYPE_INT32 => {
                    f64::from(i32::from_le_bytes(param_value.to_le_bytes()))
                }
                _ => f64::from(*param_value),
            }))
        }
        MavMessage::COMMAND_INT(command)
            if to_supervisor(command.target_system, command.target_component) =>
        {
            Some(Heard::Command {
                sender,
                command: command.command,
                repeat: false,
                answer: answer_int(command, frame, route),
            })
        }
        MavMessage::COMMAND_LONG(command)
            if to_supervisor(command.target_system, command.target_component) =>
        {
            Some(Heard::Command {
                sender,
                command: command.command,
                repeat: command.confirmation > 0,
                answer: answer_long(command, route),
            })
        }
        _ => None,
    }
}

/// What a datagram of the link says to the supervisor of system `system_id`, a patrol's waypoints kept in `route`.
/// Frames it cannot parse (a message outside the common set, a broken one) are passed over.
pub fn read(datagram: &[u8], system_id: u8, frame: &Frame, route: &mut PatrolRoute) -> Vec<Heard> {
    let mut reader = MavlinkReader::new(datagram);
    let mut heard = Vec::new();
    for _ in 0..FRAMES_A_DATAGRAM {
        match reader.read_any_message::<MavMessage>() {
            Ok((header, message)) => {
                heard.extend(interpret(header, &message, system_id, frame, route))
            }
            Err(MessageReadError::Io(_)) => break,
            Err(MessageReadError::Parse(_)) => {}
        }
    }
    heard
}

/// The supervisor's own frames, in the order it sends them.
pub struct Sender {
    system_id: u8,
    sequence: u8,
    text_id: u16,
}

impl Sender {
    pub fn new(system_id: u8) -> Self {
        Self {
            system_id,
            sequence: 0,
            text_id: 0,
        }
    }

    fn frame(&mut self, message: &MavMessage) -> Vec<u8> {
        let header = MavHeader {
            system_id: u32::from(self.system_id),
            component_id: SUPERVISOR_COMPONENT,
            sequence: self.sequence,
        };
        self.sequence = self.sequence.wrapping_add(1);
        let mut bytes = Vec::new();
        write_v2_msg(&mut bytes, header, message).expect("a frame is written to memory");
        bytes
    }

    /// The supervisor's heartbeat: alive, and how grave the declared rung is. `armed` is what the autopilot's
    /// own heartbeat says, `None` while it has not been heard.
    pub fn heartbeat(&mut self, rung: u8, armed: Option<bool>) -> Vec<u8> {
        let system_status = match (rung, armed) {
            (0, Some(false)) => MavState::MAV_STATE_STANDBY,
            (0, _) => MavState::MAV_STATE_ACTIVE,
            (1, _) => MavState::MAV_STATE_CRITICAL,
            _ => MavState::MAV_STATE_EMERGENCY,
        };
        self.frame(&MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: MavModeFlag::empty(),
            system_status,
            mavlink_version: 3,
        }))
    }

    /// The one message the supervisor addresses to the autopilot: the read of `COM_DL_LOSS_T`.
    pub fn station_loss_request(&mut self) -> Vec<u8> {
        self.frame(&MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
            param_index: -1,
            target_system: self.system_id,
            target_component: AUTOPILOT_COMPONENT,
            param_id: STATION_LOSS_PARAMETER.into(),
        }))
    }

    pub fn acknowledgement(&mut self, to: (u8, u8), command: MavCmd, result: MavResult) -> Vec<u8> {
        self.frame(&MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
            target_system: to.0,
            target_component: to.1,
            ..Default::default()
        }))
    }

    /// `rung` or `cause`, for a station that reads numbers.
    pub fn named_value(&mut self, time_boot_ms: u32, name: &str, value: i32) -> Vec<u8> {
        self.frame(&MavMessage::NAMED_VALUE_INT(NAMED_VALUE_INT_DATA {
            time_boot_ms,
            value,
            name: name.into(),
        }))
    }

    /// A line of text for the station, in as many `STATUSTEXT` chunks as it takes: the chunks of one line share
    /// an id, and a line that fills its last chunk is ended by an empty one, as MAVLink 2 has it.
    pub fn status_text(&mut self, severity: MavSeverity, text: &str) -> Vec<Vec<u8>> {
        let text: String = text
            .chars()
            .map(|c| if c.is_ascii() { c } else { '?' })
            .collect();
        if text.len() <= TEXT_CHUNK {
            return vec![self.frame(&MavMessage::STATUSTEXT(STATUSTEXT_DATA {
                severity,
                text: text.as_str().into(),
                ..Default::default()
            }))];
        }
        self.text_id = self.text_id.checked_add(1).unwrap_or(1);
        let mut chunks: Vec<&str> = (0..text.len())
            .step_by(TEXT_CHUNK)
            .map(|start| &text[start..text.len().min(start + TEXT_CHUNK)])
            .collect();
        if text.len().is_multiple_of(TEXT_CHUNK) {
            chunks.push("");
        }
        let id = self.text_id;
        chunks
            .into_iter()
            .zip(0u8..)
            .map(|(chunk, chunk_seq)| {
                self.frame(&MavMessage::STATUSTEXT(STATUSTEXT_DATA {
                    severity,
                    text: chunk.into(),
                    id,
                    chunk_seq,
                }))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const URBAN: Frame = Frame {
        origin: [54.0, 54.0, 0.0],
        to_map: [1.0, 0.0, 0.0, 1.0],
    };

    fn frame_from(system_id: u8, component_id: u8, message: &MavMessage) -> Vec<u8> {
        let mut bytes = Vec::new();
        let header = MavHeader {
            system_id: u32::from(system_id),
            component_id,
            sequence: 0,
        };
        write_v2_msg(&mut bytes, header, message).unwrap();
        bytes
    }

    fn long(command: MavCmd, param1: f32, confirmation: u8) -> MavMessage {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command,
            param1,
            confirmation,
            target_system: 1,
            target_component: SUPERVISOR_COMPONENT,
            ..Default::default()
        })
    }

    fn reposition(frame: MavFrame, north_m: f64, east_m: f64, down_m: f32) -> MavMessage {
        MavMessage::COMMAND_INT(COMMAND_INT_DATA {
            command: MavCmd::MAV_CMD_DO_REPOSITION,
            frame,
            x: (north_m * 1.0e4) as i32,
            y: (east_m * 1.0e4) as i32,
            z: down_m,
            target_system: 1,
            target_component: SUPERVISOR_COMPONENT,
            ..Default::default()
        })
    }

    fn answer_to(message: &MavMessage) -> Answer {
        match read(
            &frame_from(255, 190, message),
            1,
            &URBAN,
            &mut PatrolRoute::default(),
        )
        .as_slice()
        {
            [
                Heard::Command {
                    sender: (255, 190),
                    answer,
                    ..
                },
            ] => answer.clone(),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn the_operators_four_commands_are_read_and_passed_in_the_map_frame() {
        assert_eq!(
            answer_to(&long(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 0.0, 0)),
            Answer::Accepted("stop".to_string())
        );
        assert_eq!(
            answer_to(&long(MavCmd::MAV_CMD_NAV_LAND, 0.0, 0)),
            Answer::Accepted("land".to_string())
        );
        assert_eq!(
            answer_to(&long(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0)),
            Answer::Accepted("home".to_string())
        );
        // Nine metres north, thirty west, twelve up of the local origin.
        assert_eq!(
            answer_to(&reposition(
                MavFrame::MAV_FRAME_LOCAL_NED,
                9.0,
                -30.1,
                -12.6
            )),
            Answer::Accepted("goal 63.000 23.900 12.600".to_string())
        );
        // A world whose map exchanges the autopilot's north and east.
        let swapped = Frame {
            origin: [10.0, 20.0, 1.0],
            to_map: [0.0, 1.0, 1.0, 0.0],
        };
        assert_eq!(swapped.local_ned_to_map(2.0, 3.0, -4.0), [13.0, 22.0, 5.0]);
    }

    #[test]
    fn what_is_not_a_command_of_the_interface_is_refused() {
        assert_eq!(
            answer_to(&long(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 1.0, 0)),
            Answer::Denied
        );
        assert_eq!(
            answer_to(&reposition(MavFrame::MAV_FRAME_GLOBAL, 9.0, 3.0, -12.0)),
            Answer::Denied
        );
        assert_eq!(
            answer_to(&reposition(
                MavFrame::MAV_FRAME_LOCAL_NED,
                9.0,
                3.0,
                f32::NAN
            )),
            Answer::Denied
        );
        assert_eq!(
            answer_to(&long(MavCmd::MAV_CMD_DO_REPOSITION, 0.0, 0)),
            Answer::Denied
        );
        // Never an arming, a mode or a takeoff (specification K29).
        for command in [
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            MavCmd::MAV_CMD_DO_SET_MODE,
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            MavCmd::MAV_CMD_DO_FLIGHTTERMINATION,
        ] {
            assert_eq!(answer_to(&long(command, 1.0, 0)), Answer::Unsupported);
        }
        let mut survey = reposition(MavFrame::MAV_FRAME_LOCAL_NED, 9.0, 3.0, -12.0);
        if let MavMessage::COMMAND_INT(command) = &mut survey {
            command.command = MavCmd::MAV_CMD_SPATIAL_USER_1;
        }
        assert_eq!(answer_to(&survey), Answer::Unsupported);
        // A patrol before its route is whole.
        assert_eq!(
            answer_to(&long(MavCmd::MAV_CMD_USER_1, 1.0, 0)),
            Answer::Denied
        );
    }

    // Roadmap item 47: the route's waypoints kept as they arrive, the patrol passed once the route is whole, in
    // the map frame.
    #[test]
    fn a_patrol_is_passed_once_its_route_is_whole() {
        let mut route = PatrolRoute::default();
        let mut say = |message: &MavMessage| match read(
            &frame_from(255, 190, message),
            1,
            &URBAN,
            &mut route,
        )
        .as_slice()
        {
            [Heard::Command { answer, .. }] => answer.clone(),
            other => panic!("{other:?}"),
        };
        let waypoint = |index: f32, count: f32, north_m: f64, east_m: f64| {
            let mut message = reposition(MavFrame::MAV_FRAME_LOCAL_NED, north_m, east_m, -2.0);
            if let MavMessage::COMMAND_INT(command) = &mut message {
                command.command = MavCmd::MAV_CMD_WAYPOINT_USER_1;
                command.param1 = index;
                command.param2 = count;
            }
            message
        };
        let patrol = |laps: f32, period_s: f32, count: f32| {
            MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
                param1: laps,
                param2: period_s,
                param3: count,
                command: MavCmd::MAV_CMD_USER_1,
                target_system: 1,
                target_component: SUPERVISOR_COMPONENT,
                ..Default::default()
            })
        };
        assert_eq!(say(&waypoint(0.0, 2.0, 9.0, 3.0)), Answer::Kept);
        assert_eq!(say(&patrol(3.0, 0.0, 2.0)), Answer::Denied);
        assert_eq!(say(&waypoint(2.0, 2.0, 1.0, 1.0)), Answer::Denied);
        assert_eq!(say(&waypoint(1.0, 2.0, 0.0, 0.0)), Answer::Kept);
        assert_eq!(say(&patrol(3.0, 0.0, 3.0)), Answer::Denied);
        assert_eq!(say(&patrol(2.5, 0.0, 2.0)), Answer::Denied);
        let Answer::Accepted(text) = say(&patrol(3.0, 120.0, 2.0)) else {
            panic!("the whole route's patrol");
        };
        let [first, second] = [
            URBAN.local_ned_to_map(9.0, 3.0, -2.0),
            URBAN.local_ned_to_map(0.0, 0.0, -2.0),
        ];
        assert_eq!(
            text,
            format!(
                "patrol 3 120.0 {:.3} {:.3} {:.3} {:.3} {:.3} {:.3}",
                first[0], first[1], first[2], second[0], second[1], second[2]
            )
        );
    }

    // The inspection: the box's corners in the map frame and the distance; a box without extent, a distance not
    // above zero or another frame is denied.
    #[test]
    fn an_inspection_is_passed_as_its_boxs_corners_in_the_map_frame() {
        let inspection = |frame: MavFrame, half: [f32; 3], distance_m: f32| {
            let mut message = reposition(frame, 9.0, 3.0, -12.0);
            if let MavMessage::COMMAND_INT(command) = &mut message {
                command.command = MavCmd::MAV_CMD_SPATIAL_USER_2;
                [command.param1, command.param2, command.param3] = half;
                command.param4 = distance_m;
            }
            message
        };
        // Down is the map's up reversed: the box's top (down -14) is its greatest height.
        let low = URBAN.local_ned_to_map(6.0, 2.25, -10.0);
        let high = URBAN.local_ned_to_map(12.0, 3.75, -14.0);
        assert_eq!(
            answer_to(&inspection(
                MavFrame::MAV_FRAME_LOCAL_NED,
                [3.0, 0.75, 2.0],
                1.5
            )),
            Answer::Accepted(format!(
                "inspect {:.3} {:.3} {:.3} {:.3} {:.3} {:.3} 1.500",
                low[0], low[1], low[2], high[0], high[1], high[2]
            ))
        );
        for (frame, half, distance_m) in [
            (MavFrame::MAV_FRAME_GLOBAL, [3.0, 0.75, 2.0], 1.5),
            (MavFrame::MAV_FRAME_LOCAL_NED, [3.0, 0.0, 2.0], 1.5),
            (MavFrame::MAV_FRAME_LOCAL_NED, [3.0, 0.75, 2.0], 0.0),
            (MavFrame::MAV_FRAME_LOCAL_NED, [3.0, 0.75, f32::NAN], 1.5),
        ] {
            assert_eq!(
                answer_to(&inspection(frame, half, distance_m)),
                Answer::Denied
            );
        }
    }

    #[test]
    fn a_command_for_another_component_is_not_the_supervisors() {
        let mut land = long(MavCmd::MAV_CMD_NAV_LAND, 0.0, 0);
        if let MavMessage::COMMAND_LONG(command) = &mut land {
            command.target_component = AUTOPILOT_COMPONENT;
        }
        assert_eq!(
            read(
                &frame_from(255, 190, &land),
                1,
                &URBAN,
                &mut PatrolRoute::default()
            ),
            []
        );
        if let MavMessage::COMMAND_LONG(command) = &mut land {
            command.target_component = 0;
        }
        assert_eq!(
            read(
                &frame_from(255, 190, &land),
                1,
                &URBAN,
                &mut PatrolRoute::default()
            ),
            []
        );
    }

    #[test]
    fn a_repeated_command_says_so() {
        let heard = read(
            &frame_from(255, 190, &long(MavCmd::MAV_CMD_NAV_LAND, 0.0, 2)),
            1,
            &URBAN,
            &mut PatrolRoute::default(),
        );
        assert!(matches!(
            heard.as_slice(),
            [Heard::Command { repeat: true, .. }]
        ));
    }

    #[test]
    fn the_autopilot_and_the_station_are_read_from_one_datagram() {
        let armed = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 393_216,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
                | MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            ..Default::default()
        });
        let station = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_GCS,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            ..Default::default()
        });
        let battery = MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            battery_remaining: 87,
            time_remaining: 0,
            ..Default::default()
        });
        let timeout = MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
            param_id: STATION_LOSS_PARAMETER.into(),
            param_value: f32::from_le_bytes(10i32.to_le_bytes()),
            param_type: MavParamType::MAV_PARAM_TYPE_INT32,
            ..Default::default()
        });
        let mut datagram = frame_from(1, AUTOPILOT_COMPONENT, &armed);
        datagram.extend(frame_from(255, 190, &station));
        datagram.extend(b"noise between frames");
        datagram.extend(frame_from(1, AUTOPILOT_COMPONENT, &battery));
        datagram.extend(frame_from(1, AUTOPILOT_COMPONENT, &timeout));
        // Another vehicle's autopilot is not this one's.
        datagram.extend(frame_from(2, AUTOPILOT_COMPONENT, &armed));
        assert_eq!(
            read(&datagram, 1, &URBAN, &mut PatrolRoute::default()),
            [
                Heard::Autopilot {
                    armed: true,
                    custom_mode: 393_216
                },
                Heard::Station,
                Heard::Battery {
                    remaining_percent: 87,
                    time_remaining_s: 0
                },
                Heard::StationLossTimeout(10.0),
            ]
        );
    }

    fn sent(frame: &[u8]) -> (MavHeader, MavMessage) {
        MavlinkReader::new(frame)
            .read_any_message::<MavMessage>()
            .unwrap()
    }

    #[test]
    fn the_supervisor_writes_its_state_and_asks_the_autopilot_one_parameter() {
        let mut sender = Sender::new(1);
        let (header, heartbeat) = sent(&sender.heartbeat(0, Some(false)));
        assert_eq!(
            (header.system_id, header.component_id),
            (1, SUPERVISOR_COMPONENT)
        );
        let MavMessage::HEARTBEAT(heartbeat) = heartbeat else {
            panic!()
        };
        assert_eq!(heartbeat.mavtype, MavType::MAV_TYPE_ONBOARD_CONTROLLER);
        assert_eq!(heartbeat.system_status, MavState::MAV_STATE_STANDBY);
        // Nothing in its heartbeat says "armed": the supervisor is not the vehicle.
        assert!(heartbeat.base_mode.is_empty());
        for (rung, armed, status) in [
            (0, None, MavState::MAV_STATE_ACTIVE),
            (0, Some(true), MavState::MAV_STATE_ACTIVE),
            (1, Some(true), MavState::MAV_STATE_CRITICAL),
            (2, Some(true), MavState::MAV_STATE_EMERGENCY),
            (3, Some(false), MavState::MAV_STATE_EMERGENCY),
        ] {
            let (_, MavMessage::HEARTBEAT(heartbeat)) = sent(&sender.heartbeat(rung, armed)) else {
                panic!()
            };
            assert_eq!(heartbeat.system_status, status);
        }
        let (header, MavMessage::PARAM_REQUEST_READ(request)) =
            sent(&sender.station_loss_request())
        else {
            panic!()
        };
        assert_eq!(header.sequence, 6);
        assert_eq!(
            (
                request.target_system,
                request.target_component,
                request.param_index
            ),
            (1, AUTOPILOT_COMPONENT, -1)
        );
        assert_eq!(request.param_id.to_str(), Ok("COM_DL_LOSS_T"));
        let (_, MavMessage::COMMAND_ACK(acknowledgement)) = sent(&sender.acknowledgement(
            (255, 190),
            MavCmd::MAV_CMD_NAV_LAND,
            MavResult::MAV_RESULT_ACCEPTED,
        )) else {
            panic!()
        };
        assert_eq!(
            (
                acknowledgement.target_system,
                acknowledgement.target_component
            ),
            (255, 190)
        );
        let (_, MavMessage::NAMED_VALUE_INT(value)) = sent(&sender.named_value(1500, "rung", 2))
        else {
            panic!()
        };
        assert_eq!(
            (value.name.to_str(), value.value, value.time_boot_ms),
            (Ok("rung"), 2, 1500)
        );
    }

    fn texts(frames: &[Vec<u8>]) -> Vec<(u16, u8, String)> {
        frames
            .iter()
            .map(|frame| match sent(frame).1 {
                MavMessage::STATUSTEXT(text) => (
                    text.id,
                    text.chunk_seq,
                    text.text.to_str().unwrap().to_string(),
                ),
                other => panic!("{other:?}"),
            })
            .collect()
    }

    #[test]
    fn a_line_of_text_goes_in_as_many_chunks_as_it_takes() {
        let mut sender = Sender::new(1);
        let short = "FLIGHT_SUPERVISOR rung=1 cause=planner";
        assert_eq!(
            texts(&sender.status_text(MavSeverity::MAV_SEVERITY_CRITICAL, short)),
            [(0, 0, short.to_string())]
        );
        let long = "GOAL_UNREACHABLE trigger=main_battery goal=(63.000,23.900,12.600) start=(54.000,54.000,2.000)";
        let chunks = texts(&sender.status_text(MavSeverity::MAV_SEVERITY_INFO, long));
        assert_eq!(chunks.len(), 2);
        assert_eq!(
            chunks
                .iter()
                .map(|chunk| (chunk.0, chunk.1))
                .collect::<Vec<_>>(),
            [(1, 0), (1, 1)]
        );
        assert_eq!(
            chunks
                .iter()
                .map(|chunk| chunk.2.as_str())
                .collect::<String>(),
            long
        );
        // A line that fills its last chunk is ended by an empty one.
        let full = "x".repeat(100);
        let chunks = texts(&sender.status_text(MavSeverity::MAV_SEVERITY_INFO, &full));
        assert_eq!(
            chunks.iter().map(|chunk| chunk.2.len()).collect::<Vec<_>>(),
            [50, 50, 0]
        );
        assert_eq!(chunks[2].0, 2);
    }
}
