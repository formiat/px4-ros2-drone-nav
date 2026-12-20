//! What a station's command means to the stack (`docs/supervisor_interface.md`): each command of the interface
//! read into the text the stack takes on the operator's channel, in the map frame, or kept, denied or refused.
//! The link (`link.rs`) reads the frames these come in and writes their answers.

use mavlink::dialects::common::{COMMAND_INT_DATA, COMMAND_LONG_DATA, MavCmd, MavFrame, MavResult};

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
/// and the distance it is looked at from, as the stack takes them: the box's corners in the map frame, and after
/// them the normal of the face the station named before it, which this inspection takes with it.
fn inspect(command: &COMMAND_INT_DATA, frame: &Frame, route: &mut PatrolRoute) -> Answer {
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
    let face = route
        .face
        .take()
        .map(|[x, y, z]| format!(" {x:.3} {y:.3} {z:.3}"))
        .unwrap_or_default();
    Answer::Accepted(format!(
        "inspect {x0:.3} {y0:.3} {z0:.3} {x1:.3} {y1:.3} {z1:.3} {:.3}{face}",
        command.param4
    ))
}

/// What a station sends ahead of a mission's command (roadmap item 47). The patrol's route as its waypoints
/// arrive: the station sends each with its index and the route's number of points, then the patrol, which is
/// passed once the route is whole. The inspection's face: the normal of the face the operator means, in the map
/// frame, kept for the inspection that follows; an inspection with none kept looks at every face.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PatrolRoute {
    points: Vec<Option<[f64; 3]>>,
    face: Option<[f64; 3]>,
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

    /// The face's normal: north, east and down of the autopilot's local frame, of any length.
    fn keep_face(&mut self, command: &COMMAND_LONG_DATA, frame: &Frame) -> Answer {
        let [north, east, down] = [command.param1, command.param2, command.param3].map(f64::from);
        let length = (north * north + east * east + down * down).sqrt();
        if !(length.is_finite() && length > 0.0) {
            return Answer::Denied;
        }
        let origin = frame.local_ned_to_map(0.0, 0.0, 0.0);
        let tip = frame.local_ned_to_map(north / length, east / length, down / length);
        self.face = Some([0, 1, 2].map(|axis| tip[axis] - origin[axis]));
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

pub(crate) fn answer_int(
    command: &COMMAND_INT_DATA,
    frame: &Frame,
    route: &mut PatrolRoute,
) -> Answer {
    match command.command {
        MavCmd::MAV_CMD_DO_REPOSITION => goal(command, frame),
        MavCmd::MAV_CMD_WAYPOINT_USER_1 => route.keep(command, frame),
        MavCmd::MAV_CMD_SPATIAL_USER_2 => inspect(command, frame, route),
        _ => Answer::Unsupported,
    }
}

pub(crate) fn answer_long(
    command: &COMMAND_LONG_DATA,
    frame: &Frame,
    route: &mut PatrolRoute,
) -> Answer {
    match command.command {
        MavCmd::MAV_CMD_USER_1 => route.patrol(command),
        MavCmd::MAV_CMD_USER_2 => route.keep_face(command, frame),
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
