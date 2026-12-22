//! The flight supervisor's process (roadmap item 44, specification K104; `docs/flight_supervisor.md`). One
//! executable, the same in the simulation and on board: it hears the planner, the offboard, the obstacle memory,
//! the position source and the mission monitor, declares the failsafe ladder's rung their silence asks for, reads
//! the autopilot on its onboard MAVLink link and speaks there with a station through the autopilot's forwarding
//! (`docs/supervisor_interface.md`). Where the launch gives a safety area it reads the autopilot's local position
//! against it and declares the ladder's rung for a vehicle outside it (K131). It sends the autopilot its own
//! heartbeat and one parameter read: no arming and no mode (K29).

use std::net::{SocketAddr, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use flight_supervisor::area::{AreaWatch, SafetyArea};
use flight_supervisor::battery::{MainBattery, turns_home};
use flight_supervisor::ladder::{
    Cause, Declaration, Process, declare, monitor_watched_after, with_area,
};
use flight_supervisor::link::{self, Answer, Frame, Heard, PatrolRoute, Sender};
use flight_supervisor::returns::{REPEAT_AFTER_S, returning_after, station_lost};
use mavlink::dialects::common::{MavCmd, MavSeverity};
use rclrs::{
    Context, CreateBasicExecutor, IntoPrimitiveOptions, Node, Publisher, RclrsErrorFilter,
    SpinOptions, ToLogParams, log,
};
use ros_env::builtin_interfaces::msg::Time;
use ros_env::drone_city_nav::msg::{FlightSupervisorState, ObstacleMemoryStatus};
use ros_env::px4_msgs::msg::{VehicleLocalPosition, VehicleOdometry};
use ros_env::std_msgs::msg::{Bool, Float64, String as Text};

/// The ladder is evaluated this often,
const EVALUATION_PERIOD: Duration = Duration::from_millis(50);
/// declared this often and at once on a change,
const DECLARATION_PERIOD_NS: i64 = 250_000_000;
/// and told to the station this often, with the supervisor's heartbeat.
const LINK_PERIOD_NS: i64 = 1_000_000_000;

/// A signal asked the process to end; the next evaluation halts the executor and `main` returns.
static ENDING: AtomicBool = AtomicBool::new(false);

extern "C" fn end(_signal: libc::c_int) {
    ENDING.store(true, Ordering::Relaxed);
}

fn seconds(nanoseconds: i64) -> f64 {
    nanoseconds as f64 * 1.0e-9
}

struct Supervisor {
    node: Node,
    state: Publisher<FlightSupervisorState>,
    operator: Publisher<Text>,
    socket: UdpSocket,
    /// Where the autopilot's onboard link speaks from, by its last datagram.
    autopilot: Option<SocketAddr>,
    sender: Sender,
    system_id: u8,
    frame: Frame,
    /// When each watched process was last heard, by `Process::ALL`, on the node clock.
    heard_ns: [Option<i64>; 5],
    /// The safety area and the vehicle's place against it, where the launch gave one (specification K131).
    area: Option<AreaWatch>,
    declared: Declaration,
    declared_ns: i64,
    /// When the law was last evaluated.
    evaluated_ns: i64,
    link_ns: i64,
    armed: Option<bool>,
    custom_mode: u32,
    battery: MainBattery,
    way_home_s: Option<f64>,
    station_heard_ns: Option<i64>,
    station_loss_timeout_s: Option<f64>,
    /// The mission is on its way home, by its own events.
    returning: bool,
    /// The mission monitor's silence counts: not after the landing it reported, by the same events.
    monitor_watched: bool,
    /// The last `home` said to the stack: when, and why.
    home_said: Option<(i64, &'static str)>,
    /// The last command passed to the stack, with its sender.
    passed: Option<((u8, u8), MavCmd)>,
    /// The patrol's waypoints as the station sends them (roadmap item 47).
    patrol_route: PatrolRoute,
}

impl Supervisor {
    fn now_ns(&self) -> i64 {
        self.node.get_clock().now().nsec
    }

    fn hear(&mut self, process: Process) {
        // The simulation's clock reads nought until its first message: a heartbeat stamped then would be
        // seconds of silence a moment later.
        let now_ns = self.now_ns();
        if now_ns > 0 {
            self.heard_ns[process as usize] = Some(now_ns);
        }
    }

    /// The autopilot's local position, the one it flies by: read against the safety area in the map's frame.
    /// A sample the autopilot does not hold valid is no position.
    fn on_position(&mut self, position: &VehicleLocalPosition) {
        let now_ns = self.now_ns();
        let Some(area) = self.area.as_mut() else {
            return;
        };
        if now_ns > 0 && position.xy_valid && position.z_valid {
            area.on_position(
                self.frame.local_ned_to_map(
                    f64::from(position.x),
                    f64::from(position.y),
                    f64::from(position.z),
                ),
                now_ns,
            );
        }
    }

    fn send(&self, frame: &[u8]) {
        if let Some(autopilot) = self.autopilot {
            // A datagram that does not leave is a message lost, as any on a link.
            let _ = self.socket.send_to(frame, autopilot);
        }
    }

    fn say(&mut self, severity: MavSeverity, text: &str) {
        for frame in self.sender.status_text(severity, text) {
            self.send(&frame);
        }
    }

    /// A command to the stack, on the operator's channel (specification K31).
    fn pass(&self, command: &str) {
        let _ = self.operator.publish(&Text {
            data: command.to_string(),
        });
    }

    /// One of the mission's events (specification K26): it tells whether the vehicle is on its way home and
    /// whether the monitor's silence still counts, and goes on to the station.
    fn on_event(&mut self, event: &str) {
        self.returning = returning_after(event, self.returning);
        self.monitor_watched = monitor_watched_after(event, self.monitor_watched);
        if !self.monitor_watched {
            self.heard_ns[Process::MissionMonitor as usize] = None;
        }
        let grave = event.starts_with("EMERGENCY_LANDING started=true")
            || event.starts_with("VEHICLE_DESTROYED");
        self.say(
            if grave {
                MavSeverity::MAV_SEVERITY_CRITICAL
            } else {
                MavSeverity::MAV_SEVERITY_INFO
            },
            event,
        );
    }

    fn on_heard(&mut self, heard: Heard, now_ns: i64) {
        match heard {
            Heard::Autopilot { armed, custom_mode } => {
                if self.armed != Some(armed) || self.custom_mode != custom_mode {
                    log!(
                        self.node.info(),
                        "FLIGHT_SUPERVISOR autopilot armed={armed} custom_mode={custom_mode:#010x}"
                    );
                }
                self.armed = Some(armed);
                self.custom_mode = custom_mode;
            }
            Heard::Battery {
                remaining_percent,
                time_remaining_s,
            } => self
                .battery
                .observe(seconds(now_ns), remaining_percent, time_remaining_s),
            Heard::StationLossTimeout(timeout_s) => {
                if self.station_loss_timeout_s != Some(timeout_s) {
                    log!(
                        self.node.info(),
                        "FLIGHT_SUPERVISOR station_loss_timeout_s={timeout_s}"
                    );
                }
                self.station_loss_timeout_s = Some(timeout_s);
            }
            Heard::Station => {
                if self.station_heard_ns.is_none() {
                    log!(self.node.info(), "FLIGHT_SUPERVISOR station=heard");
                }
                self.station_heard_ns = Some(now_ns);
            }
            Heard::Command {
                sender,
                command,
                repeat,
                answer,
            } => {
                // A copy of the command last passed is acknowledged again and not passed on twice.
                let copy = repeat && self.passed == Some((sender, command));
                if let Answer::Accepted(text) = &answer
                    && !copy
                {
                    self.pass(text);
                    self.passed = Some((sender, command));
                }
                let acknowledgement = self
                    .sender
                    .acknowledgement(sender, command, answer.result());
                self.send(&acknowledgement);
                log!(
                    self.node.warn(),
                    "FLIGHT_SUPERVISOR command={command:?} from={}/{} copy={copy} answer={answer:?}",
                    sender.0,
                    sender.1
                );
            }
        }
    }

    fn read_link(&mut self, now_ns: i64) {
        let mut datagram = [0u8; 4096];
        while let Ok((length, from)) = self.socket.recv_from(&mut datagram) {
            self.autopilot = Some(from);
            for heard in link::read(
                &datagram[..length],
                self.system_id,
                &self.frame,
                &mut self.patrol_route,
            ) {
                self.on_heard(heard, now_ns);
            }
        }
    }

    /// The returns that are the supervisor's own (specification K32, K104): said as the operator's `home` to a
    /// mission not yet on its way, and again while the mission has not answered.
    fn turn_home(&mut self, now_ns: i64) {
        let station_silence_s = self
            .station_heard_ns
            .map(|heard_ns| seconds(now_ns - heard_ns));
        let cause = if station_lost(station_silence_s, self.station_loss_timeout_s) {
            "station_lost"
        } else if self
            .way_home_s
            .is_some_and(|way_home_s| turns_home(self.battery.time_left_s(), way_home_s))
        {
            "main_battery"
        } else {
            self.home_said = None;
            return;
        };
        if self.returning
            || self
                .home_said
                .is_some_and(|(said_ns, _)| seconds(now_ns - said_ns) < REPEAT_AFTER_S)
        {
            return;
        }
        self.pass(&format!("home {cause}"));
        if self.home_said.is_none_or(|(_, said)| said != cause) {
            let text = format!("FLIGHT_SUPERVISOR command=home cause={cause}");
            log!(self.node.warn(), "{text}");
            self.say(MavSeverity::MAV_SEVERITY_CRITICAL, &text);
        }
        self.home_said = Some((now_ns, cause));
    }

    fn tick(&mut self) {
        if ENDING.load(Ordering::Relaxed) {
            self.node.commands().halt_spinning();
            return;
        }
        let now_ns = self.now_ns();
        // What the supervisor could not hear it does not count as silence: after a stall of its own longer than
        // its declaration period (r2918's replay with the supervisor stopped for 8 s: every process declared
        // lost for 0.2 s, until the heartbeats that had waited were read) the processes and the station are as
        // lately heard as they were before it, and their silence is measured on from there.
        let deaf_ns = now_ns - self.evaluated_ns;
        if self.evaluated_ns > 0 && deaf_ns > DECLARATION_PERIOD_NS {
            for heard_ns in self
                .heard_ns
                .iter_mut()
                .chain([&mut self.station_heard_ns])
                .flatten()
            {
                *heard_ns += deaf_ns;
            }
            if let Some(area) = self.area.as_mut() {
                area.stalled(deaf_ns);
            }
            log!(
                self.node.warn(),
                "FLIGHT_SUPERVISOR stalled_s={:.2}",
                seconds(deaf_ns)
            );
        }
        self.evaluated_ns = now_ns;
        self.read_link(now_ns);

        let silence_s = self
            .heard_ns
            .map(|heard_ns| heard_ns.map(|heard_ns| seconds(now_ns - heard_ns)));
        let outside_s = self.area.and_then(|area| area.outside_s(now_ns));
        let declaration = with_area(declare(&silence_s), outside_s);
        let changed = declaration != self.declared;
        // A clock that went back (a record played again) is no reason to fall silent.
        if changed
            || now_ns - self.declared_ns >= DECLARATION_PERIOD_NS
            || now_ns < self.declared_ns
        {
            let _ = self.state.publish(&FlightSupervisorState {
                stamp: Time {
                    sec: (now_ns / 1_000_000_000) as i32,
                    nanosec: (now_ns % 1_000_000_000) as u32,
                },
                rung: declaration.rung,
                cause: declaration.cause.map_or(0, Cause::code),
            });
            self.declared_ns = now_ns;
        }
        if changed {
            self.declared = declaration;
            let text = declaration.cause.map_or_else(
                || "FLIGHT_SUPERVISOR rung=0 cause=none".to_string(),
                |cause| match cause {
                    Cause::Process(process) => format!(
                        "FLIGHT_SUPERVISOR rung={} cause={} silent_s={:.2}",
                        declaration.rung,
                        process.name(),
                        silence_s[process as usize].unwrap_or(0.0)
                    ),
                    Cause::Area => format!(
                        "FLIGHT_SUPERVISOR rung={} cause={} outside_s={:.2}",
                        declaration.rung,
                        cause.name(),
                        outside_s.unwrap_or(0.0)
                    ),
                },
            );
            if declaration.rung > 0 {
                log!(self.node.error(), "{text}");
                self.say(MavSeverity::MAV_SEVERITY_CRITICAL, &text);
            } else {
                log!(self.node.warn(), "{text}");
                self.say(MavSeverity::MAV_SEVERITY_INFO, &text);
            }
        }

        self.turn_home(now_ns);

        if changed || now_ns - self.link_ns >= LINK_PERIOD_NS || now_ns < self.link_ns {
            let time_boot_ms = (now_ns / 1_000_000) as u32;
            let rung = self.declared.rung;
            let cause = self.declared.cause.map_or(0, Cause::code);
            let mut frames = vec![
                self.sender
                    .named_value(time_boot_ms, "rung", i32::from(rung)),
                self.sender
                    .named_value(time_boot_ms, "cause", i32::from(cause)),
            ];
            if !changed {
                self.link_ns = now_ns;
                frames.push(self.sender.heartbeat(rung, self.armed));
                if self.station_loss_timeout_s.is_none() {
                    frames.push(self.sender.station_loss_request());
                }
            }
            for frame in frames {
                self.send(&frame);
            }
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // The launch ends its processes with SIGINT, which a process started from a shell's background job inherits
    // ignored, and rclrs installs no handler of its own.
    // SAFETY: the handler stores to an atomic and does nothing else.
    unsafe {
        libc::signal(
            libc::SIGINT,
            end as extern "C" fn(libc::c_int) as libc::sighandler_t,
        );
        libc::signal(
            libc::SIGTERM,
            end as extern "C" fn(libc::c_int) as libc::sighandler_t,
        );
    }
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("flight_supervisor")?;
    let number = |name: &str, default: f64| -> Result<f64, Box<dyn std::error::Error>> {
        Ok(node
            .declare_parameter(name)
            .default(default)
            .mandatory()?
            .get())
    };
    // The autopilot's local frame against the map, by the parameters the stack's own nodes take.
    let frame = Frame {
        origin: [
            number("px4_local_origin_x_m", 54.0)?,
            number("px4_local_origin_y_m", 54.0)?,
            number("px4_local_origin_z_m", 0.0)?,
        ],
        to_map: [
            number("px4_to_map_m00", 1.0)?,
            number("px4_to_map_m01", 0.0)?,
            number("px4_to_map_m10", 0.0)?,
            number("px4_to_map_m11", 1.0)?,
        ],
    };
    // The safety area, a box in the map's frame (specification K131): the launch gives its six numbers from the
    // scenario, and with none there is no area.
    let area = SafetyArea::new(
        [
            number("safety_area_minimum_x_m", f64::NAN)?,
            number("safety_area_minimum_y_m", f64::NAN)?,
            number("safety_area_minimum_z_m", f64::NAN)?,
        ],
        [
            number("safety_area_maximum_x_m", f64::NAN)?,
            number("safety_area_maximum_y_m", f64::NAN)?,
            number("safety_area_maximum_z_m", f64::NAN)?,
        ],
    );
    let system_id = u8::try_from(
        node.declare_parameter("mavlink_system_id")
            .default(1_i64)
            .mandatory()?
            .get(),
    )?;
    // Where the autopilot's onboard link sends: PX4's simulated one to UDP 14540 of this host.
    let link_address: Arc<str> = node
        .declare_parameter("mavlink_bind_address")
        .default(Arc::from("0.0.0.0:14540"))
        .mandatory()?
        .get();
    let socket = UdpSocket::bind(&*link_address)?;
    socket.set_nonblocking(true)?;

    let supervisor = Supervisor {
        state: node.create_publisher::<FlightSupervisorState>(
            "/drone_city_nav/flight_supervisor_state"
                .keep_last(1)
                .reliable(),
        )?,
        // The operator's channel is transient local at every subscriber (K31): a
        // volatile publisher is refused by them and its commands reach nobody.
        operator: node.create_publisher::<Text>(
            "/drone_city_nav/operator_command"
                .keep_last(10)
                .reliable()
                .transient_local(),
        )?,
        node: node.clone(),
        socket,
        autopilot: None,
        sender: Sender::new(system_id),
        system_id,
        frame,
        heard_ns: [None; 5],
        area: area.map(AreaWatch::new),
        declared: Declaration::default(),
        declared_ns: 0,
        evaluated_ns: 0,
        link_ns: 0,
        armed: None,
        custom_mode: 0,
        battery: MainBattery::default(),
        way_home_s: None,
        station_heard_ns: None,
        station_loss_timeout_s: None,
        returning: false,
        monitor_watched: true,
        home_said: None,
        passed: None,
        patrol_route: PatrolRoute::default(),
    };
    let worker = node.create_worker(supervisor);
    let _planner = worker.create_subscription(
        "/drone_city_nav/mppi/planner_alive"
            .keep_last(1)
            .reliable()
            .transient_local(),
        |supervisor: &mut Supervisor, _: Bool| supervisor.hear(Process::Planner),
    )?;
    let _offboard = worker.create_subscription(
        "/drone_city_nav/offboard_health"
            .keep_last(1)
            .reliable()
            .transient_local(),
        |supervisor: &mut Supervisor, _: Bool| supervisor.hear(Process::Offboard),
    )?;
    let _memory = worker.create_subscription(
        "/drone_city_nav/obstacle_memory_status"
            .keep_last(1)
            .reliable()
            .transient_local(),
        |supervisor: &mut Supervisor, _: ObstacleMemoryStatus| {
            supervisor.hear(Process::ObstacleMemory)
        },
    )?;
    let _estimator = worker.create_subscription(
        "/fmu/in/vehicle_visual_odometry"
            .keep_last(10)
            .best_effort()
            .volatile(),
        |supervisor: &mut Supervisor, _: VehicleOdometry| supervisor.hear(Process::Estimator),
    )?;
    let _position = worker.create_subscription(
        "/fmu/out/vehicle_local_position_v1"
            .keep_last(10)
            .best_effort()
            .volatile(),
        |supervisor: &mut Supervisor, position: VehicleLocalPosition| {
            supervisor.on_position(&position)
        },
    )?;
    let _monitor = worker.create_subscription(
        "/drone_city_nav/way_home_estimate_s"
            .keep_last(1)
            .reliable(),
        |supervisor: &mut Supervisor, estimate: Float64| {
            supervisor.way_home_s = Some(estimate.data);
            if supervisor.monitor_watched {
                supervisor.hear(Process::MissionMonitor);
            }
        },
    )?;
    let _events = worker.create_subscription(
        "/drone_city_nav/mission_events"
            .keep_last(50)
            .reliable()
            .transient_local(),
        |supervisor: &mut Supervisor, event: Text| supervisor.on_event(&event.data),
    )?;
    let _evaluation = worker
        .create_timer_repeating(EVALUATION_PERIOD, |supervisor: &mut Supervisor| {
            supervisor.tick()
        })?;
    log!(
        node.info(),
        "FLIGHT_SUPERVISOR started system_id={system_id} link={link_address} area={area:?}"
    );
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The causes the supervisor declares are the message's own constants.
    #[test]
    fn the_causes_are_the_messages_constants() {
        let constants = [
            FlightSupervisorState::CAUSE_PLANNER,
            FlightSupervisorState::CAUSE_OFFBOARD,
            FlightSupervisorState::CAUSE_OBSTACLE_MEMORY,
            FlightSupervisorState::CAUSE_ESTIMATOR,
            FlightSupervisorState::CAUSE_MISSION_MONITOR,
        ];
        assert_eq!(FlightSupervisorState::CAUSE_NONE, 0);
        assert_eq!(Process::ALL.map(Process::cause), constants);
        assert_eq!(Cause::Area.code(), FlightSupervisorState::CAUSE_AREA);
    }
}
