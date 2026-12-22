//! The failsafe ladder's decision (specification K90, K104): the rung the silence of the watched processes asks
//! for. The numbers are K90's own: none is new.

/// A process heard once and silent for longer than this is rung 1, hover (the age at which the offboard reads the
/// planner's heartbeat lost, K24).
pub const HOVER_AFTER_S: f64 = 1.0;
/// Silent for this long it is rung 2, the landing where the vehicle stands.
pub const LAND_AFTER_S: f64 = 5.0;
/// The position source keeps the numbers K90 gave it: half a second without a pose is dead reckoning,
pub const ESTIMATOR_HOVER_AFTER_S: f64 = 0.5;
/// and three seconds of dead reckoning rung 3, the landing without an estimate: three and a half of silence.
pub const ESTIMATOR_LAND_AFTER_S: f64 = 3.5;

/// The processes whose heartbeat the supervisor hears, in the order of `FlightSupervisorState`'s causes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Process {
    Planner,
    Offboard,
    ObstacleMemory,
    Estimator,
    MissionMonitor,
}

impl Process {
    pub const ALL: [Self; 5] = [
        Self::Planner,
        Self::Offboard,
        Self::ObstacleMemory,
        Self::Estimator,
        Self::MissionMonitor,
    ];

    /// The cause as `FlightSupervisorState` and the station's `cause` carry it; nought is no cause.
    pub const fn cause(self) -> u8 {
        self as u8 + 1
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Planner => "planner",
            Self::Offboard => "offboard",
            Self::ObstacleMemory => "obstacle_memory",
            Self::Estimator => "estimator",
            Self::MissionMonitor => "mission_monitor",
        }
    }

    /// The rung this process asks for when it has been silent for `silence_s`.
    pub fn rung(self, silence_s: f64) -> u8 {
        let (hover_after_s, land_after_s, landing) = match self {
            Self::Estimator => (ESTIMATOR_HOVER_AFTER_S, ESTIMATOR_LAND_AFTER_S, 3),
            _ => (HOVER_AFTER_S, LAND_AFTER_S, 2),
        };
        if silence_s >= land_after_s {
            landing
        } else if silence_s > hover_after_s {
            1
        } else {
            0
        }
    }
}

/// What asks for a rung: a watched process by its silence, or the safety area by the vehicle outside it
/// (specification K131).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cause {
    Process(Process),
    Area,
}

impl Cause {
    /// The cause as `FlightSupervisorState` and the station's `cause` carry it.
    pub const fn code(self) -> u8 {
        match self {
            Self::Process(process) => process.cause(),
            Self::Area => 6,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Process(process) => process.name(),
            Self::Area => "area",
        }
    }
}

/// What the supervisor declares: the rung and what asks for it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Declaration {
    pub rung: u8,
    pub cause: Option<Cause>,
}

/// The highest rung any watched process asks for; among equals the one silent the longest. `silence_s` follows
/// `Process::ALL`; a process never heard (`None`) is not watched. A rung is left the moment its process is heard
/// again: nothing here remembers.
pub fn declare(silence_s: &[Option<f64>; 5]) -> Declaration {
    let mut declaration = Declaration::default();
    let mut longest_s = 0.0;
    for (process, silence_s) in Process::ALL.into_iter().zip(silence_s) {
        let Some(silence_s) = *silence_s else {
            continue;
        };
        let rung = process.rung(silence_s);
        if rung > declaration.rung
            || (rung > 0 && rung == declaration.rung && silence_s > longest_s)
        {
            declaration = Declaration {
                rung,
                cause: Some(Cause::Process(process)),
            };
            longest_s = silence_s;
        }
    }
    declaration
}

/// The processes' declaration with the safety area's request beside it (specification K131). The vehicle
/// outside its area for `outside_s` asks for the hover at once and for the landing where it stands after K90's
/// five seconds: the ladder's own rungs and numbers. The higher rung stands, and the processes' on a tie: the
/// arbitration is as it was. The request ends when the vehicle is inside again (`outside_s` none).
pub fn with_area(processes: Declaration, outside_s: Option<f64>) -> Declaration {
    let rung = match outside_s {
        Some(outside_s) if outside_s >= LAND_AFTER_S => 2,
        Some(_) => 1,
        None => 0,
    };
    if rung > processes.rung {
        Declaration {
            rung,
            cause: Some(Cause::Area),
        }
    } else {
        processes
    }
}

/// Whether the mission monitor is watched after `event`, one of the mission's own (specification K26). The
/// monitor ends with its mission (K30) and its process may take seconds to go: its silence after the landing it
/// reported with the vehicle disarmed is the mission's end and not a lost process (r4973: rungs 1 and 2
/// declared for it over a disarmed vehicle). The next mission's readiness makes it watched again.
pub fn monitor_watched_after(event: &str, watched: bool) -> bool {
    if event.starts_with("MISSION_LANDED disarmed=true") {
        false
    } else if event.starts_with("MISSION_READINESS ready=true") {
        true
    } else {
        watched
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heard(silence_s: [f64; 5]) -> [Option<f64>; 5] {
        silence_s.map(Some)
    }

    #[test]
    fn processes_that_speak_ask_for_nothing_and_those_never_heard_are_not_watched() {
        assert_eq!(
            declare(&heard([0.25, 0.25, 0.1, 0.03, 0.25])),
            Declaration::default()
        );
        assert_eq!(declare(&[None; 5]), Declaration::default());
        assert_eq!(
            declare(&heard([1.0, 1.0, 1.0, 0.5, 1.0])),
            Declaration::default()
        );
    }

    #[test]
    fn the_table_of_rungs_by_process_and_silence() {
        for process in [
            Process::Planner,
            Process::Offboard,
            Process::ObstacleMemory,
            Process::MissionMonitor,
        ] {
            assert_eq!(process.rung(0.99), 0);
            assert_eq!(process.rung(1.01), 1);
            assert_eq!(process.rung(4.99), 1);
            assert_eq!(process.rung(5.0), 2);
            assert_eq!(process.rung(600.0), 2);
        }
        assert_eq!(Process::Estimator.rung(0.49), 0);
        assert_eq!(Process::Estimator.rung(0.51), 1);
        assert_eq!(Process::Estimator.rung(3.49), 1);
        assert_eq!(Process::Estimator.rung(3.5), 3);
    }

    #[test]
    fn the_declaration_names_the_process_that_asks_for_the_highest_rung() {
        let mut silence_s = heard([0.1, 0.1, 0.1, 0.01, 0.1]);
        silence_s[Process::ObstacleMemory as usize] = Some(1.2);
        assert_eq!(
            declare(&silence_s),
            Declaration {
                rung: 1,
                cause: Some(Cause::Process(Process::ObstacleMemory))
            }
        );
        // The monitor has been silent the longer of the two at rung 1.
        silence_s[Process::MissionMonitor as usize] = Some(3.0);
        assert_eq!(
            declare(&silence_s).cause,
            Some(Cause::Process(Process::MissionMonitor))
        );
        // The memory reaches the landing first.
        silence_s[Process::ObstacleMemory as usize] = Some(5.2);
        silence_s[Process::MissionMonitor as usize] = Some(4.0);
        assert_eq!(
            declare(&silence_s),
            Declaration {
                rung: 2,
                cause: Some(Cause::Process(Process::ObstacleMemory))
            }
        );
        // The estimator's rung is the higher one.
        silence_s[Process::Estimator as usize] = Some(3.6);
        assert_eq!(
            declare(&silence_s),
            Declaration {
                rung: 3,
                cause: Some(Cause::Process(Process::Estimator))
            }
        );
    }

    #[test]
    fn a_rung_is_left_when_its_process_is_heard_again() {
        let mut silence_s = heard([0.1, 0.1, 0.1, 0.01, 0.1]);
        silence_s[Process::Planner as usize] = Some(7.0);
        assert_eq!(declare(&silence_s).rung, 2);
        silence_s[Process::Planner as usize] = Some(0.0);
        assert_eq!(declare(&silence_s), Declaration::default());
    }

    #[test]
    fn the_monitor_is_not_watched_after_the_landing_it_reported() {
        let mut watched = true;
        for (event, expected) in [
            ("MISSION_READINESS ready=true", true),
            ("MISSION_RESULT success=true reason='none'", true),
            ("MISSION_LANDING started=true", true),
            // A landing that timed out armed is no end: the monitor's silence over it is a lost process.
            ("MISSION_LANDED disarmed=false", true),
            ("MISSION_LANDED disarmed=true", false),
            (
                "AUTOPILOT_CONTROL state=disarmed mission_landing=true",
                false,
            ),
            ("MISSION_READINESS ready=true", true),
        ] {
            watched = monitor_watched_after(event, watched);
            assert_eq!(watched, expected, "{event}");
        }
    }

    #[test]
    fn the_causes_follow_the_message() {
        assert_eq!(Process::ALL.map(Process::cause), [1, 2, 3, 4, 5]);
        assert_eq!(Cause::Process(Process::Estimator).code(), 4);
        assert_eq!(Cause::Area.code(), 6);
        assert_eq!(Cause::Area.name(), "area");
    }
}
