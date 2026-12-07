//! What turns the vehicle home besides its mission: the lost station (specification K104) and the main battery
//! (K32, `battery.rs`). Both are said to the stack as the operator's `home` with a word naming who turned the
//! vehicle, and neither is said to a mission already on its way home.

/// A return the mission has not answered with its event is said again after this long (the age at which silence
/// counts on the ladder, K24): the mission holds a return it has no position for and takes none before it is
/// ready.
pub const REPEAT_AFTER_S: f64 = 1.0;

/// A station heard once and silent for longer than the autopilot's `COM_DL_LOSS_T` is lost. A station never
/// heard is nothing (a flight without one flies as before), and so is a timeout the autopilot has not told yet.
pub fn station_lost(silence_s: Option<f64>, loss_timeout_s: Option<f64>) -> bool {
    matches!((silence_s, loss_timeout_s), (Some(silence_s), Some(timeout_s)) if silence_s > timeout_s)
}

/// Whether the mission is on its way home after `event`, one of its own (specification K26): a goal given up
/// turns it home, the operator's new goal turns it away again.
pub fn returning_after(event: &str, returning: bool) -> bool {
    if event.starts_with("GOAL_UNREACHABLE trigger=") {
        true
    } else if event.starts_with("OPERATOR_COMMAND goal ") {
        false
    } else {
        returning
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_station_is_lost_only_after_it_was_heard() {
        assert!(!station_lost(None, Some(10.0)));
        assert!(!station_lost(Some(9.9), Some(10.0)));
        assert!(!station_lost(Some(10.0), Some(10.0)));
        assert!(station_lost(Some(10.1), Some(10.0)));
        assert!(!station_lost(Some(600.0), None));
    }

    #[test]
    fn the_mission_events_say_whether_the_vehicle_is_on_its_way_home() {
        let mut returning = false;
        for (event, expected) in [
            ("MISSION_READY", false),
            ("OPERATOR_COMMAND stop", false),
            ("GOAL_UNREACHABLE trigger=main_battery", true),
            ("OPERATOR_COMMAND stop", true),
            ("OPERATOR_COMMAND goal 63.000 23.900 12.600", false),
            ("OPERATOR_COMMAND home", false),
            ("GOAL_UNREACHABLE trigger=operator", true),
        ] {
            returning = returning_after(event, returning);
            assert_eq!(returning, expected, "{event}");
        }
    }
}
