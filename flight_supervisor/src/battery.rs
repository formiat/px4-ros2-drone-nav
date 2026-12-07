//! The vehicle's main battery as time left in the air (specification K32), weighed against the way home by the
//! rule of the carried light's battery (K11). The autopilot's own estimate of the time left is taken when it has
//! one (a battery with its current measured and its capacity set); without one the time left is the charge left
//! over the rate the charge fell over the last thirty seconds, none while it does not fall. The reading is the
//! autopilot's `BATTERY_STATUS` over MAVLink, which carries whole percents: the rate is taken between the
//! moments the reading changed, not between samples, or one percent of rounding would be a third of it.

use std::collections::VecDeque;

pub const WINDOW_S: f64 = 30.0;
pub const MINIMUM_SPAN_S: f64 = 10.0;
/// The vehicle turns home when the time left falls under this many times the way home's estimate (K11).
pub const RETURN_CHARGE_MARGIN: f64 = 1.1;

#[derive(Default)]
pub struct MainBattery {
    /// The moments the reading changed, with the reading it changed to.
    changes: VecDeque<(f64, i8)>,
    last_percent: Option<i8>,
    last_stamp_s: f64,
    autopilot_time_left_s: Option<f64>,
}

impl MainBattery {
    /// `remaining_percent` is `battery_remaining` (-1: the autopilot does not estimate it), `time_remaining_s`
    /// is `time_remaining` (0: the autopilot does not estimate it).
    pub fn observe(&mut self, stamp_s: f64, remaining_percent: i8, time_remaining_s: i32) {
        self.autopilot_time_left_s = (time_remaining_s > 0).then(|| f64::from(time_remaining_s));
        if !stamp_s.is_finite() || remaining_percent < 0 {
            return;
        }
        self.last_stamp_s = stamp_s;
        if self
            .last_percent
            .is_some_and(|last| last != remaining_percent)
        {
            self.changes.push_back((stamp_s, remaining_percent));
            while self
                .changes
                .front()
                .is_some_and(|&(change_s, _)| change_s < stamp_s - WINDOW_S)
            {
                self.changes.pop_front();
            }
        }
        self.last_percent = Some(remaining_percent);
    }

    /// Seconds left in the air, infinite when nothing says the charge falls.
    pub fn time_left_s(&self) -> f64 {
        if let Some(time_left_s) = self.autopilot_time_left_s {
            return time_left_s;
        }
        let (Some(&(first_s, first_percent)), Some(&(last_s, last_percent))) =
            (self.changes.front(), self.changes.back())
        else {
            return f64::INFINITY;
        };
        let span_s = last_s - first_s;
        let fallen = f64::from(first_percent) - f64::from(last_percent);
        if span_s < MINIMUM_SPAN_S || fallen <= 0.0 || self.last_stamp_s - last_s > WINDOW_S {
            return f64::INFINITY;
        }
        f64::from(last_percent) / (fallen / span_s)
    }
}

/// Specification K32: the battery turns the mission home.
pub fn turns_home(time_left_s: f64, way_home_s: f64) -> bool {
    time_left_s < RETURN_CHARGE_MARGIN * way_home_s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn percent(share: f64) -> i8 {
        (100.0 * share).round() as i8
    }

    #[test]
    fn time_left_from_the_autopilot_or_from_the_fall() {
        let mut full = MainBattery::default();
        for second in 0..=60 {
            full.observe(f64::from(second), 100, 0);
        }
        assert!(full.time_left_s().is_infinite());

        // 0.002 of the charge a second, read every two seconds in whole percents, as the link carries it.
        let mut draining = MainBattery::default();
        for sample in 0..=20 {
            let second = 2.0 * f64::from(sample);
            draining.observe(second, percent(1.0 - 0.002 * second), 0);
        }
        // 92 percent left, falling a percent in five seconds: 460 s.
        assert!(
            (draining.time_left_s() - 460.0).abs() < 25.0,
            "{}",
            draining.time_left_s()
        );
        draining.observe(42.0, 91, 120);
        assert_eq!(draining.time_left_s(), 120.0);

        let mut young = MainBattery::default();
        young.observe(0.0, 100, 0);
        young.observe(5.0, 90, 0);
        assert!(young.time_left_s().is_infinite());
    }

    #[test]
    fn a_charge_that_stopped_falling_gives_no_time_left() {
        let mut battery = MainBattery::default();
        for second in 0..=20 {
            battery.observe(f64::from(second), 100 - second as i8, 0);
        }
        assert!(battery.time_left_s().is_finite());
        for second in 21..=60 {
            battery.observe(f64::from(second), 80, 0);
        }
        assert!(battery.time_left_s().is_infinite());
        battery.observe(61.0, -1, 0);
        assert!(battery.time_left_s().is_infinite());
    }

    #[test]
    fn the_battery_turns_home_under_eleven_tenths_of_the_way() {
        assert!(turns_home(109.0, 100.0));
        assert!(!turns_home(111.0, 100.0));
        assert!(!turns_home(f64::INFINITY, 100.0));
    }
}
