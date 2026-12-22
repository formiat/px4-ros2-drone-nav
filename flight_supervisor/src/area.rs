//! The safety area (roadmap item 44, specification K131): a box in the map's frame, its sides along the map's
//! axes, that the scenario gives at the launch and the vehicle is to stay in. The supervisor reads the
//! autopilot's own local position against it, whatever the planner believes, and asks the ladder for a rung
//! while the vehicle is outside: it prevents nothing (the planner keeps the vehicle in its task) and answers
//! when that failed. Without the box there is no area and nothing is asked.

use crate::ladder::ESTIMATOR_HOVER_AFTER_S;

/// How deep inside the area the vehicle stands when it is back: the most the autopilot's estimate wandered
/// about its own place while the vehicle stood (0.082 m over 38 stands of 27 Urban flights, to the tenth above),
/// so that a vehicle held at the boundary does not leave and return by its estimate's own noise.
pub const RETURN_DEPTH_M: f64 = 0.10;

/// The box: its least and its greatest corner in the map's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SafetyArea {
    minimum: [f64; 3],
    maximum: [f64; 3],
}

impl SafetyArea {
    /// The area of the launch's six numbers; none where one is not a number or the box holds nothing (the
    /// launch's "no area").
    pub fn new(minimum: [f64; 3], maximum: [f64; 3]) -> Option<Self> {
        let sound = minimum
            .iter()
            .zip(&maximum)
            .all(|(least, greatest)| least.is_finite() && greatest.is_finite() && least < greatest);
        sound.then_some(Self { minimum, maximum })
    }

    /// Whether the position stands inside the box by `depth_m` or more on every axis.
    fn holds(&self, position: [f64; 3], depth_m: f64) -> bool {
        (0..3).all(|axis| {
            position[axis] >= self.minimum[axis] + depth_m
                && position[axis] <= self.maximum[axis] - depth_m
        })
    }
}

/// The area and the vehicle's place against it, by the positions heard.
#[derive(Clone, Copy, Debug)]
pub struct AreaWatch {
    area: SafetyArea,
    /// When a position was last heard, on the node clock,
    position_ns: Option<i64>,
    /// and since when the vehicle has been outside the area.
    outside_since_ns: Option<i64>,
}

impl AreaWatch {
    pub fn new(area: SafetyArea) -> Self {
        Self {
            area,
            position_ns: None,
            outside_since_ns: None,
        }
    }

    /// A position of the autopilot's in the map's frame, heard at `now_ns`. Outside the box the vehicle is
    /// outside from this moment; it is back when it stands `RETURN_DEPTH_M` inside, and between the two it
    /// is what it was.
    pub fn on_position(&mut self, position: [f64; 3], now_ns: i64) {
        self.position_ns = Some(now_ns);
        if !self.area.holds(position, 0.0) {
            // A clock that went back (a record played again) starts the count anew.
            if self
                .outside_since_ns
                .is_none_or(|since_ns| since_ns > now_ns)
            {
                self.outside_since_ns = Some(now_ns);
            }
        } else if self.area.holds(position, RETURN_DEPTH_M) {
            self.outside_since_ns = None;
        }
    }

    /// For how long the vehicle has been outside the area; none while it is inside, and none while no position
    /// is heard: a position source that fell silent is the ladder's own rung, not the area's.
    pub fn outside_s(&self, now_ns: i64) -> Option<f64> {
        let silence_ns = now_ns - self.position_ns?;
        if silence_ns < 0 || silence_ns as f64 * 1.0e-9 > ESTIMATOR_HOVER_AFTER_S {
            return None;
        }
        self.outside_since_ns
            .map(|since_ns| (now_ns - since_ns).max(0) as f64 * 1.0e-9)
    }

    /// The supervisor did not hear for `stalled_ns`: what it holds is as recent as it was before.
    pub fn stalled(&mut self, stalled_ns: i64) {
        for stamp_ns in [&mut self.position_ns, &mut self.outside_since_ns]
            .into_iter()
            .flatten()
        {
            *stamp_ns += stalled_ns;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ladder::{Cause, Declaration, LAND_AFTER_S, Process, declare, with_area};

    const SECOND_NS: i64 = 1_000_000_000;

    fn watch() -> AreaWatch {
        AreaWatch::new(SafetyArea::new([-10.0, -5.0, 0.0], [10.0, 5.0, 8.0]).expect("a sound box"))
    }

    #[test]
    fn inside_the_area_nothing_is_asked() {
        let mut watch = watch();
        watch.on_position([0.0, 0.0, 4.0], SECOND_NS);
        assert_eq!(watch.outside_s(SECOND_NS), None);
        watch.on_position([9.99, -4.99, 7.99], 2 * SECOND_NS);
        assert_eq!(watch.outside_s(2 * SECOND_NS), None);
        assert_eq!(
            with_area(Declaration::default(), watch.outside_s(2 * SECOND_NS)),
            Declaration::default()
        );
    }

    #[test]
    fn outside_is_the_hover_at_once_and_the_landing_after_five_seconds() {
        let mut watch = watch();
        watch.on_position([9.0, 0.0, 4.0], SECOND_NS);
        watch.on_position([10.01, 0.0, 4.0], 2 * SECOND_NS);
        let hover = with_area(Declaration::default(), watch.outside_s(2 * SECOND_NS));
        assert_eq!(
            hover,
            Declaration {
                rung: 1,
                cause: Some(Cause::Area)
            }
        );
        // The vehicle holds outside: the positions keep coming.
        let before_ns = 2 * SECOND_NS + (LAND_AFTER_S * 1.0e9) as i64 - SECOND_NS / 10;
        watch.on_position([10.3, 0.0, 4.0], before_ns);
        assert_eq!(
            with_area(Declaration::default(), watch.outside_s(before_ns)).rung,
            1
        );
        let after_ns = 2 * SECOND_NS + (LAND_AFTER_S * 1.0e9) as i64;
        watch.on_position([10.3, 0.0, 4.0], after_ns);
        assert_eq!(
            with_area(Declaration::default(), watch.outside_s(after_ns)),
            Declaration {
                rung: 2,
                cause: Some(Cause::Area)
            }
        );
        // Every side and the floor and the ceiling are the area's.
        for outside in [[0.0, 5.2, 4.0], [0.0, 0.0, 8.5], [0.0, 0.0, -0.1]] {
            let mut watch = self::watch();
            watch.on_position(outside, SECOND_NS);
            assert_eq!(watch.outside_s(SECOND_NS), Some(0.0), "{outside:?}");
        }
    }

    #[test]
    fn the_vehicle_is_back_only_deeper_than_its_estimate_wanders() {
        let mut watch = watch();
        watch.on_position([10.05, 0.0, 4.0], SECOND_NS);
        // Inside by less than the depth it is still out, and the count goes on.
        watch.on_position([9.95, 0.0, 4.0], 2 * SECOND_NS);
        assert_eq!(watch.outside_s(2 * SECOND_NS), Some(1.0));
        watch.on_position([9.89, 0.0, 4.0], 3 * SECOND_NS);
        assert_eq!(watch.outside_s(3 * SECOND_NS), None);
        // And a vehicle that never left is not out for standing that near the side.
        watch.on_position([9.95, 0.0, 4.0], 4 * SECOND_NS);
        assert_eq!(watch.outside_s(4 * SECOND_NS), None);
    }

    #[test]
    fn without_the_box_there_is_no_area() {
        assert_eq!(SafetyArea::new([f64::NAN; 3], [f64::NAN; 3]), None);
        assert_eq!(SafetyArea::new([0.0, 0.0, 0.0], [1.0, 0.0, 1.0]), None);
        assert_eq!(
            SafetyArea::new([0.0, 0.0, 0.0], [1.0, f64::INFINITY, 1.0]),
            None
        );
        assert!(SafetyArea::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]).is_some());
    }

    #[test]
    fn the_higher_rung_stands_and_a_tie_is_the_processes() {
        let mut watch = watch();
        watch.on_position([12.0, 0.0, 4.0], SECOND_NS);
        let outside_s = watch.outside_s(SECOND_NS);
        // The position source dead for 3.5 s is the landing without an estimate: over the area's hover.
        let mut silence_s = [Some(0.1), Some(0.1), Some(0.1), Some(3.6), Some(0.1)];
        let estimator = declare(&silence_s);
        assert_eq!(estimator.rung, 3);
        assert_eq!(with_area(estimator, outside_s), estimator);
        // Its first half second is the hover both ask for: the processes' declaration stands.
        silence_s[Process::Estimator as usize] = Some(0.6);
        assert_eq!(
            with_area(declare(&silence_s), outside_s).cause,
            Some(Cause::Process(Process::Estimator))
        );
        // The area's landing stands over a process's hover.
        silence_s[Process::Estimator as usize] = Some(0.01);
        silence_s[Process::Planner as usize] = Some(2.0);
        assert_eq!(
            with_area(declare(&silence_s), Some(LAND_AFTER_S)),
            Declaration {
                rung: 2,
                cause: Some(Cause::Area)
            }
        );
    }

    #[test]
    fn a_position_that_is_not_heard_declares_no_area() {
        let mut watch = watch();
        // Never heard.
        assert_eq!(watch.outside_s(SECOND_NS), None);
        watch.on_position([12.0, 0.0, 4.0], SECOND_NS);
        assert_eq!(watch.outside_s(SECOND_NS + SECOND_NS / 2), Some(0.5));
        // Silent for longer than the position source's own half second: its rung, not the area's.
        assert_eq!(watch.outside_s(SECOND_NS + SECOND_NS / 2 + 1_000_000), None);
        // Heard again outside, the count is the one that began.
        watch.on_position([12.0, 0.0, 4.0], 3 * SECOND_NS);
        assert_eq!(watch.outside_s(3 * SECOND_NS), Some(2.0));
        // A stall of the supervisor's own ages nothing.
        watch.stalled(8 * SECOND_NS);
        assert_eq!(watch.outside_s(11 * SECOND_NS), Some(2.0));
    }
}
