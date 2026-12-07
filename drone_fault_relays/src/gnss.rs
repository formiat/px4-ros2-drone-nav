//! The satellite signal failing beside the flight (roadmap item 39): the table's variants played on a fix,
//! counted from the moment the vehicle is airborne and seeded by the run's number. Nothing here reads a topic;
//! the node is `src/bin/gnss_fault_relay.rs`.

use std::collections::{HashMap, VecDeque};

use crate::python_random::PythonRandom;

pub const VARIANTS: [&str; 10] = [
    "lost",
    "flap",
    "jam",
    "degraded",
    "walk",
    "jump",
    "replay",
    "bad_velocity",
    "bad_time",
    "return_offset",
];
const EARTH_RADIUS_M: f64 = 6_378_137.0;
pub const FIX_TYPE_NONE: u8 = 1;
pub const JAMMING_STATE_DETECTED: u8 = 3;

fn default_magnitude(variant: &str) -> f64 {
    match variant {
        "degraded" => 10.0,
        "walk" => 1.0,
        "jump" => 100.0,
        "replay" => 10.0,
        "return_offset" | "jam" => 50.0,
        _ => 0.0,
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Fault {
    pub variant: String,
    pub start_s: f64,
    pub duration_s: f64,
    pub magnitude: f64,
}

impl Fault {
    fn end_s(&self) -> f64 {
        self.start_s + self.duration_s
    }

    fn active(&self, t_s: f64) -> bool {
        self.start_s <= t_s && t_s < self.end_s()
    }
}

/// The fields of a fix the variants touch, in plain numbers.
#[derive(Debug, Clone, PartialEq)]
pub struct Fix {
    pub timestamp_us: u64,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f64,
    pub vel_n_mps: f64,
    pub vel_e_mps: f64,
    pub vel_d_mps: f64,
    pub eph_m: f64,
    pub epv_m: f64,
    pub fix_type: u8,
    pub jamming_state: u8,
    pub dropped: bool,
}

/// `variant@start:duration[:magnitude] ; ...`
pub fn parse_faults(text: &str) -> Result<Vec<Fault>, String> {
    let mut faults = Vec::new();
    for item in text
        .split(';')
        .map(str::trim)
        .filter(|item| !item.is_empty())
    {
        let malformed =
            || format!("GNSS_FAULTS item '{item}' is not variant@start:duration[:magnitude]");
        let (variant, rest) = item.split_once('@').ok_or_else(malformed)?;
        let fields: Vec<&str> = rest.split(':').collect();
        let number = |index: usize| {
            fields
                .get(index)
                .and_then(|field| field.trim().parse::<f64>().ok())
        };
        let start_s = number(0).ok_or_else(malformed)?;
        let duration_s = number(1).ok_or_else(malformed)?;
        let magnitude = if fields.len() > 2 {
            number(2).ok_or_else(malformed)?
        } else {
            default_magnitude(variant)
        };
        if !VARIANTS.contains(&variant) {
            return Err(format!(
                "GNSS_FAULTS variant '{variant}' is not one of {}",
                VARIANTS.join(", ")
            ));
        }
        if start_s < 0.0 || duration_s <= 0.0 {
            return Err(format!(
                "GNSS_FAULTS item '{item}' needs a start >= 0 and a duration > 0"
            ));
        }
        faults.push(Fault {
            variant: variant.to_string(),
            start_s,
            duration_s,
            magnitude,
        });
    }
    Ok(faults)
}

/// Move a fix by metres on the flat earth about its own latitude.
fn offset_fix(fix: &mut Fix, north_m: f64, east_m: f64) {
    let to_degrees = 180.0 / std::f64::consts::PI / EARTH_RADIUS_M;
    fix.latitude_deg += north_m * to_degrees;
    fix.longitude_deg +=
        east_m * to_degrees / (fix.latitude_deg * (std::f64::consts::PI / 180.0)).cos();
}

pub struct FaultPlayer {
    faults: Vec<Fault>,
    rng: PythonRandom,
    /// The seeded direction of a fault, by its index.
    directions: HashMap<usize, f64>,
    frozen_timestamp_us: HashMap<usize, u64>,
    /// The fixes of the last minute, for the replay.
    history: VecDeque<(f64, Fix)>,
    /// `return_offset`, after its outage.
    returned_offset: Option<(f64, f64)>,
}

impl FaultPlayer {
    pub fn new(faults: Vec<Fault>, seed: i64) -> Self {
        Self {
            faults,
            rng: PythonRandom::from_integer(seed),
            directions: HashMap::new(),
            frozen_timestamp_us: HashMap::new(),
            history: VecDeque::new(),
            returned_offset: None,
        }
    }

    fn direction(&mut self, index: usize) -> f64 {
        if let Some(direction) = self.directions.get(&index) {
            return *direction;
        }
        let direction = self.rng.uniform(0.0, 2.0 * std::f64::consts::PI);
        self.directions.insert(index, direction);
        direction
    }

    /// The fix as relayed at `t_s` seconds since the vehicle was airborne (negative before).
    pub fn play(&mut self, t_s: f64, mut fix: Fix) -> Fix {
        self.history.push_back((t_s, fix.clone()));
        while self
            .history
            .front()
            .is_some_and(|(past_s, _)| *past_s < t_s - 60.0)
        {
            self.history.pop_front();
        }
        for index in 0..self.faults.len() {
            let fault = self.faults[index].clone();
            if fault.variant == "return_offset"
                && t_s >= fault.end_s()
                && self.returned_offset.is_none()
            {
                let heading = self.direction(index);
                self.returned_offset = Some((
                    fault.magnitude * heading.cos(),
                    fault.magnitude * heading.sin(),
                ));
            }
            if !fault.active(t_s) {
                continue;
            }
            match fault.variant.as_str() {
                "lost" | "return_offset" => fix.dropped = true,
                // The loss first: the fault begins with it.
                "flap" => {
                    if ((t_s - fault.start_s) / 2.0).floor() as i64 % 2 == 0 {
                        fix.dropped = true;
                    }
                }
                "jam" => {
                    fix.fix_type = FIX_TYPE_NONE;
                    fix.eph_m = fix.eph_m.max(fault.magnitude);
                    fix.epv_m = fix.epv_m.max(fault.magnitude);
                    fix.jamming_state = JAMMING_STATE_DETECTED;
                    let north_m = self.rng.gauss(0.0, fault.magnitude);
                    let east_m = self.rng.gauss(0.0, fault.magnitude);
                    offset_fix(&mut fix, north_m, east_m);
                }
                "degraded" => {
                    let north_m = self.rng.gauss(0.0, fault.magnitude);
                    let east_m = self.rng.gauss(0.0, fault.magnitude);
                    offset_fix(&mut fix, north_m, east_m);
                    fix.altitude_m += self.rng.gauss(0.0, fault.magnitude);
                    fix.eph_m = fix.eph_m.max(fault.magnitude);
                    fix.epv_m = fix.epv_m.max(fault.magnitude);
                }
                "walk" => {
                    let heading = self.direction(index);
                    let walked_m = fault.magnitude * (t_s - fault.start_s);
                    offset_fix(&mut fix, walked_m * heading.cos(), walked_m * heading.sin());
                    fix.vel_n_mps += fault.magnitude * heading.cos();
                    fix.vel_e_mps += fault.magnitude * heading.sin();
                }
                "jump" => {
                    let heading = self.direction(index);
                    offset_fix(
                        &mut fix,
                        fault.magnitude * heading.cos(),
                        fault.magnitude * heading.sin(),
                    );
                }
                "replay" => {
                    if let Some((_, old)) = self
                        .history
                        .iter()
                        .find(|(past_s, _)| *past_s >= t_s - fault.magnitude)
                    {
                        let stamp = fix.timestamp_us;
                        fix = old.clone();
                        fix.timestamp_us = stamp;
                        fix.dropped = false;
                    }
                }
                "bad_velocity" => {
                    fix.vel_n_mps *= fault.magnitude;
                    fix.vel_e_mps *= fault.magnitude;
                    fix.vel_d_mps *= fault.magnitude;
                }
                "bad_time" => {
                    fix.timestamp_us = *self
                        .frozen_timestamp_us
                        .entry(index)
                        .or_insert(fix.timestamp_us);
                }
                _ => {}
            }
        }
        if let (Some((north_m, east_m)), false) = (self.returned_offset, fix.dropped) {
            offset_fix(&mut fix, north_m, east_m);
        }
        fix
    }

    /// The names of the variants being played, for the record and the viewer.
    pub fn active_names(&self, t_s: f64) -> String {
        let mut names: Vec<&str> = self
            .faults
            .iter()
            .filter(|fault| fault.active(t_s))
            .map(|fault| fault.variant.as_str())
            .collect();
        if self.returned_offset.is_some() {
            names.push("returned_offset");
        }
        if names.is_empty() {
            "none".to_string()
        } else {
            names.join("+")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EVERY_VARIANT: &str = "lost@10:5; flap@20:8; jam@30:5; degraded@40:5:10; walk@50:10:2; jump@70:5:100; \
                                 replay@80:10:5; bad_velocity@100:5:0.5; bad_time@110:5; return_offset@120:5:50";

    fn fix(step: u64) -> Fix {
        let t_s = step as f64 * 0.5;
        Fix {
            timestamp_us: 20_000_000 + (t_s * 1.0e6) as u64,
            latitude_deg: 37.4 + step as f64 * 1e-5,
            longitude_deg: -122.0 + step as f64 * 2e-5,
            altitude_m: 40.0 + 0.125 * step as f64,
            vel_n_mps: 1.0,
            vel_e_mps: 0.5,
            vel_d_mps: -0.25,
            eph_m: 0.3,
            epv_m: 0.5,
            fix_type: 3,
            jamming_state: 0,
            dropped: false,
        }
    }

    /// A float as Python's `float.hex()` writes it.
    fn hex(value: f64) -> String {
        let bits = value.to_bits();
        let sign = if bits >> 63 == 1 { "-" } else { "" };
        let exponent = ((bits >> 52) & 0x7ff) as i64;
        let mantissa = bits & 0x000f_ffff_ffff_ffff;
        if exponent == 0 && mantissa == 0 {
            return format!("{sign}0x0.0p+0");
        }
        format!("{sign}0x1.{mantissa:013x}p{:+}", exponent - 1023)
    }

    #[test]
    fn the_schedule_is_parsed_with_its_defaults() {
        let faults = parse_faults("lost@60:30; walk@100:40:2.5 ;jump@150:20").unwrap();
        assert_eq!(
            faults
                .iter()
                .map(|fault| fault.variant.as_str())
                .collect::<Vec<_>>(),
            ["lost", "walk", "jump"]
        );
        assert_eq!(faults[1].magnitude, 2.5);
        assert_eq!(faults[2].magnitude, 100.0);
        assert_eq!(parse_faults("").unwrap(), []);
        assert!(parse_faults("spoof@1:2").is_err());
        assert!(parse_faults("lost@1").is_err());
        assert!(parse_faults("lost@-1:2").is_err());
    }

    // Every variant of the table on a scripted flight, against what the Python relay played from the same seed
    // (scripts/gnss_fault_relay.py before its removal), every float bit for bit.
    #[test]
    fn every_variant_plays_what_the_python_relay_played() {
        let mut player = FaultPlayer::new(parse_faults(EVERY_VARIANT).unwrap(), 7);
        let mut lines = 0;
        for (step, expected) in include_str!("../tests/fixtures/gnss_played.txt")
            .lines()
            .enumerate()
        {
            let t_s = step as f64 * 0.5;
            let played = player.play(t_s, fix(step as u64));
            let line = [
                format!("{t_s:?}"),
                player.active_names(t_s),
                played.timestamp_us.to_string(),
                hex(played.latitude_deg),
                hex(played.longitude_deg),
                hex(played.altitude_m),
                hex(played.vel_n_mps),
                hex(played.vel_e_mps),
                hex(played.vel_d_mps),
                hex(played.eph_m),
                hex(played.epv_m),
                played.fix_type.to_string(),
                played.jamming_state.to_string(),
                u8::from(played.dropped).to_string(),
            ]
            .join(" ");
            assert_eq!(line, expected, "step {step}");
            lines += 1;
        }
        assert_eq!(lines, 280);
    }

    // What each variant of the table does to a fix (the Python relay's own test, carried over).
    #[test]
    fn every_variant_does_what_the_table_says() {
        let still = |t_s: f64| Fix {
            timestamp_us: (t_s * 1.0e6) as u64,
            latitude_deg: 37.4,
            longitude_deg: -122.0,
            vel_d_mps: 0.0,
            ..fix(0)
        };
        let moved_m = |played: &Fix| {
            let to_m = std::f64::consts::PI / 180.0 * EARTH_RADIUS_M;
            ((played.latitude_deg - 37.4) * to_m)
                .hypot((played.longitude_deg + 122.0) * to_m * 37.4_f64.to_radians().cos())
        };
        let faults = EVERY_VARIANT.replace("bad_velocity@100:5:0.5", "bad_velocity@100:5");
        let mut player = FaultPlayer::new(parse_faults(&faults).unwrap(), 7);
        assert!(!player.play(5.0, still(5.0)).dropped); // before every fault
        assert!(player.play(12.0, still(12.0)).dropped); // lost
        assert!(player.play(21.0, still(21.0)).dropped); // flap: off for two seconds first
        assert!(!player.play(23.0, still(23.0)).dropped); // then on for two
        let jammed = player.play(31.0, still(31.0));
        assert_eq!(
            (jammed.fix_type, jammed.jamming_state),
            (FIX_TYPE_NONE, JAMMING_STATE_DETECTED)
        );
        assert!(jammed.eph_m >= 50.0);
        let degraded = player.play(41.0, still(41.0));
        assert_eq!((degraded.fix_type, degraded.eph_m), (3, 10.0));
        assert!((moved_m(&player.play(51.0, still(51.0))) - 2.0).abs() < 0.05);
        assert!((moved_m(&player.play(59.0, still(59.0))) - 18.0).abs() < 0.2);
        assert!((moved_m(&player.play(71.0, still(71.0))) - 100.0).abs() < 0.5);
        let north = |t: u32| Fix {
            latitude_deg: 37.4 + f64::from(t) * 1e-5,
            ..still(f64::from(t))
        };
        for t in 75..84 {
            player.play(f64::from(t), north(t));
        }
        let replayed = player.play(84.0, north(84));
        assert!((replayed.latitude_deg - (37.4 + 79.0 * 1e-5)).abs() < 1e-9); // five seconds late
        assert_eq!(replayed.timestamp_us, 84_000_000); // with the clock of now
        let slow = player.play(101.0, still(101.0));
        assert_eq!((slow.vel_n_mps, slow.vel_e_mps), (0.0, 0.0));
        let frozen = player.play(111.0, still(111.0));
        assert_eq!(
            player.play(113.0, still(113.0)).timestamp_us,
            frozen.timestamp_us
        );
        assert!(player.play(122.0, still(122.0)).dropped); // the outage
        let returned = player.play(130.0, still(130.0));
        assert!(!returned.dropped);
        assert!((moved_m(&returned) - 50.0).abs() < 0.5);
        assert!((moved_m(&player.play(200.0, still(200.0))) - 50.0).abs() < 0.5);
    }

    #[test]
    fn the_seed_fixes_the_directions() {
        let jump =
            |seed| FaultPlayer::new(parse_faults("jump@0:5:100").unwrap(), seed).play(1.0, fix(2));
        assert_eq!(jump(3), jump(3));
        assert_ne!(jump(3).latitude_deg, jump(4).latitude_deg);
    }
}
