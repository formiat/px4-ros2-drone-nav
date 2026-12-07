//! The autopilot's IMU stream failing beside the flight (specification K28, K52): what the relay drops and how
//! it jitters the stamps. Nothing here reads a topic; the node is `src/bin/imu_stream_faults.rs`.

use crate::python_random::{PythonRandom, round_to};

pub const RELAY_SUFFIX: &str = "/relayed";
/// NTU VIRAL eee_01: the IMU period's standard deviation, and its 99th percentile deviation.
const JITTER_STDDEV_S: f64 = 0.00257;
const JITTER_CLIP_S: f64 = 0.0061;
/// Gaps over 15 ms a minute in that recording, and the largest of them.
const GAPS_PER_MINUTE: f64 = 2.4;
const GAP_SHORTEST_S: f64 = 0.015;
const GAP_LONGEST_S: f64 = 0.0223;
/// The stamps stay monotonic.
const LEAST_SPACING_US: i64 = 500;
/// Ten seconds at 250 Hz: one evidence row of the stream as relayed.
pub const WINDOW_SAMPLES: usize = 2500;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuHole {
    pub start_s: f64,
    pub length_s: f64,
}

impl ImuHole {
    fn end_s(&self) -> f64 {
        self.start_s + self.length_s
    }
}

/// The holes of a flight. `holes`: two seconds a minute in and four seconds two minutes in. `jitter`: the
/// recording's short gaps, 2.4 a minute of 15 to 22 ms at seeded moments.
pub fn schedule(profile: &str, seed: i64, horizon_s: f64) -> Result<Vec<ImuHole>, String> {
    match profile {
        "holes" => Ok(vec![
            ImuHole {
                start_s: 60.0,
                length_s: 2.0,
            },
            ImuHole {
                start_s: 120.0,
                length_s: 4.0,
            },
        ]),
        "jitter" => {
            let mut rng = PythonRandom::from_text(&format!("imu_jitter_gaps:{seed}"));
            let mut holes = Vec::new();
            let mut t_s = 0.0;
            loop {
                t_s += rng.expovariate(GAPS_PER_MINUTE / 60.0);
                if t_s >= horizon_s {
                    return Ok(holes);
                }
                holes.push(ImuHole {
                    start_s: round_to(t_s, 4),
                    length_s: round_to(rng.uniform(GAP_SHORTEST_S, GAP_LONGEST_S), 4),
                });
            }
        }
        other => Err(format!("unknown IMU fault profile '{other}'")),
    }
}

/// The schedule file the checks and the overlay read, as the relay has always written it.
pub fn schedule_csv(holes: &[ImuHole]) -> String {
    let mut text = String::from("start_s,length_s\r\n");
    for hole in holes {
        text.push_str(&format!("{:.3},{:.3}\r\n", hole.start_s, hole.length_s));
    }
    text
}

pub fn in_a_hole(holes: &[ImuHole], t_s: f64) -> bool {
    holes
        .iter()
        .any(|hole| hole.start_s <= t_s && t_s < hole.end_s())
}

/// The sample's stamp as a real driver's clock would have written it: the recording's jitter, clipped at its
/// 99th percentile, the stamps kept monotonic.
pub fn jittered_stamp_us(stamp_us: u64, previous_us: u64, rng: &mut PythonRandom) -> u64 {
    let jitter_s = rng
        .gauss(0.0, JITTER_STDDEV_S)
        .clamp(-JITTER_CLIP_S, JITTER_CLIP_S);
    let jittered = stamp_us as i64 + (jitter_s * 1.0e6).round_ties_even() as i64;
    jittered.max(previous_us as i64 + LEAST_SPACING_US) as u64
}

/// Python's `sum` of floats (Neumaier's compensated sum since 3.12): the evidence rows keep their digits.
fn python_sum(values: impl Iterator<Item = f64>) -> f64 {
    let (mut total, mut compensation) = (0.0f64, 0.0f64);
    for value in values {
        let next = total + value;
        compensation += if total.abs() >= value.abs() {
            (total - next) + value
        } else {
            (value - next) + total
        };
        total = next;
    }
    if compensation != 0.0 && compensation.is_finite() {
        total += compensation;
    }
    total
}

/// What the relayed stream looked like over a window: the period's mean, deviation and largest gap (the
/// jitter's evidence) and the rms of each axis' sample-to-sample difference (the rotors' ripple).
pub fn window_row(stamps_us: &[u64], accel: &[[f32; 3]], gyro: &[[f32; 3]]) -> Vec<String> {
    let periods: Vec<f64> = stamps_us
        .windows(2)
        .map(|pair| (pair[1] as i64 - pair[0] as i64) as f64 * 1.0e-3)
        .collect();
    let count = periods.len() as f64;
    let mean = python_sum(periods.iter().copied()) / count;
    let deviation = (python_sum(
        periods
            .iter()
            .map(|period| (period - mean) * (period - mean)),
    ) / count)
        .sqrt();
    let largest = periods.iter().copied().fold(f64::MIN, f64::max);
    let mut cells = vec![
        format!("period_ms={mean:.3}"),
        format!("period_std_ms={deviation:.3}"),
        format!("gap_max_ms={largest:.1}"),
    ];
    for (name, series) in [("accel", accel), ("gyro", gyro)] {
        for (axis, letter) in ["x", "y", "z"].iter().enumerate() {
            let squares = series.windows(2).map(|pair| {
                let difference = f64::from(pair[1][axis]) - f64::from(pair[0][axis]);
                difference * difference
            });
            let rms = (python_sum(squares) / (series.len() - 1) as f64).sqrt();
            cells.push(format!("{name}_diff_rms_{letter}={rms:.4}"));
        }
    }
    cells
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_holes_are_the_two_of_the_entry() {
        let holes = schedule("holes", 0, 7200.0).unwrap();
        assert_eq!(
            holes,
            vec![
                ImuHole {
                    start_s: 60.0,
                    length_s: 2.0
                },
                ImuHole {
                    start_s: 120.0,
                    length_s: 4.0
                }
            ]
        );
        assert!(in_a_hole(&holes, 60.0) && in_a_hole(&holes, 123.999));
        assert!(
            !in_a_hole(&holes, 59.999) && !in_a_hole(&holes, 62.0) && !in_a_hole(&holes, 124.0)
        );
        assert!(schedule("none", 0, 7200.0).is_err());
    }

    // The schedules the Python relay drew from the same seeds (scripts/imu_stream_faults.py before its removal).
    #[test]
    fn the_jitter_schedule_is_the_python_relays_byte_for_byte() {
        for (seed, expected) in [
            (
                0,
                include_str!("../tests/fixtures/imu_jitter_seed0.schedule.csv"),
            ),
            (
                1,
                include_str!("../tests/fixtures/imu_jitter_seed1.schedule.csv"),
            ),
            (
                4867,
                include_str!("../tests/fixtures/imu_jitter_seed4867.schedule.csv"),
            ),
        ] {
            assert_eq!(
                schedule_csv(&schedule("jitter", seed, 7200.0).unwrap()),
                expected,
                "seed {seed}"
            );
        }
    }

    #[test]
    fn the_jittered_stamps_are_the_python_relays() {
        let expected: Vec<u64> = include_str!("../tests/fixtures/imu_jitter_seed1.stamps.txt")
            .split_whitespace()
            .map(|stamp| stamp.parse().unwrap())
            .collect();
        let mut rng = PythonRandom::from_text("imu_jitter_stamps:1");
        let mut previous_us = 0;
        for (index, stamp) in expected.iter().enumerate() {
            previous_us =
                jittered_stamp_us(20_000_000 + 4000 * index as u64, previous_us, &mut rng);
            assert_eq!(previous_us, *stamp, "sample {index}");
        }
        assert!(expected.len() >= 1000);
    }

    #[test]
    fn a_window_row_is_the_python_relays() {
        let stamps: Vec<u64> = (0..6u64)
            .map(|index| 1_000_000 + 4000 * index + (index * index * 37) % 900)
            .collect();
        // Values a float of 32 bits holds exactly, so that Python's doubles are the same numbers.
        let accel: Vec<[f32; 3]> = (0..6)
            .map(|index| {
                [
                    0.125 * index as f32,
                    -0.25 * index as f32,
                    9.75 + 0.0625 * (index * index) as f32,
                ]
            })
            .collect();
        let gyro: Vec<[f32; 3]> = (0..6)
            .map(|index| {
                [
                    0.03125 * (index * index) as f32,
                    0.5,
                    -0.015625 * index as f32,
                ]
            })
            .collect();
        assert_eq!(
            window_row(&stamps, &accel, &gyro).join(","),
            include_str!("../tests/fixtures/imu_window_row.txt").trim_end()
        );
    }
}
