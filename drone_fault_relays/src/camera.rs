//! The camera stream failing beside the flight (roadmap item 17, stage 5): the stretches in which the link
//! loses its frames or hands them over late, both cameras alike. Nothing here reads a topic; the relay is
//! `src/bin/camera_stream_faults.rs`.

use gz_msgs::header::Header;
use gz_msgs::protobuf::Message;

use crate::python_random::PythonRandom;

pub const RELAY_SUFFIX: &str = "/relayed";

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StreamFault {
    pub start_s: f64,
    pub length_s: f64,
    /// Zero: every frame of the stretch dropped.
    pub delay_s: f64,
}

impl StreamFault {
    pub fn end_s(&self) -> f64 {
        self.start_s + self.length_s
    }
}

/// The faults of a flight up to `horizon_s` of simulation time. `moderate`: every 5 to 30 s the link either
/// loses 0.2 to 1 s of frames or stalls them 0.1 to 0.5 s for 1 to 3 s.
pub fn schedule(profile: &str, seed: i64, horizon_s: f64) -> Result<Vec<StreamFault>, String> {
    match profile {
        "none" => Ok(Vec::new()),
        "moderate" => {
            let mut rng = PythonRandom::from_text(&format!("{profile}:{seed}"));
            let mut faults = Vec::new();
            let mut t_s = 0.0;
            loop {
                t_s += rng.uniform(5.0, 30.0);
                let fault = if rng.random() < 0.5 {
                    StreamFault {
                        start_s: t_s,
                        length_s: rng.uniform(0.2, 1.0),
                        delay_s: 0.0,
                    }
                } else {
                    let length_s = rng.uniform(1.0, 3.0);
                    StreamFault {
                        start_s: t_s,
                        length_s,
                        delay_s: rng.uniform(0.1, 0.5),
                    }
                };
                if fault.start_s >= horizon_s {
                    return Ok(faults);
                }
                faults.push(fault);
                t_s = fault.end_s();
            }
        }
        other => Err(format!("unknown camera stream fault profile '{other}'")),
    }
}

/// The schedule file the checks read, as the relay has always written it.
pub fn schedule_csv(faults: &[StreamFault]) -> String {
    let mut text = String::from("start_s,length_s,delay_s\r\n");
    for fault in faults {
        text.push_str(&format!(
            "{:.3},{:.3},{:.3}\r\n",
            fault.start_s, fault.length_s, fault.delay_s
        ));
    }
    text
}

/// The fault a frame stamped `t_s` falls into; the schedule is in the order of time.
pub fn fault_at(faults: &[StreamFault], t_s: f64) -> Option<&StreamFault> {
    faults
        .iter()
        .take_while(|fault| fault.start_s <= t_s)
        .find(|fault| t_s < fault.end_s())
}

/// A stamp of seconds and nanoseconds moved by the offset (roadmap item 35, K52: the frame's stamp against the
/// IMU's, by the uncertainty of the stack's own +4 ms).
fn offset_stamp(sec: i64, nsec: i32, offset_ns: i64) -> (i64, i32) {
    let total_ns = sec * 1_000_000_000 + i64::from(nsec) + offset_ns;
    (
        total_ns.div_euclid(1_000_000_000),
        total_ns.rem_euclid(1_000_000_000) as i32,
    )
}

/// A frame as it is relayed: the serialized `gz.msgs.Image`, its pixels (3.7 MB a frame) never decoded. Returns
/// the frame's own stamp in seconds, the simulation clock, and the message to publish: the received bytes, with
/// the header written again when the stamp is moved. A message that does not begin with a header is relayed
/// whole, its stamp read as zero.
pub fn relayed_frame(data: &[u8], offset_ns: i64) -> (f64, Vec<u8>) {
    // Field 1 of gz.msgs.Image is its header: the key 0x0A, the header's length as a varint, the header.
    let mut length = 0;
    let mut start = 0;
    if data.first() == Some(&0x0A) {
        for (position, byte) in data.iter().enumerate().skip(1).take(4) {
            length |= usize::from(byte & 0x7F) << (7 * (position - 1));
            if byte & 0x80 == 0 {
                start = position + 1;
                break;
            }
        }
    }
    let header = data
        .get(start..start + length)
        .filter(|_| start > 0)
        .and_then(|bytes| Header::parse_from_bytes(bytes).ok());
    let Some(mut header) = header else {
        return (0.0, data.to_vec());
    };
    let stamp = header.stamp.mut_or_insert_default();
    let stamp_s = stamp.sec as f64 + f64::from(stamp.nsec) * 1.0e-9;
    if offset_ns == 0 {
        return (stamp_s, data.to_vec());
    }
    (stamp.sec, stamp.nsec) = offset_stamp(stamp.sec, stamp.nsec, offset_ns);
    let Ok(moved) = header.write_to_bytes() else {
        return (stamp_s, data.to_vec());
    };
    let mut frame = Vec::with_capacity(data.len() + 8);
    frame.push(0x0A);
    let mut rest = moved.len();
    while rest >= 0x80 {
        frame.push(rest as u8 | 0x80);
        rest >>= 7;
    }
    frame.push(rest as u8);
    frame.extend_from_slice(&moved);
    frame.extend_from_slice(&data[start + length..]);
    (stamp_s, frame)
}

#[cfg(test)]
mod tests {
    use super::*;

    // gz.msgs.Image with a header stamp of 12.999 s, a width of 4 and three bytes of pixels.
    fn image() -> Vec<u8> {
        let stamp = [0x08, 12, 0x10, 0xC0, 0x8F, 0xAE, 0xDC, 0x03];
        let mut header = vec![0x0A, stamp.len() as u8];
        header.extend(stamp);
        let mut message = vec![0x0A, header.len() as u8];
        message.extend(header);
        message.extend([0x10, 4, 0x2A, 3, 7, 8, 9]);
        message
    }

    #[test]
    fn a_frame_goes_out_as_it_came() {
        let (stamp_s, frame) = relayed_frame(&image(), 0);
        assert!((stamp_s - 12.999).abs() < 1.0e-9);
        assert_eq!(frame, image());
        // A message that does not begin with a header is relayed whole, its stamp read as zero.
        for headless in [
            &[0x10, 4, 0x2A, 1, 7][..],
            &[0x0A, 0x85][..],
            &[0x0A, 9, 1][..],
            &[],
        ] {
            assert_eq!(relayed_frame(headless, 2_000_000), (0.0, headless.to_vec()));
        }
    }

    #[test]
    fn the_frames_stamp_moves_by_the_offset_and_the_bytes_stay() {
        for (offset_ns, moved_stamp) in [
            (2_000_000, (13, 1_000_000)),
            (-2_000_000, (12, 997_000_000)),
        ] {
            let (stamp_s, frame) = relayed_frame(&image(), offset_ns);
            // The schedule runs on the stamp the simulator gave.
            assert!((stamp_s - 12.999).abs() < 1.0e-9);
            let moved = gz_msgs::image::Image::parse_from_bytes(&frame).unwrap();
            assert_eq!(
                (moved.header.stamp.sec, moved.header.stamp.nsec),
                moved_stamp
            );
            assert_eq!(
                (moved.width, moved.data.as_slice()),
                (4, [7, 8, 9].as_slice())
            );
        }
    }

    #[test]
    fn schedules_are_seeded_and_of_the_two_kinds() {
        let first = schedule("moderate", 3, 600.0).unwrap();
        assert_eq!(first, schedule("moderate", 3, 600.0).unwrap());
        assert_ne!(first, schedule("moderate", 4, 600.0).unwrap());
        assert!(first.len() > 10);
        for pair in first.windows(2) {
            assert!(pair[1].start_s - pair[0].end_s() >= 5.0);
        }
        for fault in &first {
            if fault.delay_s == 0.0 {
                assert!((0.2..=1.0).contains(&fault.length_s));
            } else {
                assert!((1.0..=3.0).contains(&fault.length_s));
                assert!((0.1..=0.5).contains(&fault.delay_s));
            }
        }
        assert_eq!(schedule("none", 1, 600.0).unwrap(), []);
        assert!(schedule("unknown", 0, 60.0).is_err());
    }

    // The schedules the Python relay drew from the same seeds (scripts/camera_stream_faults.py before its
    // removal).
    #[test]
    fn the_moderate_schedule_is_the_python_relays_byte_for_byte() {
        for (seed, expected) in [
            (
                0,
                include_str!("../tests/fixtures/camera_moderate_seed0.schedule.csv"),
            ),
            (
                1,
                include_str!("../tests/fixtures/camera_moderate_seed1.schedule.csv"),
            ),
            (
                4867,
                include_str!("../tests/fixtures/camera_moderate_seed4867.schedule.csv"),
            ),
        ] {
            assert_eq!(
                schedule_csv(&schedule("moderate", seed, 7200.0).unwrap()),
                expected,
                "seed {seed}"
            );
        }
    }

    #[test]
    fn a_frame_is_placed_by_its_own_stamp() {
        let faults = [
            StreamFault {
                start_s: 10.0,
                length_s: 1.0,
                delay_s: 0.0,
            },
            StreamFault {
                start_s: 20.0,
                length_s: 2.0,
                delay_s: 0.3,
            },
        ];
        assert_eq!(fault_at(&faults, 9.9), None);
        assert_eq!(fault_at(&faults, 10.5), Some(&faults[0]));
        assert_eq!(fault_at(&faults, 11.0), None);
        assert_eq!(fault_at(&faults, 21.999), Some(&faults[1]));
        assert_eq!(fault_at(&faults, 22.0), None);
    }

    #[test]
    fn the_stamp_offset_carries_over_the_second() {
        assert_eq!(
            offset_stamp(123, 456_000_000, 2_000_000),
            (123, 458_000_000)
        );
        assert_eq!(offset_stamp(123, 999_500_000, 2_000_000), (124, 1_500_000));
        assert_eq!(offset_stamp(123, 500_000, -2_000_000), (122, 998_500_000));
    }
}
