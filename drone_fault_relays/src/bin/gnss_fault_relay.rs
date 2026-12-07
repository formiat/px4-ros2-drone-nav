//! The satellite signal failing beside the flight (roadmap item 39, stages 1 and 2), an evaluation component
//! nobody tells the vehicle about: it relays the autopilot's fixes (`/fmu/out/vehicle_gps_position`, px4_msgs
//! SensorGps) to the topic the visual-inertial estimator reads on the hybrid profile
//! (`/drone_city_nav/simulation/gnss`), and on a schedule given as GNSS_FAULTS plays the table's variants on
//! them, every one counted from the moment the vehicle is airborne and seeded by the run's number:
//!
//!   variant@start:duration[:magnitude] ; ...
//!
//!   lost           no fix for the duration (nothing relayed)
//!   flap           the fix lost and back every two seconds, the loss first
//!   jam            no fix flagged: fix_type none, a reported error of 50 m, the jamming state detected, the
//!                  position noised by that error
//!   degraded       an honest fix with a large, varying error: gaussian noise of the magnitude (default 10 m),
//!                  the reported error that figure
//!   walk           the fix drifts from the truth at the magnitude (default 1 m/s) in a seeded direction, the
//!                  reported error small
//!   jump           the fix leaps by the magnitude (default 100 m) at once
//!   replay         the fix of magnitude seconds ago (default 10 s), consistent with itself but late
//!   bad_velocity   the fix's velocity scaled by the magnitude (default 0: none)
//!   bad_time       the fix's clock frozen at the fault's start
//!   return_offset  lost for the duration, then back at a constant offset of the magnitude (default 50 m) for
//!                  the rest of the flight
//!
//! The schedule never reaches the vehicle; no production node reads it. Only the name of the variant being
//! played goes out, for the viewer, on /evaluation/gnss_fault, which the RViz overlay draws beside the vehicle's
//! own verdict. The fix is untouched but for what the variant says. A row of what was relayed every second goes
//! to --output (the evidence).

use std::path::{Path, PathBuf};

use drone_fault_relays::gnss::{FaultPlayer, Fix, parse_faults};
use drone_fault_relays::{argument, seed_argument, usage_error};
use rclrs::{
    Context, CreateBasicExecutor, IntoPrimitiveOptions, Publisher, RclrsErrorFilter, SpinOptions,
};
use ros_env::px4_msgs::msg::{SensorGps, VehicleLandDetected};
use ros_env::std_msgs::msg::String as StringMessage;

const INPUT_TOPIC: &str = "/fmu/out/vehicle_gps_position";
const OUTPUT_TOPIC: &str = "/drone_city_nav/simulation/gnss";
const HEADER: &str =
    "t_airborne_s,active,relayed,dropped,latitude_deg,longitude_deg,altitude_m,fix_type,eph_m\r\n";

struct Relay {
    player: FaultPlayer,
    faults: String,
    airborne_since_us: Option<u64>,
    relayed: u64,
    dropped: u64,
    /// The record so far, a row for every second of airborne time.
    record: String,
    last_row_s: Option<i64>,
    output: PathBuf,
    publisher: Publisher<SensorGps>,
    fault_publisher: Publisher<StringMessage>,
}

/// The record is replaced whole, so that a reader never meets half of it.
fn save(output: &Path, record: &str) {
    let mut temporary = output.as_os_str().to_owned();
    temporary.push(".part");
    if std::fs::write(&temporary, record).is_ok() {
        let _ = std::fs::rename(&temporary, output);
    }
}

impl Relay {
    fn on_landed(&mut self, message: VehicleLandDetected) {
        if !message.landed && self.airborne_since_us.is_none() {
            self.airborne_since_us = Some(message.timestamp);
            println!(
                "GNSS_FAULT_RELAY airborne_at_us={} faults='{}'",
                message.timestamp, self.faults
            );
        }
    }

    fn on_fix(&mut self, message: SensorGps) {
        let fix = Fix {
            timestamp_us: message.timestamp,
            latitude_deg: message.latitude_deg,
            longitude_deg: message.longitude_deg,
            altitude_m: message.altitude_msl_m,
            vel_n_mps: f64::from(message.vel_n_m_s),
            vel_e_mps: f64::from(message.vel_e_m_s),
            vel_d_mps: f64::from(message.vel_d_m_s),
            eph_m: f64::from(message.eph),
            epv_m: f64::from(message.epv),
            fix_type: message.fix_type,
            jamming_state: message.jamming_state,
            dropped: false,
        };
        // Seconds since the vehicle was airborne; nothing is played before.
        let t_s = self
            .airborne_since_us
            .map(|since_us| (message.timestamp as i64 - since_us as i64) as f64 * 1.0e-6);
        let played = match t_s {
            Some(t_s) => self.player.play(t_s, fix),
            None => fix,
        };
        if played.dropped {
            self.dropped += 1;
        } else {
            let relayed = SensorGps {
                timestamp: played.timestamp_us,
                latitude_deg: played.latitude_deg,
                longitude_deg: played.longitude_deg,
                altitude_msl_m: played.altitude_m,
                altitude_ellipsoid_m: message.altitude_ellipsoid_m
                    + (played.altitude_m - message.altitude_msl_m),
                fix_type: played.fix_type,
                eph: played.eph_m as f32,
                epv: played.epv_m as f32,
                jamming_state: played.jamming_state,
                vel_n_m_s: played.vel_n_mps as f32,
                vel_e_m_s: played.vel_e_mps as f32,
                vel_d_m_s: played.vel_d_mps as f32,
                ..message
            };
            let _ = self.publisher.publish(&relayed);
            self.relayed += 1;
        }
        let Some(t_s) = t_s else { return };
        let second = t_s.floor() as i64;
        if self.last_row_s != Some(second) {
            self.last_row_s = Some(second);
            let active = self.player.active_names(t_s);
            let _ = self.fault_publisher.publish(&StringMessage {
                data: active.clone(),
            });
            self.record.push_str(&format!(
                "{t_s:.1},{active},{},{},{:.7},{:.7},{:.2},{},{:.1}\r\n",
                self.relayed,
                self.dropped,
                played.latitude_deg,
                played.longitude_deg,
                played.altitude_m,
                played.fix_type,
                played.eph_m
            ));
            save(&self.output, &self.record);
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let faults = argument("--faults").unwrap_or_default();
    let seed = seed_argument();
    let input = argument("--input").unwrap_or_else(|| INPUT_TOPIC.to_string());
    let output_topic = argument("--output-topic").unwrap_or_else(|| OUTPUT_TOPIC.to_string());
    let output = PathBuf::from(
        argument("--output")
            .unwrap_or_else(|| usage_error("the following arguments are required: --output")),
    );
    let schedule = parse_faults(&faults)?;

    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("gnss_fault_relay")?;
    println!(
        "GNSS_FAULT_RELAY ready input={input} output={output_topic} faults={schedule:?} seed={seed}"
    );
    save(&output, HEADER);
    let worker = node.create_worker(Relay {
        player: FaultPlayer::new(schedule, seed),
        faults,
        airborne_since_us: None,
        relayed: 0,
        dropped: 0,
        record: HEADER.to_string(),
        last_row_s: None,
        output,
        publisher: node
            .create_publisher(output_topic.as_str().keep_last(50).best_effort().volatile())?,
        fault_publisher: node.create_publisher("/evaluation/gnss_fault".keep_last(1))?,
    });
    let _landed = worker.create_subscription(
        "/fmu/out/vehicle_land_detected"
            .keep_last(50)
            .best_effort()
            .volatile(),
        Relay::on_landed,
    )?;
    let _fixes = worker.create_subscription(
        input.as_str().keep_last(50).best_effort().volatile(),
        Relay::on_fix,
    )?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
