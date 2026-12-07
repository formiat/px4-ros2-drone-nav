//! The autopilot's IMU stream failing beside the flight, an evaluation component nobody tells the vehicle about
//! (specification K28; the register's entry on a hole of seconds, r720 and r723, where another task froze the
//! host). It relays the autopilot's IMU samples to the topic the estimators read, and on a fixed schedule drops
//! them for a while, as a stalled host or a lost link does (IMU_FAULTS=holes), or, as the real vehicle's
//! imperfection (roadmap item 35, K52, IMU_FAULTS=jitter), jitters their stamps and drops short runs of them as
//! the NTU VIRAL eee_01 recording shows a VN100 doing in flight. Its schedule never leaves this process; the
//! vehicle meets a hole only as samples that do not come. The samples' bytes are untouched but for the jitter
//! profile's stamp; the schedule runs on their own stamps, the simulation clock.

use std::fs::File;
use std::io::Write;
use std::path::PathBuf;

use drone_fault_relays::imu::{
    RELAY_SUFFIX, WINDOW_SAMPLES, in_a_hole, jittered_stamp_us, schedule, schedule_csv, window_row,
};
use drone_fault_relays::python_random::PythonRandom;
use drone_fault_relays::{argument, seed_argument, usage_error};
use rclrs::{Context, CreateBasicExecutor, IntoPrimitiveOptions, RclrsErrorFilter, SpinOptions};
use ros_env::px4_msgs::msg::SensorCombined;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let profile = argument("--profile")
        .unwrap_or_else(|| usage_error("the following arguments are required: --profile"));
    let seed = seed_argument();
    let topic = argument("--topic").unwrap_or_else(|| "/fmu/out/sensor_combined".to_string());
    let output = PathBuf::from(
        argument("--output")
            .unwrap_or_else(|| usage_error("the following arguments are required: --output")),
    );

    let holes = schedule(&profile, seed, 7200.0)?;
    let mut jitter = (profile == "jitter")
        .then(|| PythonRandom::from_text(&format!("imu_jitter_stamps:{seed}")));
    std::fs::write(output.with_extension("schedule.csv"), schedule_csv(&holes))?;

    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("imu_stream_faults")?;
    let publisher = node.create_publisher::<SensorCombined>(
        format!("{topic}{RELAY_SUFFIX}")
            .as_str()
            .keep_last(100)
            .best_effort()
            .volatile(),
    )?;
    // Every row goes to the file as it is written: the flight's end stops the process from outside.
    let mut log = File::create(&output)?;
    log.write_all(b"stamp_s,action\r\n")?;

    let mut previous_us = 0;
    let mut dropped = 0u64;
    let mut stamps_us = Vec::with_capacity(WINDOW_SAMPLES);
    let mut accel = Vec::with_capacity(WINDOW_SAMPLES);
    let mut gyro = Vec::with_capacity(WINDOW_SAMPLES);
    println!(
        "IMU_STREAM_FAULTS profile={profile} seed={seed} holes={}",
        holes.len()
    );
    let worker = node.create_worker(());
    let _subscription = worker.create_subscription(
        topic.as_str().keep_last(100).best_effort().volatile(),
        move |mut message: SensorCombined| {
            // The autopilot runs in lockstep on the simulation clock: its stamp, microseconds, is the
            // simulation time.
            let stamp_s = message.timestamp as f64 * 1.0e-6;
            if in_a_hole(&holes, stamp_s) {
                dropped += 1;
                if dropped % 25 == 1 || jitter.is_some() {
                    let _ = write!(log, "{stamp_s:.3},dropped\r\n");
                }
                return;
            }
            if let Some(rng) = jitter.as_mut() {
                message.timestamp = jittered_stamp_us(message.timestamp, previous_us, rng);
                previous_us = message.timestamp;
            }
            let _ = publisher.publish(&message);
            stamps_us.push(message.timestamp);
            accel.push(message.accelerometer_m_s2);
            gyro.push(message.gyro_rad);
            if stamps_us.len() >= WINDOW_SAMPLES {
                let _ = write!(
                    log,
                    "{stamp_s:.3},window,{}\r\n",
                    window_row(&stamps_us, &accel, &gyro).join(",")
                );
                stamps_us.clear();
                accel.clear();
                gyro.clear();
            }
        },
    )?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
