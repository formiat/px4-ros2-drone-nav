//! Roadmap item 17 stage 5: the camera stream's failures, beside the flight.
//!
//! An evaluation component nobody tells the vehicle about: it relays the stereo pair's images from the simulator
//! to the topics the vehicle's camera driver reads, and on a seeded schedule drops them for a while or hands them
//! over late, both cameras alike, as a camera link that loses or stalls its frames does (STREAM_FAULTS, seeded by
//! STREAM_FAULT_SEED). Its schedule never leaves this process; the vehicle meets a failure only as frames that do
//! not come, or come old.
//!
//! The frames are relayed as the bytes they arrive in, their pixels never decoded (so through the Gazebo
//! Transport wrapper's C layer: its typed layer decodes a frame and encodes it again); the schedule runs on
//! their own stamps, the simulation clock. Under the imperfections profile (roadmap item 35, K52) every frame's stamp is moved by
//! --stamp-offset-ms.

use std::collections::VecDeque;
use std::ffi::{CString, c_char, c_void};
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::mpsc;

use drone_fault_relays::camera::{RELAY_SUFFIX, fault_at, relayed_frame, schedule, schedule_csv};
use drone_fault_relays::{argument, seed_argument, usage_error};
use gz_transport_sys as ffi;

const SIDES: [&str; 2] = ["left", "right"];

/// What a subscription hands its callback: the side it listens to and the way to the main thread.
struct Listener {
    index: usize,
    offset_ns: i64,
    frames: mpsc::Sender<(usize, f64, Vec<u8>)>,
}

unsafe extern "C" fn on_frame(
    data: *const c_char,
    size: usize,
    _type: *const c_char,
    listener: *mut c_void,
) {
    // SAFETY: Gazebo Transport hands over `size` bytes that live through this call, and the listener the
    // subscription was given, which it keeps until `drop_listener`.
    let (data, listener) = unsafe {
        (
            std::slice::from_raw_parts(data.cast::<u8>(), size),
            &*listener.cast::<Listener>(),
        )
    };
    let (stamp_s, frame) = relayed_frame(data, listener.offset_ns);
    let _ = listener.frames.send((listener.index, stamp_s, frame));
}

unsafe extern "C" fn drop_listener(listener: *mut c_void) {
    // SAFETY: called once, with the pointer `Box::into_raw` gave.
    drop(unsafe { Box::from_raw(listener.cast::<Listener>()) });
}

fn main() -> Result<ExitCode, Box<dyn std::error::Error>> {
    let required = |name: &str| {
        argument(name).unwrap_or_else(|| {
            usage_error(&format!("the following arguments are required: {name}"))
        })
    };
    let (world, model, profile) = (
        required("--world"),
        required("--model"),
        required("--profile"),
    );
    let seed = seed_argument();
    let output = PathBuf::from(required("--output"));
    let stamp_offset_ms: f64 = argument("--stamp-offset-ms").map_or(0.0, |text| {
        text.parse()
            .unwrap_or_else(|_| usage_error("--stamp-offset-ms is not a number"))
    });
    let offset_ns = (stamp_offset_ms * 1.0e6).round_ties_even() as i64;

    let faults = schedule(&profile, seed, 7200.0)?;
    std::fs::write(output.with_extension("schedule.csv"), schedule_csv(&faults))?;
    // A frame is 3.7 MB, and a relayed one is held in several buffers of that size at once, in this code and in
    // Gazebo Transport's. With its thresholds left to adapt, the C library gives such buffers back to the system
    // after every frame and maps them again for the next: the relay then spends in the kernel's page faults
    // more than in its own code (measured at four times the flown rate: 44 % of a core, and 25 % with the
    // thresholds fixed above a frame's size, when the heap keeps the buffers).
    // SAFETY: mallopt only sets parameters of the allocator, before any other thread exists.
    unsafe {
        libc::mallopt(libc::M_MMAP_THRESHOLD, 32 << 20);
        libc::mallopt(libc::M_TRIM_THRESHOLD, 128 << 20);
    }
    // SAFETY: a null partition is the default one. The node and its publishers live to the process' end.
    let node = unsafe { ffi::nodeCreate(std::ptr::null()).as_mut() }
        .ok_or("cannot create a Gazebo Transport node")?;
    // Every row goes to the file as it is written: the flight's end stops the process from outside.
    let mut log = File::create(&output)?;
    log.write_all(b"side,stamp_s,action\r\n")?;

    // Both sides' frames come to this thread in the order they arrived: a publisher is not shared with
    // Gazebo Transport's own threads.
    let (sender, frames) = mpsc::channel();
    let mut publishers = Vec::new();
    let mut held = [VecDeque::new(), VecDeque::new()];
    for (index, side) in SIDES.iter().enumerate() {
        let topic =
            format!("/world/{world}/model/{model}/link/stereo_tof_link/sensor/stereo_{side}/image");
        let relayed = CString::new(format!("{topic}{RELAY_SUFFIX}"))?;
        let topic_c = CString::new(topic.as_str())?;
        let listener = Box::new(Listener {
            index,
            offset_ns,
            frames: sender.clone(),
        });
        // SAFETY: the strings end in NUL and live through the calls; the subscription owns its listener,
        // which the callbacks only read (a channel's sender is shared between threads).
        let (publisher, subscribed) = unsafe {
            (
                ffi::nodeAdvertise(node, relayed.as_ptr(), c"gz.msgs.Image".as_ptr()).as_mut(),
                ffi::nodeSubscribeOwned(
                    node,
                    topic_c.as_ptr(),
                    on_frame,
                    Box::into_raw(listener).cast(),
                    drop_listener,
                ),
            )
        };
        publishers.push(publisher.ok_or("cannot advertise the relayed frames")?);
        if !subscribed {
            eprintln!("cannot subscribe to {topic}");
            return Ok(ExitCode::FAILURE);
        }
    }
    println!(
        "CAMERA_STREAM_FAULTS profile={profile} seed={seed} faults={} stamp_offset_ms={stamp_offset_ms}",
        faults.len()
    );
    for (index, stamp_s, frame) in frames {
        let side = SIDES[index];
        held[index].push_back((stamp_s, frame));
        while let Some((first_s, _)) = held[index].front() {
            let first_s = *first_s;
            let late = fault_at(&faults, first_s);
            if late.is_some_and(|fault| fault.delay_s == 0.0) {
                held[index].pop_front();
                let _ = write!(log, "{side},{first_s:.3},dropped\r\n");
                continue;
            }
            let delay_s = late.map_or(0.0, |fault| fault.delay_s);
            if stamp_s - first_s + 1.0e-6 < delay_s {
                break;
            }
            let Some((_, first)) = held[index].pop_front() else {
                break;
            };
            // SAFETY: the publisher is used by this thread alone; the bytes live through the call.
            let _ = unsafe {
                ffi::publisherPublish(publishers[index], first.as_ptr().cast(), first.len())
            };
            if delay_s > 0.0 {
                let _ = write!(log, "{side},{first_s:.3},late_{delay_s:.3}\r\n");
            }
        }
    }
    Ok(ExitCode::SUCCESS)
}
