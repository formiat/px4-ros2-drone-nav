//! The simulator's fault relays (roadmap item 56, the first rewrite in Rust): evaluation components that stand
//! in a stream beside the flight and fail it on a seeded schedule. The vehicle is never told; no production node
//! reads a schedule. The schedules are the ones the Python relays drew from the same seeds, so a flight flown
//! under a seed before the rewrite meets the same faults after it.

pub mod camera;
pub mod gnss;
pub mod imu;
pub mod python_random;

/// The value of `--name value` or `--name=value` on the command line, as the launching script gives it.
pub fn argument(name: &str) -> Option<String> {
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        if argument == name {
            return arguments.next();
        }
        if let Some(value) = argument
            .strip_prefix(name)
            .and_then(|rest| rest.strip_prefix('='))
        {
            return Some(value.to_string());
        }
    }
    None
}

/// An argument the relay cannot run without, or an argument that does not parse: the usage error's exit code.
pub fn usage_error(message: &str) -> ! {
    eprintln!("error: {message}");
    std::process::exit(2)
}

/// `--seed`, zero when not given.
pub fn seed_argument() -> i64 {
    argument("--seed").map_or(0, |text| {
        text.parse()
            .unwrap_or_else(|_| usage_error("--seed is not an integer"))
    })
}
