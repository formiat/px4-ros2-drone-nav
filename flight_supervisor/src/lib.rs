//! The flight supervisor (roadmap item 44, specification K104): the safety of a flight in a process of its own.
//! It hears the processes the vehicle flies by and declares the failsafe ladder's rung (K90) their silence asks
//! for, which the offboard executes; it reads the autopilot over MAVLink beside the stack's bridge; it takes a
//! station's commands (roadmap item 59, `docs/supervisor_interface.md`) and passes them to the stack on the
//! operator's channel; the main battery's return (K32) and the lost station's are its decisions. It never arms
//! the vehicle and never commands the autopilot a mode (K29). This library is its decisions, without a node.

pub mod area;
pub mod battery;
pub mod commands;
pub mod ladder;
pub mod link;
pub mod returns;
