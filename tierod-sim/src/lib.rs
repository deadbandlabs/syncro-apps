//! Steering wheel FFB model
//!
//! No IO, unit tests cover descriptor PID state machine and mixer

pub mod desc;
pub mod mix;
pub mod pid;

pub use mix::MixConfig;
pub use pid::{Cmd, Payload, Pid, WheelEffect};
