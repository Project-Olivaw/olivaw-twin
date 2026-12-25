//! The MPU-6500 (GY-6500 board) for telemetry and for control, the same for every robot.
//!
//! One setting for all of them, so runs can be compared: accelerometer 4 g, gyro 1000 deg/s, 41 Hz
//! low-pass, which is what the simulator's `Imu` assumes. The scale of each number is in [`FIELDS`],
//! next to the registers that make it true.
//!
//! Counts stay integers and are only turned into the robot's axes ([`Axes`]): x forward, y left, z up.

#![cfg_attr(not(test), no_std)]

mod axes;
mod driver;
mod zero;

pub use axes::{Axes, Axis};
pub use driver::{ACCEL_1G, Error, FIELDS, Mpu6500, Sample};
pub use zero::Zero;

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests;
