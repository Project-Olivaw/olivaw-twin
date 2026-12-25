//! Telemetry frames from a robot to a computer, the same bytes over USB, Wi-Fi or a radio.
//!
//! * **The frames describe themselves.** The robot sends the name, unit and scale of every number,
//!   so the computer needs no table per robot, and a recording can be read years later.
//! * **Integers only.** Raw sensor counts go out as they are; the scale goes out once. Nothing here
//!   needs a floating point unit, an allocator or `std`.
//! * **Text can share the cable.** On a byte stream a frame sits between two zero bytes, and a text
//!   log never contains a zero.
//! * **It only reports.** There is no frame that moves a robot, on purpose: motion commands belong
//!   to the link that has the watchdog and the emergency stop.
//!
//! The byte layout is in `docs/02-wire.md`. `fixtures/wire.json` holds the same frames for this
//! crate and for the Python side, and both are tested against it.

#![cfg_attr(not(test), no_std)]

mod bytes;
pub mod cobs;
mod crc;
mod stream;
mod telemeter;

pub use crc::crc16;
pub use stream::{Piece, StreamDecoder};
pub use telemeter::{Error, Field, Framing, Group, Level, Telemeter, Ty};

/// First byte of every frame.
pub const MAGIC: u8 = 0xDA;
/// Version of the layout, sent in the hello frame.
pub const VERSION: u8 = 1;
/// Longest frame before stuffing: one COBS block, and well under a Wi-Fi datagram.
pub const MAX_FRAME: usize = 250;
/// Room any encoded frame needs: the frame, the COBS code byte and a zero on each side.
pub const MAX_ENCODED: usize = MAX_FRAME + 3;

/// What a frame is. The second byte.
pub mod kind {
    /// Who is talking: version, boot number, name, firmware.
    pub const HELLO: u8 = 1;
    /// Name, unit and scale of one number.
    pub const FIELD: u8 = 2;
    /// One sample of a group.
    pub const DATA: u8 = 3;
    /// Something that happened, as text.
    pub const EVENT: u8 = 4;
    /// Computer to robot: answer with your clock.
    pub const PING: u8 = 5;
    /// Robot to computer: the token of the ping and the robot's clock.
    pub const PONG: u8 = 6;
    /// Computer to robot: send the hello and every field again.
    pub const DESCRIBE: u8 = 7;
}

#[cfg(test)]
#[allow(clippy::format_collect)]
mod tests;
