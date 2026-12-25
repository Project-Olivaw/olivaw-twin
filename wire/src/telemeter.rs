//! The robot's side: it owns the list of numbers and turns samples into frames.

use crate::bytes::Put;
use crate::{MAGIC, MAX_FRAME, VERSION, cobs, crc16, kind};

/// How a number travels. Values are passed as `i32` and must fit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Ty {
    /// `0..=255`
    U8 = 1,
    /// `0..=65535`
    U16 = 2,
    /// `-32768..=32767`
    I16 = 3,
    /// The whole `i32`
    I32 = 4,
}

impl Ty {
    const fn range(self) -> (i32, i32) {
        match self {
            Self::U8 => (0, 0xFF),
            Self::U16 => (0, 0xFFFF),
            Self::I16 => (-0x8000, 0x7FFF),
            Self::I32 => (i32::MIN, i32::MAX),
        }
    }

    const fn size(self) -> usize {
        match self {
            Self::U8 => 1,
            Self::U16 | Self::I16 => 2,
            Self::I32 => 4,
        }
    }
}

/// One number: `value = raw * num * 10^exp`, in `unit`.
///
/// Names and units follow the contract in `core/src/olivaw_twin/log/signals.py`: the computer
/// refuses a known name with another unit.
#[derive(Debug, Clone, Copy)]
pub struct Field {
    /// The field, without its group: `ax`, `v`, `duty_left`.
    pub name: &'static str,
    /// `m/s2`, `rad/s`, `V`, `1` for a plain number.
    pub unit: &'static str,
    /// How it travels.
    pub ty: Ty,
    /// Scale, an integer.
    pub num: i32,
    /// Scale, a power of ten.
    pub exp: i8,
}

impl Field {
    /// A field with its scale.
    #[must_use]
    pub const fn new(name: &'static str, unit: &'static str, ty: Ty, num: i32, exp: i8) -> Self {
        Self {
            name,
            unit,
            ty,
            num,
            exp,
        }
    }
}

/// Numbers sampled at the same moment.
#[derive(Debug, Clone, Copy)]
pub struct Group {
    /// `imu`, `cmd`, `battery`.
    pub name: &'static str,
    /// Its fields, in the order the values are given.
    pub fields: &'static [Field],
}

/// How the frame travels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Framing {
    /// A byte stream (USB, UART): zero, stuffed frame, zero. Text may be written between frames.
    Stream,
    /// A packet that keeps its own borders (UDP, a radio, an MQTT payload): the bare frame.
    Packet,
}

/// How serious an event is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Level {
    /// Normal: armed, a mode change.
    Info = 0,
    /// The robot carries on, but look at it.
    Warn = 1,
    /// The robot stopped itself.
    Fault = 2,
}

/// Why no frame was made.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The output buffer is shorter than [`MAX_ENCODED`](crate::MAX_ENCODED), or the group is too long.
    TooLong,
    /// The group number is not in the table.
    NoGroup,
    /// Not as many values as the group has fields.
    Count,
}

/// Turns samples into frames. One per link, because it numbers the frames of that link.
#[derive(Debug, Clone)]
pub struct Telemeter {
    name: &'static str,
    firmware: &'static str,
    boot: u16,
    groups: &'static [Group],
    framing: Framing,
    seq: u8,
    /// Position in the description: 0 is the hello, then every field in order.
    next: usize,
    clipped: u32,
}

impl Telemeter {
    /// `boot` tells one power-up from the next: a random number or a counter in flash.
    #[must_use]
    pub const fn new(
        name: &'static str,
        firmware: &'static str,
        boot: u16,
        groups: &'static [Group],
        framing: Framing,
    ) -> Self {
        Self {
            name,
            firmware,
            boot,
            groups,
            framing,
            seq: 0,
            next: 0,
            clipped: 0,
        }
    }

    /// Values that did not fit their type and were held at its limit. Not zero means a wrong scale.
    #[must_use]
    pub const fn clipped(&self) -> u32 {
        self.clipped
    }

    /// How many frames describe everything: the hello and one per field.
    #[must_use]
    pub fn description_len(&self) -> usize {
        1 + self.groups.iter().map(|g| g.fields.len()).sum::<usize>()
    }

    /// The next frame of the description, round and round. Send all of them at the start, then one
    /// every few hundred milliseconds, so a computer that joins late understands the stream.
    ///
    /// # Errors
    /// [`Error::TooLong`] if `out` is shorter than [`MAX_ENCODED`](crate::MAX_ENCODED).
    pub fn describe(&mut self, out: &mut [u8]) -> Result<usize, Error> {
        let at = self.next;
        self.next = (at + 1) % self.description_len();
        let (name, firmware, boot) = (self.name, self.firmware, self.boot);
        if at == 0 {
            return self.frame(kind::HELLO, out, |p| {
                p.u8(VERSION);
                p.bytes(&boot.to_le_bytes());
                p.text(name, 32);
                p.text(firmware, 48);
            });
        }
        let mut left = at - 1;
        for (g, group) in self.groups.iter().enumerate() {
            if left < group.fields.len() {
                let f = &group.fields[left];
                #[allow(clippy::cast_possible_truncation)] // a group longer than 255 cannot be sent anyway
                return self.frame(kind::FIELD, out, |p| {
                    p.bytes(&[g as u8, left as u8, group.fields.len() as u8, f.ty as u8]);
                    p.bytes(&f.num.to_le_bytes());
                    p.bytes(&f.exp.to_le_bytes());
                    p.text(group.name, 24);
                    p.text(f.name, 24);
                    p.text(f.unit, 12);
                });
            }
            left -= group.fields.len();
        }
        Err(Error::NoGroup)
    }

    /// One sample of group number `group`. `t_us` is the robot's clock when the numbers were
    /// **measured**, not when they are sent; it may wrap.
    ///
    /// # Errors
    /// [`Error::NoGroup`], [`Error::Count`] or [`Error::TooLong`].
    pub fn data(&mut self, group: usize, t_us: u32, values: &[i32], out: &mut [u8]) -> Result<usize, Error> {
        let g = self.groups.get(group).ok_or(Error::NoGroup)?;
        if values.len() != g.fields.len() {
            return Err(Error::Count);
        }
        let mut clipped = 0;
        #[allow(clippy::cast_possible_truncation)]
        let made = self.frame(kind::DATA, out, |p| {
            p.u8(group as u8);
            p.bytes(&t_us.to_le_bytes());
            for (f, &v) in g.fields.iter().zip(values) {
                let (lo, hi) = f.ty.range();
                clipped += u32::from(v < lo || v > hi);
                p.bytes(&v.clamp(lo, hi).to_le_bytes()[..f.ty.size()]);
            }
        });
        self.clipped = self.clipped.wrapping_add(clipped);
        made
    }

    /// Something that happened. Longer texts are cut at 120 bytes.
    ///
    /// # Errors
    /// [`Error::TooLong`] if `out` is too short.
    pub fn event(&mut self, t_us: u32, level: Level, text: &str, out: &mut [u8]) -> Result<usize, Error> {
        self.frame(kind::EVENT, out, |p| {
            p.bytes(&t_us.to_le_bytes());
            p.u8(level as u8);
            p.text(text, 120);
        })
    }

    /// Answer a frame from the computer (one that [`StreamDecoder`](crate::StreamDecoder) or
    /// [`check`](crate::StreamDecoder::check) accepted). `None` when there is nothing to answer.
    pub fn answer(&mut self, frame: &[u8], t_us: u32, out: &mut [u8]) -> Option<usize> {
        match (*frame.get(1)?, frame.get(3..frame.len().checked_sub(2)?)?) {
            (kind::PING, token) if token.len() == 4 => {
                let mut copy = [0u8; 4];
                copy.copy_from_slice(token);
                self.frame(kind::PONG, out, |p| {
                    p.bytes(&copy);
                    p.bytes(&t_us.to_le_bytes());
                })
                .ok()
            }
            (kind::DESCRIBE, _) => {
                self.next = 0;
                None
            }
            _ => None,
        }
    }

    fn frame(&mut self, kind: u8, out: &mut [u8], body: impl FnOnce(&mut Put)) -> Result<usize, Error> {
        let mut raw = [0u8; MAX_FRAME];
        let mut p = Put::new(&mut raw);
        p.bytes(&[MAGIC, kind, self.seq]);
        body(&mut p);
        let crc = crc16(&p.buf[..p.len]);
        p.bytes(&crc.to_le_bytes());
        if p.full {
            return Err(Error::TooLong);
        }
        let len = p.len;
        let n = match self.framing {
            Framing::Packet => {
                out.get_mut(..len).ok_or(Error::TooLong)?.copy_from_slice(&raw[..len]);
                len
            }
            Framing::Stream => {
                let end = out.len();
                if end < 3 {
                    return Err(Error::TooLong);
                }
                let n = cobs::encode(&raw[..len], &mut out[1..end - 1]).ok_or(Error::TooLong)?;
                out[0] = 0;
                out[n + 1] = 0;
                n + 2
            }
        };
        self.seq = self.seq.wrapping_add(1);
        Ok(n)
    }
}
