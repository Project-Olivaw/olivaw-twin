//! Cutting a byte stream into frames and text.

use crate::{MAGIC, MAX_ENCODED, MAX_FRAME, cobs, crc16};

/// What one piece of the stream was.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Piece<'a> {
    /// A frame whose magic and checksum are right.
    Frame(&'a [u8]),
    /// Anything else: a log line, or a damaged frame.
    Text(&'a [u8]),
}

/// Feed it every byte that arrives.
#[derive(Debug, Clone)]
pub struct StreamDecoder {
    held: [u8; MAX_ENCODED],
    len: usize,
    out: [u8; MAX_ENCODED],
}

impl Default for StreamDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl StreamDecoder {
    /// An empty decoder.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            held: [0; MAX_ENCODED],
            len: 0,
            out: [0; MAX_ENCODED],
        }
    }

    /// The frame in a packet that kept its borders, or `None` if it is damaged or not ours.
    #[must_use]
    pub fn check(frame: &[u8]) -> Option<&[u8]> {
        let body = frame.len().checked_sub(2)?;
        let right = frame.len() >= 5
            && frame.len() <= MAX_FRAME
            && frame[0] == MAGIC
            && crc16(&frame[..body]).to_le_bytes() == frame[body..];
        right.then_some(frame)
    }

    /// Feed one byte. Returns a piece when this byte closed one.
    pub fn push(&mut self, byte: u8) -> Option<Piece<'_>> {
        if byte == 0 {
            let n = core::mem::take(&mut self.len);
            if n == 0 {
                return None;
            }
            if let Some(m) = cobs::decode(&self.held[..n], &mut self.out)
                && Self::check(&self.out[..m]).is_some()
            {
                return Some(Piece::Frame(&self.out[..m]));
            }
            return Some(Piece::Text(&self.held[..n]));
        }
        if self.len == self.held.len() {
            // too long for a frame: it is text, hand it out and start again with this byte
            self.out = self.held;
            self.held[0] = byte;
            self.len = 1;
            return Some(Piece::Text(&self.out));
        }
        self.held[self.len] = byte;
        self.len += 1;
        // The second stuffed byte of a frame is the magic. If it is not, this is text, and a line of
        // text is handed out at its end instead of waiting for the next frame.
        if byte == b'\n' && self.len >= 2 && self.held[1] != MAGIC {
            let n = core::mem::take(&mut self.len);
            return Some(Piece::Text(&self.held[..n]));
        }
        None
    }
}
