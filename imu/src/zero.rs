//! What the gyro reads when nothing turns.

/// Samples that must be still, one after another: 1.28 s at 100 Hz.
const NEEDED: i32 = 128;
/// Counts between the smallest and the largest reading of a still gyro: 48 are 1.5 deg/s.
const STILL: i32 = 48;

/// Finds the gyro's offset while the robot stands still, and takes it off every sample.
///
/// The datasheet allows an offset of 5 deg/s, enough to turn a heading by 300 degrees in a minute.
#[derive(Debug, Clone, Copy, Default)]
pub struct Zero {
    sum: [i32; 3],
    low: [i32; 3],
    high: [i32; 3],
    seen: i32,
    offset: Option<[i32; 3]>,
}

impl Zero {
    /// Nothing known yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            sum: [0; 3],
            low: [0; 3],
            high: [0; 3],
            seen: 0,
            offset: None,
        }
    }

    /// The offset, once found.
    #[must_use]
    pub const fn offset(&self) -> Option<[i32; 3]> {
        self.offset
    }

    /// Correct one sample (ax ay az gx gy gz). Returns true for the sample that found the offset.
    pub fn apply(&mut self, v: &mut [i32; 6]) -> bool {
        let found = self.offset.is_none() && self.watch([v[3], v[4], v[5]]);
        if let Some(o) = self.offset {
            for (x, o) in v[3..].iter_mut().zip(o) {
                *x -= o;
            }
        }
        found
    }

    fn watch(&mut self, gyro: [i32; 3]) -> bool {
        if self.seen == 0 {
            (self.sum, self.low, self.high) = ([0; 3], gyro, gyro);
        }
        self.seen += 1;
        for (i, g) in gyro.into_iter().enumerate() {
            self.sum[i] += g;
            self.low[i] = self.low[i].min(g);
            self.high[i] = self.high[i].max(g);
            if self.high[i] - self.low[i] > STILL {
                self.seen = 0; // it moved: start again
                return false;
            }
        }
        if self.seen < NEEDED {
            return false;
        }
        self.offset = Some(self.sum.map(|s| (s + s.signum() * NEEDED / 2) / NEEDED));
        true
    }
}
