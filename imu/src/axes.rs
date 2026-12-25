//! How the board is mounted.

use crate::Sample;

/// An axis printed on the board, or the opposite of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    /// The X arrow.
    X,
    /// The Y arrow.
    Y,
    /// Out of the chip's top face.
    Z,
    /// Against the X arrow.
    NegX,
    /// Against the Y arrow.
    NegY,
    /// Out of the board's back.
    NegZ,
}

impl Axis {
    const fn unit(self) -> [i32; 3] {
        match self {
            Self::X => [1, 0, 0],
            Self::Y => [0, 1, 0],
            Self::Z => [0, 0, 1],
            Self::NegX => [-1, 0, 0],
            Self::NegY => [0, -1, 0],
            Self::NegZ => [0, 0, -1],
        }
    }

    const fn of(self, v: [i16; 3]) -> i32 {
        let u = self.unit();
        u[0] * v[0] as i32 + u[1] * v[1] as i32 + u[2] * v[2] as i32
    }
}

/// Which way the board's axes point on the robot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Axes([Axis; 3]);

impl Axes {
    /// The board flat, chip up, its X arrow to the front.
    pub const FLAT: Self = Self([Axis::X, Axis::Y, Axis::Z]);

    /// The board axis that points to the robot's front, to its left and up. `None` if no real board
    /// can be mounted like that (a mirror image): one of the three is wrong.
    #[must_use]
    pub const fn new(forward: Axis, left: Axis, up: Axis) -> Option<Self> {
        let (f, l, u) = (forward.unit(), left.unit(), up.unit());
        let turn = f[0] * (l[1] * u[2] - l[2] * u[1]) - f[1] * (l[0] * u[2] - l[2] * u[0])
            + f[2] * (l[0] * u[1] - l[1] * u[0]);
        if turn == 1 {
            Some(Self([forward, left, up]))
        } else {
            None
        }
    }

    /// One sample as ax, ay, az, gx, gy, gz in the robot's axes, still in counts.
    #[must_use]
    pub fn apply(self, s: &Sample) -> [i32; 6] {
        let [x, y, z] = self.0;
        [
            x.of(s.accel),
            y.of(s.accel),
            z.of(s.accel),
            x.of(s.gyro),
            y.of(s.gyro),
            z.of(s.gyro),
        ]
    }
}
