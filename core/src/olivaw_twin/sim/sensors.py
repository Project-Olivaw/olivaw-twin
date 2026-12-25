"""What the robot's sensors would say. The simulator's own truth never goes to a policy directly."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Imu:
    """Accelerometer and gyro with noise, a fixed bias, a full scale and steps of 16 bits.

    Defaults are the MPU-6500 datasheet: 300 ug/sqrt(Hz) and 0.01 deg/s/sqrt(Hz) of noise. The bias
    is what is left after the still calibration every robot does at start.
    """

    rate_hz: float
    rng: np.random.Generator
    accel_noise: float = 300e-6 * 9.80665
    gyro_noise: float = np.deg2rad(0.01)
    accel_bias: float = 0.05
    gyro_bias: float = np.deg2rad(0.1)
    accel_range: float = 4 * 9.80665
    gyro_range: float = float(np.deg2rad(1000))
    ideal: bool = False
    _bias: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        self._bias = np.concatenate([self.rng.normal(0, self.accel_bias, 3), self.rng.normal(0, self.gyro_bias, 3)])

    def read(self, accel: np.ndarray, gyro: np.ndarray) -> np.ndarray:
        """Six numbers: ax ay az gx gy gz."""
        x = np.concatenate([accel, gyro])
        if self.ideal:
            return x
        band = np.sqrt(self.rate_hz / 2)
        x = x + self._bias
        x[:3] += self.rng.normal(0, self.accel_noise * band, 3)
        x[3:] += self.rng.normal(0, self.gyro_noise * band, 3)
        full = np.array([self.accel_range] * 3 + [self.gyro_range] * 3)
        lsb = full / 32768
        return np.clip(np.round(x / lsb) * lsb, -full, full)


@dataclass
class Tilt:
    """The complementary filter most of the robots run: gyro in the short term, gravity in the long."""

    tau: float = 0.5
    roll: float | None = None
    pitch: float = 0.0

    def update(self, imu: np.ndarray, dt: float) -> tuple[float, float]:
        ax, ay, az, gx, gy, _ = imu
        roll, pitch = float(np.arctan2(ay, az)), float(np.arctan2(-ax, np.hypot(ay, az)))
        r0, p0 = (roll, pitch) if self.roll is None else (self.roll, self.pitch)
        k = self.tau / (self.tau + dt)
        self.pitch = k * (p0 + gy * dt) + (1 - k) * pitch
        out = k * (r0 + gx * dt) + (1 - k) * roll
        self.roll = out
        return out, self.pitch
