"""What Lazaro's firmware is connected to, besides the servos: the IMU chip and the USB port.

Both follow `lazaro_sim` (sensors.py and power.py), the simulator its policies were trained in, so
that they meet here the same robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

G = 9.81        # as in its model.xml


@dataclass
class Chip:
    """MPU-6500: a low-pass filter, a sample every 10 ms, a fixed error, noise, and 16-bit counts."""

    hw: dict[str, Any]                      # [imu] of hardware.toml
    rng: np.random.Generator
    noise: float = 1.0                      # times the datasheet's; 0 is a perfect chip
    accel_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))         # g
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))          # rad/s
    mount: np.ndarray = field(default_factory=lambda: np.eye(3))                # how crooked it sits
    raw: np.ndarray = field(default_factory=lambda: np.zeros(6, dtype=np.int64))
    _low: np.ndarray | None = None
    _wait: float = 0.0

    def __post_init__(self) -> None:
        turn = self.mount @ np.array(self.hw["mount_rotation"], dtype=float).T
        self._turn = np.kron(np.eye(2), turn)
        self._per_count = np.array([32768 / self.hw["accel_range_g"]] * 3 + [32768 / math.radians(self.hw["gyro_range_dps"])] * 3)

    def step(self, accel: np.ndarray, gyro: np.ndarray, dt: float) -> None:
        """One physics step."""
        x = self._turn @ np.concatenate([accel / G, gyro])
        if self._low is None:
            self._low = x.copy()
        self._low += (1 - math.exp(-2 * math.pi * self.hw["dlpf_hz"] * dt)) * (x - self._low)
        self._wait -= dt
        if self._wait <= 0:
            self._wait += 1 / self.hw["sample_hz"]
            a = self._low[:3] + self.accel_bias + self.rng.normal(0, self.hw["accel_noise_mg"] / 1000 * self.noise, 3)
            g = self._low[3:] + self.gyro_bias + self.rng.normal(0, math.radians(self.hw["gyro_noise_dps"]) * self.noise, 3)
            self.raw = np.clip(np.round(np.concatenate([a, g]) * self._per_count), -32768, 32767).astype(np.int64)

    def si(self) -> np.ndarray:
        """The last sample in m/s2 and rad/s."""
        return self.raw / self._per_count * np.array([G] * 3 + [1.0] * 3)


@dataclass
class Port:
    """A USB port: its voltage falls with the current, and it gives up after too much for too long."""

    volts: float
    ohm: float
    board_a: float                          # the ESP32 with its radio
    limit_a: float
    hold_s: float                           # what the capacitor bridges
    amps: float = 0.0
    top_a: float = 0.0
    over_s: float = 0.0
    gave_up: bool = False

    def step(self, servos_a: float, dt: float) -> None:
        self.amps = servos_a + self.board_a
        self.top_a = max(self.top_a, self.amps)
        # the capacitor fills about half as fast as it empties
        self.over_s = self.over_s + dt if self.amps > self.limit_a else max(0.0, self.over_s - dt / 2)
        self.gave_up = self.gave_up or self.over_s > self.hold_s

    @property
    def v(self) -> float:
        return max(self.volts - self.ohm * self.amps, 0.0)
