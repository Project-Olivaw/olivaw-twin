"""The contract: names, units and signs every run uses, simulated or real.

A signal is `group.field`. Units are SI, angles are radians, and the frame is x forward, y left,
z up, on every robot. A run may carry signals that are not in this table, but then it must say
their unit. A signal that is in this table with another unit is an error, not a warning: two runs
that disagree on a unit must never be laid over each other.
"""

from __future__ import annotations

import fnmatch

# pattern -> (unit, meaning). The first match wins.
SIGNALS: dict[str, tuple[str, str]] = {
    # what the robot was asked to do
    "cmd.vx": ("m/s", "forward speed asked for"),
    "cmd.vy": ("m/s", "leftward speed asked for"),
    "cmd.yaw_rate": ("rad/s", "turn rate asked for, positive to the left"),
    "cmd.duty": ("1", "motor duty after every limit, -1 to 1"),
    "cmd.duty_*": ("1", "duty of one motor after every limit, -1 to 1"),
    "cmd.enable": ("1", "motor drivers switched on: 1, or 0 when the wheels turn freely"),
    "cmd.goal_*": ("rad", "joint angle the robot's own code gave a servo that is told nothing else"),
    "cmd.gait": ("1", "which of its gaits a legged robot uses, by the robot's own number"),
    "cmd.throttle": ("1", "collective thrust asked for, 0 to 1"),
    "cmd.roll": ("rad", "roll asked for"),
    "cmd.pitch": ("rad", "pitch asked for"),
    # what the robot measured
    "imu.ax": ("m/s2", "accelerometer x: +9.81 when x points up at rest"),
    "imu.ay": ("m/s2", "accelerometer y"),
    "imu.az": ("m/s2", "accelerometer z: +9.81 at rest on a level floor"),
    "imu.gx": ("rad/s", "gyro x"),
    "imu.gy": ("rad/s", "gyro y"),
    "imu.gz": ("rad/s", "gyro z, positive turning left"),
    "imu.temp": ("degC", "sensor temperature"),
    "est.roll": ("rad", "roll the robot believes"),
    "est.pitch": ("rad", "pitch the robot believes, positive nose down"),
    "est.pitch_rate": ("rad/s", "pitch rate the robot believes, positive nose down"),
    "est.pitch_*": ("rad", "pitch by another of the robot's filters, the one that is named"),
    "est.yaw": ("rad", "yaw the robot believes, positive to the left"),
    "est.x": ("m", "position the robot believes, from the start"),
    "est.y": ("m", "position the robot believes, from the start"),
    "est.z": ("m", "height the robot believes"),
    "est.vx": ("m/s", "forward speed the robot believes"),
    "est.*": ("", ""),
    "odom.x": ("m", "position from the wheel encoders alone, from the start"),
    "odom.y": ("m", "position from the wheel encoders alone, from the start"),
    "odom.yaw": ("rad", "yaw from the wheel encoders alone, positive to the left"),
    "odom.yaw_gyro": ("rad", "yaw from the gyro alone, its bias still in it"),
    "battery.v": ("V", "pack voltage under load"),
    "battery.a": ("A", "pack current, positive when discharging"),
    "motor.w_*": ("rad/s", "speed of an output shaft"),
    "motor.a_*": ("A", "motor current"),
    "motor.tau_*": ("Nm", "torque at an output shaft"),
    "motor.f_*": ("N", "thrust of one propeller"),
    "crank.angle": ("rad", "crank angle, unwrapped"),
    "crank.speed": ("rad/s", "crank speed"),
    "wheel.w_*": ("rad/s", "wheel speed"),
    "wheel.angle_*": ("rad", "wheel angle, unwrapped"),
    "joint.q_*": ("rad", "joint angle"),
    "joint.w_*": ("rad/s", "joint speed"),
    "joint.goal_*": ("rad", "joint angle asked for"),
    "joint.tau_*": ("Nm", "joint torque"),
    "fc.*": ("1", "flight controller: state, reason and flags, by the numbers of its own protocol"),
    # what really happened: the simulator, a camera or a tape measure, never the robot itself
    "truth.x": ("m", "position of the body origin"),
    "truth.y": ("m", "position of the body origin"),
    "truth.z": ("m", "height of the body origin"),
    "truth.roll": ("rad", "roll, positive right side down"),
    "truth.pitch": ("rad", "pitch, positive nose down"),
    "truth.yaw": ("rad", "yaw, positive to the left"),
    "truth.vx": ("m/s", "speed along the robot's own forward axis"),
    "truth.vy": ("m/s", "speed along the robot's own left axis"),
    "truth.vz": ("m/s", "vertical speed"),
    "truth.wz": ("rad/s", "turn rate"),
    "contact.*": ("N", "normal force on one foot or wheel"),
    "push.*": ("N", "disturbance applied to the body, world axes"),
    # the link itself
    "link.rtt": ("s", "round trip between this computer and the robot"),
    "link.lost": ("1", "frames lost since the start"),
}

SOURCES = ("sim", "real", "bench", "track")


def known(signal: str) -> tuple[str, str] | None:
    """(unit, meaning) of a signal in the contract, or None."""
    for pattern, entry in SIGNALS.items():
        if fnmatch.fnmatchcase(signal, pattern):
            return entry if entry[1] else None
    return None


def unit_of(signal: str, given: str | None = None) -> str:
    """The unit to store. Raises if the caller's unit contradicts the contract, or if neither says one."""
    entry = known(signal)
    if entry is None:
        if given is None:
            raise ValueError(f"{signal} is not in the contract (log/signals.py): give its unit")
        return given
    if given is not None and given != entry[0]:
        raise ValueError(f"{signal} is in {entry[0]} by contract, not {given}: convert it before logging")
    return entry[0]
