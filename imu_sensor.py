#!/usr/bin/env python3
"""IMU sources for the EKF: the real BNO086, and a fake one for runs with no IMU attached.

Both follow the Sensor interface in sensor_runner.py, and poll() returns ImuSamples, oldest first.
"""
import math
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from bno086 import BNO086, KV_RE
from ekf_localizer_new import ACCEL_STDEV, DEFAULT_HZ, GYRO_STDEV

STALE_AFTER_S = 1.0


@dataclass(frozen=True)
class ImuSample:
    t: float  # seconds; only differences matter, so each source can use its own clock
    accel: tuple[float, float] | None  # body frame m/s^2, (forward, left); None if this reading is invalid
    gyro: float | None  # yaw rate in rad/s, counter-clockwise positive; None if this reading is invalid


class Bno086Sensor:
    """A BNO086 on a serial port. Assumes its x axis points forward on the kart and its z axis points up.

    Reads the bytes itself instead of calling BNO086.run(), which only keeps the newest
    sample and can wait on a partial line. BNO086 still opens the port and parses the lines.
    """

    kind = "imu"

    def __init__(self, port, baudrate=460800, name="IMU"):
        self.name = name
        self.imu = BNO086(port, baudrate, donkey=False)
        self.imu.ser.reset_input_buffer()
        self.buf = b""
        self.t = 0.0  # sum of the board's t_ms steps, in seconds
        self.prev_t_ms = None
        self.prev_seq = None
        self.missed = 0  # samples lost between the board and here, going by seq
        self.count = 0
        self.latest = None
        self.last_rx = None  # monotonic time of the last sample
        self.recent_t = deque(maxlen=50)  # for the rate shown in the status text

    def start(self):
        pass  # no background thread; poll() does all the reading

    def stop(self):
        self.imu.shutdown()

    def poll(self):
        """Return an ImuSample for each complete line received since the last call. Never blocks."""
        waiting = self.imu.ser.in_waiting
        if not waiting:
            return []
        self.buf += self.imu.ser.read(waiting)
        *lines, self.buf = self.buf.split(b"\n")  # the last piece is a partial line, kept for next time
        samples = []
        for line in lines:
            parsed = self.imu._parse_line(line.decode(errors="ignore").strip())
            sample = self._make_sample(parsed) if parsed else None
            if sample:
                samples.append(sample)
        if samples:
            self.count += len(samples)
            self.latest = samples[-1]
            self.last_rx = time.monotonic()
        return samples

    def _make_sample(self, parsed):
        t_ms, seq = parsed["t_ms"], parsed["seq"]
        if t_ms is None:
            return None
        # time from the board's clock: samples read in one batch all arrive at about the same moment here.
        # A negative step means the board restarted, and dt must never go negative.
        if self.prev_t_ms is not None:
            self.t += max(t_ms - self.prev_t_ms, 0) / 1000
        self.prev_t_ms = t_ms
        if seq is not None:
            if self.prev_seq is not None and seq > self.prev_seq + 1:
                self.missed += seq - self.prev_seq - 1
            self.prev_seq = seq

        # a NaN would stay in the EKF state forever, so a bad reading becomes None
        fields = dict(KV_RE.findall(parsed["raw"]))
        lin_ax, lin_ay, _ = parsed["lin_accel"]
        _, _, gz_dps = parsed["gyro_dps"]
        accel = (lin_ax, lin_ay) if fields.get("lin_ok") != "0" and math.isfinite(lin_ax + lin_ay) else None
        gyro = math.radians(gz_dps) if fields.get("gyro_ok") != "0" and math.isfinite(gz_dps) else None
        if accel is None and gyro is None:
            return None
        self.recent_t.append(self.t)
        return ImuSample(self.t, accel, gyro)

    def status_lines(self):
        if self.latest is None:
            return ["IMU         no samples yet"]
        span = self.recent_t[-1] - self.recent_t[0]
        rate = f"{(len(self.recent_t) - 1) / span:.0f} Hz" if span > 0 else "-- Hz"
        accel = f"{self.latest.accel[0]:+.3f} m/s^2" if self.latest.accel else "--"
        gyro = f"{math.degrees(self.latest.gyro):+.2f} deg/s" if self.latest.gyro is not None else "--"
        return [f"IMU         {rate}, fwd accel {accel}, yaw rate {gyro}, {self.count} samples, {self.missed} missed"]

    def is_stale(self):
        return self.last_rx is None or time.monotonic() - self.last_rx > STALE_AFTER_S


class FakeImu:
    """Reports a stationary kart plus noise at the datasheet stdevs, so the covariance grows between GPS fixes."""

    kind = "imu"

    def __init__(self, hz=DEFAULT_HZ, name="Fake IMU"):
        self.name = name
        self.hz = hz
        self.rng = np.random.default_rng()
        self.next_t = None

    def start(self):
        self.next_t = time.monotonic()

    def stop(self):
        pass

    def poll(self):
        samples = []
        now = time.monotonic()
        while self.next_t <= now:
            ax, ay = self.rng.normal(0, ACCEL_STDEV, 2)
            samples.append(ImuSample(self.next_t, (ax, ay), self.rng.normal(0, GYRO_STDEV)))
            self.next_t += 1 / self.hz
        return samples

    def status_lines(self):
        return [f"IMU         fake: stationary kart at {self.hz} Hz"]

    def is_stale(self):
        return False
