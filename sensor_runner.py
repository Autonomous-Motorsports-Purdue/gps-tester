#!/usr/bin/env python3
"""Runs EKF_Localizer on whichever sensors it is given, so a test only has to choose the list.

    SensorEkfRunner([GpsSensor("COM5"), FakeImu()])         # GPS only
    SensorEkfRunner([Bno086Sensor("COM6")])                 # IMU only
    SensorEkfRunner([GpsSensor("COM5"), Bno086Sensor("COM6")])
"""
import math
import os
import time
from typing import Protocol

import numpy as np

from ekf_gps_viewer import EkfRunner
from ekf_localizer_new import GEM_GPS_OFFSET_M, rotate_2d_vector
from gps_sensor import GpsFix
from imu_sensor import ImuSample

START_HEADING = math.pi / 2  # assume the kart starts facing north
POLL_INTERVAL_S = 0.005
IMU_TRAIL_INTERVAL_S = 0.1  # IMU samples add to the EKF trail this often, so they don't flush out older points


class Sensor(Protocol):
    name: str
    kind: str  # "gps" or "imu"

    def start(self): ...
    def stop(self): ...
    def poll(self) -> list: ...  # never blocks; new GpsFix or ImuSample measurements, oldest first
    def status_lines(self) -> list[str]: ...
    def is_stale(self) -> bool: ...


class SensorEkfRunner(EkfRunner):
    """Polls every sensor in one loop and feeds what comes back to the EKF.

    With a GPS, the EKF starts on the first RTK FIXED fix. With no GPS there is nothing to
    wait for, so it starts straight away at init_pos, or (0, 0) if that isn't set.
    """

    ekf_waiting_text = "waiting for RTK FIXED"

    def __init__(self, sensors, init_pos=None, log_path=None):
        # each IMU source has its own clock, and the EKF takes its predict dt from consecutive timestamps
        if sum(sensor.kind == "imu" for sensor in sensors) > 1:
            raise ValueError("only one IMU source can drive the predict step")
        super().__init__([sensor.name for sensor in sensors if sensor.kind == "gps"], init_pos)
        self.sensors = sensors
        self.next_imu_trail = 0.0
        # one row per EKF update: what went in and the state that came out (analyse with ekf_log_check.py)
        self.log = None
        if log_path:
            log_dir = os.path.dirname(log_path)
            if log_dir:
                os.makedirs(log_dir, exist_ok=True)
            self.log = open(log_path, "w", buffering=1)
            self.log.write("source,t,imu_ax,imu_ay,imu_gz,gps_x,gps_y,ekf_x,ekf_y,ekf_heading,ekf_speed,ekf_gyro_bias\n")

    def run(self):
        with self.lock:
            if not self.gps_trails:
                self._start_ekf(self.init_pos if self.init_pos is not None else (0.0, 0.0), START_HEADING)
        while not self.stop_event.is_set():
            with self.lock:
                for sensor in self.sensors:
                    for measurement in sensor.poll():
                        self._apply(sensor, measurement)
            self.stop_event.wait(POLL_INTERVAL_S)
        if self.log:
            self.log.close()

    def _log_row(self, source, t, imu=(None, None, None), gps=(None, None)):
        if self.log is None or self.ekf is None:
            return
        x = self.ekf.x
        fmt = lambda v: "" if v is None else f"{v:.6g}"
        self.log.write(",".join([source, f"{t:.6f}", *map(fmt, imu), *map(fmt, gps),
                                 f"{x[0]:.4f}", f"{x[1]:.4f}", f"{x[2]:.5f}", f"{x[3]:.5f}", f"{x[4]:.6g}"]) + "\n")

    def _apply(self, sensor, measurement):
        if isinstance(measurement, GpsFix):
            self._on_fix(sensor.name, measurement)
        elif isinstance(measurement, ImuSample):
            self._on_imu(measurement)
        else:
            raise TypeError(f"{sensor.name} returned a {type(measurement).__name__}")

    def _on_fix(self, name, fix):
        self._record_fix(name, fix.xy)

        # only RTK FIXED fixes reach the filter; float/single are metres off
        if not fix.is_rtk_fixed:
            return
        # create the ekf on the first RTK FIXED fix, starting where that fix puts the kart
        if self.ekf is None:
            # the state tracks the kart centre, not the antenna
            kart_xy = np.array(fix.xy) - rotate_2d_vector(np.array(GEM_GPS_OFFSET_M), START_HEADING)
            self._start_ekf(kart_xy, START_HEADING)

        self._feed_fix(gem_xy=fix.xy)
        self._log_row(name, time.monotonic(), gps=fix.xy)

    def _on_imu(self, sample):
        if self.ekf is None:
            return
        self.ekf.update(sample.accel, sample.gyro, None, None, None, cur_time=sample.t)
        ax, ay = sample.accel if sample.accel is not None else (None, None)
        self._log_row("imu", sample.t, imu=(ax, ay, sample.gyro))
        now = time.monotonic()
        if now >= self.next_imu_trail:
            self.ekf_trail.append(tuple(self.ekf.get_position()))
            self.next_imu_trail = now + IMU_TRAIL_INTERVAL_S

    def status_lines(self):
        return [line for sensor in self.sensors for line in sensor.status_lines()]

    def is_stale(self):
        return any(sensor.is_stale() for sensor in self.sensors)
