#!/usr/bin/env python3
"""Feed simulated ZED and GEM fixes into EKF_Localizer and plot the result; no hardware needed.

Both GPSs start at ZED_START / GEM_START, move LINE_LEN_M east, then back west,
with Gaussian noise at ZED_GPS_STDEV / GEM_GPS_STDEV on each axis of each fix. The
fixes keep coming once they are back, so close the window to finish. The kart
should follow the same line with little change in heading.

    python3 gps_line_test.py
    python3 gps_line_test.py --speed 1
    python3 gps_line_test.py --imu-matches-motion

The kart's start heading comes from the start positions: it is the one heading that
puts both GPSs where ZED_GPS_OFFSET_M and GEM_GPS_OFFSET_M say they are. Any other
heading contradicts the fixes, and the filter spends the test turning to fix it.

As in test_ekf_gps.py, the fake IMU reports a stationary kart by default, even while
the fixes move. The filter has to learn the velocity from GPS alone, so it lags and
then overshoots at each change of direction. --imu-matches-motion makes the fake
IMU report the true acceleration too.
"""
import argparse
import math
import time

import numpy as np

from ekf_gps_viewer import IMU_HZ, EkfRunner, show_window
from ekf_localizer_new import GEM_GPS_OFFSET_M, GEM_GPS_STDEV, ZED_GPS_OFFSET_M, ZED_GPS_STDEV, rotate_2d_vector, wrap

ZED_START = np.array([0.0, 0.0])
GEM_START = np.array([0.0, 0.5])
LINE_LEN_M = 1.0
GPS_HZ = 10
SETTLE_S = 3.0  # time at the start before moving, so the window is open for the whole line
HOLD_S = 2.0  # time at the far end


def heading_from_layout():
    """Heading that rotates the body-frame ZED -> GEM vector onto the world-frame one."""
    body = np.array(GEM_GPS_OFFSET_M) - np.array(ZED_GPS_OFFSET_M)
    world = GEM_START - ZED_START
    return wrap(math.atan2(world[1], world[0]) - math.atan2(body[1], body[0]))


def line_profile(t, speed):
    """Phase name, east offset (m) and east velocity (m/s) of both GPSs, t seconds into the test."""
    travel_s = LINE_LEN_M / speed
    if t < SETTLE_S:
        return "holding at start", 0.0, 0.0
    t -= SETTLE_S
    if t < travel_s:
        return "moving east", speed * t, speed
    t -= travel_s
    if t < HOLD_S:
        return "holding at far end", LINE_LEN_M, 0.0
    t -= HOLD_S
    if t < travel_s:
        return "moving west", LINE_LEN_M - speed * t, -speed
    return "back at start", 0.0, 0.0


class LineRunner(EkfRunner):
    """Generates the fixes in real time and runs one EKF update per fix pair."""

    def __init__(self, speed, imu_matches_motion):
        super().__init__(["ZED", "GEM"])
        self.speed = speed
        self.imu_matches_motion = imu_matches_motion
        self.start_heading = heading_from_layout()
        self.true_start_xy = ZED_START - rotate_2d_vector(np.array(ZED_GPS_OFFSET_M), self.start_heading)
        self.t0 = None
        self.phase = "starting"
        self.true_offset = 0.0
        self.position_error = self.heading_change = 0.0  # latest
        self.max_position_error = self.max_heading_change = 0.0

    def run(self):
        self.t0 = next_fix = time.monotonic()
        while not self.stop_event.is_set():
            now = time.monotonic()
            with self.lock:
                while next_fix <= now:
                    self._step_imu(next_fix)  # keeps predicts and fixes in time order if this thread stalls
                    self._on_fix(next_fix)
                    next_fix += 1 / GPS_HZ
                self._step_imu(now)
            self.stop_event.wait(1 / IMU_HZ)

    def _on_fix(self, now):
        self.phase, self.true_offset, _ = line_profile(now - self.t0, self.speed)
        east = np.array([self.true_offset, 0.0])
        zed_xy = tuple(ZED_START + east + self.rng.normal(0, ZED_GPS_STDEV, 2))
        gem_xy = tuple(GEM_START + east + self.rng.normal(0, GEM_GPS_STDEV, 2))
        self._record_fix("ZED", zed_xy)
        self._record_fix("GEM", gem_xy)

        if self.ekf is None:
            # the state tracks the kart centre, not the antenna
            self._start_ekf(np.array(zed_xy) - rotate_2d_vector(np.array(ZED_GPS_OFFSET_M), self.start_heading),
                            self.start_heading)
        self._feed_fix(zed_xy, gem_xy)

        true_xy = self.true_start_xy + east
        self.position_error = float(np.linalg.norm(self.ekf.x[:2] - true_xy))
        self.heading_change = wrap(self.ekf.get_heading_rad() - self.start_heading)
        self.max_position_error = max(self.max_position_error, self.position_error)
        self.max_heading_change = max(self.max_heading_change, abs(self.heading_change))

    def fake_accel_fwd(self, t):
        if not self.imu_matches_motion:
            return 0.0
        # the velocity change over this IMU step, along the kart's forward axis
        _, _, vel = line_profile(t - self.t0, self.speed)
        _, _, next_vel = line_profile(t + 1 / IMU_HZ - self.t0, self.speed)
        return (next_vel - vel) * IMU_HZ * math.cos(self.start_heading)

    def status_lines(self):
        imu = "matches motion" if self.imu_matches_motion else "stationary"
        lines = [
            f"Mode        FAKE GPS   (ZED + GEM at {GPS_HZ} Hz, noise {ZED_GPS_STDEV} / {GEM_GPS_STDEV} m, IMU {imu})",
            f"Phase       {self.phase}   (GPSs {self.true_offset:+.3f} m east of start)",
        ]
        if self.ekf:
            lines += [
                f"EKF moved   {self.ekf.x[0] - self.true_start_xy[0]:+.3f} m east, "
                f"{self.ekf.x[1] - self.true_start_xy[1]:+.3f} m north of the true start",
                f"Pos error   {self.position_error:.3f} m   (max {self.max_position_error:.3f} m)",
                f"Heading chg {math.degrees(self.heading_change):+.2f} deg   "
                f"(max {math.degrees(self.max_heading_change):.2f} deg)",
            ]
        return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", type=float, default=0.25, help="how fast the GPSs move along the line, m/s")
    ap.add_argument("--imu-matches-motion", action="store_true",
                    help="fake IMU reports the true acceleration instead of a stationary kart")
    ap.add_argument("--min-span", type=float, default=1.0, help="smallest plot width in meters")
    args = ap.parse_args()
    if args.speed <= 0:
        ap.error("--speed must be positive")

    runner = LineRunner(args.speed, args.imu_matches_motion)
    runner.start()
    try:
        show_window(runner, "EKF GPS line test", args.min_span)
    finally:
        runner.stop_event.set()
        runner.join(timeout=1)
    print(f"max position error {runner.max_position_error:.3f} m, "
          f"max heading change {math.degrees(runner.max_heading_change):.2f} deg")


if __name__ == "__main__":
    main()
