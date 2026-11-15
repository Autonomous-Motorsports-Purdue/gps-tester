#!/usr/bin/env python3
"""Shared by the EKF test scripts: runs EKF_Localizer on fake IMU readings and shows the live window.

Each script subclasses EkfRunner to supply the GPS fixes (see test_ekf_gps.py for
a real receiver, gps_line_test.py for simulated ones) and calls show_window().
"""
import math
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation

from ekf_localizer_new import ACCEL_STDEV, DEFAULT_HZ, GEM_GPS_OFFSET_M, GYRO_STDEV, ZED_GPS_OFFSET_M, EKF_Localizer

DIST_BETWEEN_GPS_M = 0.5
TRAIL_LEN = 2000
IMU_HZ = DEFAULT_HZ  # rate of the fake IMU readings that drive the predict step
RECOVERY_RADIUS_M = 2.0  # --init-pos counts as recovered once the EKF agrees with the fix this closely
# (trail, latest fix) colours of each GPS in the window
GPS_COLOURS = (("tab:gray", "tab:orange"), ("tab:olive", "tab:green"))


class EkfRunner(threading.Thread):
    """Owns the EKF and everything the window draws. Subclasses implement run() and call the _methods under lock."""

    ekf_waiting_text = "waiting for the first fix"

    def __init__(self, gps_names, init_pos=None):
        super().__init__(daemon=True)
        self.init_pos = init_pos  # (x, y) to start the EKF at; None starts it where the first fix puts the kart
        self.init_error = None  # meters between init_pos and where the first fix puts the kart
        self.fix_error = None  # meters between the EKF's predicted antenna position and the latest fix (worst GPS)
        self.num_fixes = 0  # fixes fed to the EKF
        self.recovered_after = None  # how many of those it took to get within RECOVERY_RADIUS_M
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.ekf = None
        self.ekf_trail = deque(maxlen=TRAIL_LEN)
        self.gps_trails = {name: deque(maxlen=TRAIL_LEN) for name in gps_names}
        self.last_fixes = {name: None for name in gps_names}
        self.rng = np.random.default_rng()
        self.next_imu = None  # monotonic time of the next fake IMU reading

    def status_lines(self):
        """Lines above the EKF state in the status text. Called under lock."""
        return []

    def is_stale(self) -> bool:
        """True turns the status text red. Called under lock."""
        return False

    def fake_accel_fwd(self, t):
        """Forward acceleration the fake IMU reports at time t, before noise: a stationary kart by default."""
        return 0.0

    def _record_fix(self, name, xy):
        self.last_fixes[name] = xy
        self.gps_trails[name].append(xy)

    def _start_ekf(self, kart_xy, heading):
        start_x, start_y = self.init_pos if self.init_pos is not None else kart_xy
        self.init_error = math.hypot(start_x - kart_xy[0], start_y - kart_xy[1])
        self.ekf = EKF_Localizer(start_x, start_y, heading, DIST_BETWEEN_GPS_M)
        self.next_imu = time.monotonic()
        # the first update moves the state straight away, so record where it started
        self.ekf_trail.append((start_x, start_y))

    def _feed_fix(self, zed_xy=None, gem_xy=None):
        # feed gps measurements into ekf (no IMU here, so this is a pure measurement update)
        self.ekf.update(None, None, zed_xy, gem_xy, None)
        self.ekf_trail.append(tuple(self.ekf.get_position()))

        self.num_fixes += 1
        self.fix_error = max(float(np.linalg.norm(np.array(xy) - self.ekf.make_h_and_H_gps(offset)[0]))
                             for xy, offset in ((zed_xy, ZED_GPS_OFFSET_M), (gem_xy, GEM_GPS_OFFSET_M))
                             if xy is not None)
        if self.recovered_after is None and self.fix_error <= RECOVERY_RADIUS_M:
            self.recovered_after = self.num_fixes

    def _step_imu(self, now):
        """Run the predict step at IMU_HZ up to now, with fake readings: fake_accel_fwd and zero gyro, plus noise."""
        if self.ekf is None:
            return
        while self.next_imu <= now:
            accel = self.rng.normal(0, ACCEL_STDEV, 2)
            accel[0] += self.fake_accel_fwd(self.next_imu)
            gyro = self.rng.normal(0, GYRO_STDEV)
            self.ekf.update(accel, gyro, None, None, None, cur_time=self.next_imu)
            self.next_imu += 1 / IMU_HZ


def view_limits(pts, min_span, box_aspect):
    """Equal-aspect x/y limits containing every point, shaped to an axes box of height/width box_aspect."""
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    centre = (lo + hi) / 2
    # 20% padding so markers on the extremes aren't clipped
    half_w, half_h = np.maximum((hi - lo) * 1.2, min_span) / 2
    # grow the shorter side to fill the box; never shrink, so nothing falls outside
    if half_h / half_w > box_aspect:
        half_w = half_h / box_aspect
    else:
        half_h = half_w * box_aspect
    return (centre[0] - half_w, centre[0] + half_w), (centre[1] - half_h, centre[1] + half_h)


def show_window(runner, title, min_span):
    """Open the live plot of runner and block until it is closed."""
    fig, ax = plt.subplots(figsize=(9, 8))
    fig.canvas.manager.set_window_title(title)
    fig.subplots_adjust(top=0.74)  # room for the status text, including the EKF state lines
    ax.set_xlabel("east (m)")
    ax.set_ylabel("north (m)")
    # limits come from view_limits() already matching the box shape, so "box" never crops them
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    gps_trail_lines, gps_dots = {}, {}
    for name, (trail_colour, _) in zip(runner.gps_trails, GPS_COLOURS):
        gps_trail_lines[name], = ax.plot([], [], ".", color=trail_colour, ms=2, alpha=0.5, label=f"raw {name} fixes")
    ekf_trail_line, = ax.plot([], [], "-", color="tab:blue", lw=1, alpha=0.6, label="EKF trail")
    for name, (_, dot_colour) in zip(runner.gps_trails, GPS_COLOURS):
        gps_dots[name], = ax.plot([], [], "o", color=dot_colour, ms=8, label=f"raw {name} (latest)")
    ekf_dot, = ax.plot([], [], "o", color="tab:blue", ms=12, label="EKF position")
    if runner.init_pos:
        ax.plot(*runner.init_pos, "x", color="tab:red", ms=10, mew=2, label="EKF start (--init-pos)")
    # fixed 0.6 in on screen whatever the zoom; hidden until the ekf exists. Screen angles ("uv") match
    # east/north because the aspect is equal; "xy" would need ax.dataLim, which set_data never updates
    heading_arrow = ax.quiver([0], [0], [1], [0], angles="uv", scale_units="inches", scale=1 / 0.6,
                              color="navy", width=0.006, zorder=3)
    heading_arrow.set_visible(False)
    ax.legend(loc="lower right", fontsize=8)
    info = fig.text(0.02, 0.98, "", va="top", ha="left", family="monospace", fontsize=10)

    def draw(_):
        with runner.lock:
            lines = runner.status_lines()
            stale = runner.is_stale()
            ekf_state = runner.ekf.x.copy() if runner.ekf else None
            ekf_stdev = np.sqrt(np.diag(runner.ekf.est_error_cov)) if runner.ekf else None
            ekf_compass = runner.ekf.get_compass_heading_deg() if runner.ekf else None
            ekf_xy = ekf_state[:2] if ekf_state is not None else None
            last_fixes = dict(runner.last_fixes)
            ekf_trail = np.array(runner.ekf_trail) if runner.ekf_trail else np.empty((0, 2))
            gps_trails = {name: np.array(trail) if trail else np.empty((0, 2))
                          for name, trail in runner.gps_trails.items()}
            init_error, fix_error, recovered_after = runner.init_error, runner.fix_error, runner.recovered_after

        if ekf_state is not None:
            # every state with its 1-sigma from the covariance diagonal
            x, y, heading, fwd_vel, gyro_bias = ekf_state
            sx, sy, s_heading, s_vel, s_bias = ekf_stdev
            lines += [
                f"EKF x, y    {x:+.3f} ± {sx:.3f}, {y:+.3f} ± {sy:.3f} m",
                f"EKF heading {math.degrees(heading):+.1f} ± {math.degrees(s_heading):.1f} deg"
                f"   (compass {ekf_compass:.1f} deg)",
                f"EKF fwd vel {fwd_vel:+.3f} ± {s_vel:.3f} m/s",
                f"EKF bias    {math.degrees(gyro_bias):+.3f} ± {math.degrees(s_bias):.3f} deg/s (gyro)",
            ]
            if runner.init_pos and fix_error is not None:
                recovery = (f"within {RECOVERY_RADIUS_M:g} m after {recovered_after} fix(es)" if recovered_after
                            else f"not within {RECOVERY_RADIUS_M:g} m yet")
                lines.append(f"Recovery    started {init_error:.2f} m off, {recovery}, now {fix_error:.3f} m from fix")
        else:
            lines.append(f"EKF         {runner.ekf_waiting_text}")
        info.set_text("\n".join(lines))
        info.set_color("tab:red" if stale else "black")

        for name, trail in gps_trails.items():
            gps_trail_lines[name].set_data(trail[:, 0], trail[:, 1])
            if last_fixes[name] is not None:
                gps_dots[name].set_data([last_fixes[name][0]], [last_fixes[name][1]])
        ekf_trail_line.set_data(ekf_trail[:, 0], ekf_trail[:, 1])
        if ekf_xy is not None:
            ekf_dot.set_data([ekf_xy[0]], [ekf_xy[1]])
            heading_arrow.set_offsets([ekf_xy])
            heading_arrow.set_UVC(math.cos(ekf_state[2]), math.sin(ekf_state[2]))
            heading_arrow.set_visible(True)

        latest = np.array([p for p in (*last_fixes.values(), ekf_xy) if p is not None], dtype=float).reshape(-1, 2)
        pts = np.vstack([*gps_trails.values(), ekf_trail, latest])
        if len(pts):
            pos = ax.get_position(original=True)
            fig_w, fig_h = fig.get_size_inches()
            xlim, ylim = view_limits(pts, min_span, (pos.height * fig_h) / (pos.width * fig_w))
            ax.set_xlim(*xlim)
            ax.set_ylim(*ylim)
        return (*gps_trail_lines.values(), ekf_trail_line, *gps_dots.values(), ekf_dot, heading_arrow, info)

    anim = FuncAnimation(fig, draw, interval=100, cache_frame_data=False)  # noqa: F841 (keep a reference)
    plt.show()
