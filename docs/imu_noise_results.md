# IMU noise results

Measured values for the constants at the top of `ekf_localizer_new.py`, newest first. Method and
scripts: `imu_noise_tests.md`. All logs: SparkFun Qwiic BNO086 on the RP2350-Plus running
`firmware/imu_bno086`, IMU stationary on a table indoors, 100 Hz, uncalibrated gyro report.

## 2026-12-12 overnight bias walk, 7.75 h (`logs/overnight.csv`, not in git)

2793086 samples at 100.12 Hz. Plot: `allan_overnight_2026-12-12.png`. White noise repeats the 14 min
run to within 2 % (ax 1.677e-3, ay 1.523e-3, gz 2.010e-4).

| Axis | Bias instability (Allan floor) | Right-hand end of the curve |
| --- | --- | --- |
| ax | 8.4e-4 m/s^2 at tau=27 s | rises slowly, no peak yet |
| ay | 8.2e-4 m/s^2 at tau=22 s | hump at tau=700 s then ripple: a 20 to 30 min periodic disturbance (room heating cycle, tilt and temperature), not sensor noise |
| gz | 2.4e-5 rad/s at tau=1406 s | flat; one uptick at the last point, too few clusters to trust |

gz bias walk rate: +1/2 fit on the last two points 7.0e-7 rad/s/sqrt(s) (95 % CI 4.5e-7 to 1.1e-6);
floor / sqrt(1400 s) gives 1.0e-6. Both say the bias hardly moves on a table.

Applied to `ekf_localizer_new.py`:

| Constant | Was | Now | Change |
| --- | --- | --- | --- |
| BIAS_WALK_RATE_STDEV | 3.4e-5 (guess) | 2e-6 | measured ~1e-6 with 2x margin for kart vibration and heat |

The accelerometer hump does not matter for the EKF: there is no accelerometer bias state and GPS
corrects velocity every 100 ms.

## 2026-12-12 white noise, 14 min (`logs/white_noise.csv`, not in git)

82433 samples at 99.93 Hz, 0.23 h. Plot: `allan_white_noise_2026-12-12.png`. Clean slope -1/2 from
tau = 0.1 s to about 50 s on all three axes; the flat part below 0.05 s is the hub's internal low-pass.

| Axis | White noise at tau=1 | 95 % CI | Bias instability (Allan floor) |
| --- | --- | --- | --- |
| ax | 1.668e-3 m/s^2/sqrt(Hz) | 1.638e-3 to 1.699e-3 | 3.37e-4 m/s^2 at tau=92 s |
| ay | 1.490e-3 m/s^2/sqrt(Hz) | 1.466e-3 to 1.514e-3 | 3.17e-4 m/s^2 at tau=62 s |
| gz | 2.000e-4 rad/s/sqrt(Hz) | 1.959e-4 to 2.041e-4 | 3.59e-5 rad/s at tau=92 s |

Applied to `ekf_localizer_new.py`:

| Constant | Was (datasheet typical) | Now (measured) | Change |
| --- | --- | --- | --- |
| ACCEL_STDEV | 1.47e-3 | 1.67e-3 | +14 %, inside Bosch's 150 to 190 ug/sqrt(Hz) band |
| GYRO_STDEV | 2.44e-4 | 2.0e-4 | -18 %, this unit is a little quieter than typical |
| BIAS_WALK_RATE_STDEV | 3.4e-5 (guess) | unchanged | no +1/2 region in 14 min; needs the overnight log |

Consistency: gz per-sample stdev 1.356e-3 rad/s over sqrt(100 Hz) = 1.36e-4, below the Allan value of
2.0e-4 because the hub's filter correlates neighbouring samples (the flat top of the curve), so the
per-sample stdev understates the density. The Allan value is the one to use.
