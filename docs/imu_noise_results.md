# IMU noise results

Measured values for the constants at the top of `ekf_localizer_new.py`, newest first. Method and
scripts: `imu_noise_tests.md`. All logs: SparkFun Qwiic BNO086 on the RP2350-Plus running
`firmware/imu_bno086`, IMU stationary on a table indoors, 100 Hz, uncalibrated gyro report.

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
