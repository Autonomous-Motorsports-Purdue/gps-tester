# IMU noise tests

These scripts find the three IMU noise constants in `ekf_localizer_new.py`:
`ACCEL_STDEV`, `GYRO_STDEV` and `BIAS_WALK_RATE_STDEV`.

The method is to log the IMU while it sits completely still, then run an Allan deviation
analysis on the log.

Run every script from Git Bash, from anywhere in the repo:

```
bash scripts/<name>.sh
```

Wherever a script takes a `CSV` argument it is optional and defaults to `logs/imu_static.csv`.

## The order to run them in

1. `find_imu_port.sh` to get the port.
2. `log_imu.sh COM6` in one terminal. Leave it running.
3. In a second terminal, any time during the log: `watch_log.sh`, `check_log.sh` or `noise_values.sh`.
4. Ctrl+C the logger when the confidence intervals from `noise_values.sh` are tight enough.
5. `noise_values.sh` one last time, and copy the three lines into `ekf_localizer_new.py`.

How long to log:

| Value | Log length |
| --- | --- |
| `ACCEL_STDEV`, `GYRO_STDEV` | 30 to 60 minutes |
| `BIAS_WALK_RATE_STDEV` | several hours (6 or more) |

Turn off sleep on the laptop before a long log.

## The scripts

### `find_imu_port.sh`

Lists every serial port with its description. If it isn't obvious which one is the IMU, run it
with the IMU unplugged and again with it plugged in; the port that appears is the IMU.

### `log_imu.sh PORT [CSV]`

Writes every raw IMU sample to the CSV until you press Ctrl+C. Runs `bno086.py --raw-log`.

- While it runs it prints one updating line with heading, accuracy, roll and pitch. It does not
  print the accel or gyro values; use `watch_log.sh` for those.
- It refuses to start if the CSV already exists, because the logger would overwrite it.
- CSV columns: `rx_monotonic_ns, seq, t_ms, heading, ax, ay, az, gx, gy, gz, gbx, gby, gbz`.
  Accel is in m/s^2 with gravity removed, gyro is in deg/s. `gx..gz` is the uncalibrated gyro
  (raw rate, bias included); `gbx..gbz` is the IMU hub's own estimate of that bias, also in deg/s,
  for reference only. Logs from before `firmware/imu_bno086` lack the `gb` columns; the scripts
  accept both.

### `watch_log.sh [CSV]`

Live preview. Prints the header and then each row as it is written. Ctrl+C stops the preview
only, not the logger. `seq` should go up by 1 each row.

### `check_log.sh [CSV]`

Reports the sample count, duration, sample rate, the spacing between samples, how many samples
were dropped, and how many readings were invalid. Runs `imu_log_check.py`.

Run it a few minutes into a long log. The Allan analysis needs evenly spaced samples, so if this
shows many dropped samples or a wide spread of step sizes, fix that before logging overnight.

### `noise_values.sh [CSV]`

Prints the current value of each constant with its 95 % confidence interval, and saves the Allan
plot next to the log as `<log name>_allan.png`. Runs `imu_allan.py`.

It works on a log that is still being written, so run it now and then to watch the intervals
narrow. The last lines of the output are ready to paste into `ekf_localizer_new.py`:

```
for ekf_localizer_new.py:
  ACCEL_STDEV = 1.473e-03   # the larger of ax and ay, 95% CI 1.460e-03 to 1.487e-03
  GYRO_STDEV = 2.431e-04   # 95% CI 2.409e-04 to 2.452e-04
  BIAS_WALK_RATE_STDEV = 3.525e-05   # 95% CI 2.474e-05 to 5.025e-05
```

How to read it:

- **White noise** (`ACCEL_STDEV`, `GYRO_STDEV`) is read from the part of the Allan curve with
  slope -1/2, at tau = 1 s.
- **Bias walk rate** is read from the part with slope +1/2, at tau = 3 s. That part only appears
  at long tau. Until the log is long enough the script prints "log for longer" instead of a value.
- **The confidence intervals are approximate.** They come from the standard Allan deviation error
  formula and assume the fitted part of the curve really is that kind of noise. Open the plot
  and check the dashed fit lines sit on the curve before trusting a value.
- **These are bench values.** On the kart, vibration will make the real noise larger.

A multi-hour log needs a few hundred MB of free memory to analyse. If the script stops with a
`MemoryError`, close some programs and run it again.
