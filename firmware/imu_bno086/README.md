# BNO086 IMU firmware (Waveshare RP2350-Plus)

`imu_bno086.ino` runs on the RP2350-Plus that the SparkFun Qwiic BNO086 is wired to, and prints one
`IMU1,key=value,...` line per gyro sample over USB serial, in the format `bno086.py` reads.

It replaces an earlier firmware whose source was lost (`backup_original.uf2` is a dump of that
binary, see "Going back"). Differences from it:

- The gyro is the **uncalibrated** SH-2 report (0x07) instead of the calibrated one (0x02). The hub's
  zero-rate-offset correction is not applied, so `gx/gy/gz` is the raw sensor rate with its real bias,
  and the hub's own bias estimate is printed separately as `gbx_dps/gby_dps/gbz_dps`. The old firmware
  printed exactly `0.000` for the gyro whenever the IMU was still, which made the bias random walk
  unmeasurable; see `docs/imu_noise_tests.md`.
- Lines come out at a steady 100 Hz (old: an irregular ~11 Hz), with the rotation vector at 50 Hz and
  linear accel at 100 Hz all fresh in every line.
- Every other field keeps its old name and units, so `bno086.py`, `AMP_ASS_v8/parts/bno086.py` and the
  Gazebo node need no change. The three `gb*` fields are appended and ignored by readers that don't
  know them.

## What changed from the original firmware

The original firmware's source was lost (it was never in this repo). The "old" column comes from its
serial output as dumped before reflashing, and from the fields the original `bno086.py` parsed.

### Rate and timing

| | Old firmware | This firmware |
| --- | --- | --- |
| Output rate | about 11 Hz, irregular | 100 Hz, mean step 9.99 ms, max 25 ms |
| Rotation vector | at most once per line, often stale | 50 Hz, never more than 22 ms old |
| Linear accel | whenever the library noticed it | 100 Hz |
| Gyro | whenever the library noticed it | 100 Hz, one output line per gyro report |
| Trigger for a line | polling loop | INT pin from the BNO086, line printed on each gyro report |
| I2C | unknown clock, 32-byte transfers | 100 kHz, 128-byte transfers |
| Serial baud | 115200 | 460800 |

The old rate was low for two reasons: the SparkFun library keeps only the last report per SHTP packet,
so most sensor events were dropped, and the 32-byte I2C chunk meant the bus could not keep up. This
sketch registers its own `sh2_setSensorCallback` so every report is seen, and raises the chunk size.

### What is sent

The key=value line format is kept so the laptop parser still works. Fields that already existed:
`seq, t_ms, qi qj qk qr, accuracy_deg, lin_ax/ay/az_mps2, gx/gy/gz_dps`.

- **Gyro report type.** Old: Gyroscope Calibrated (0x02). On a still table the hub's zero-rate-offset
  correction forced gz to read exactly 0.000, so the bias was invisible and its random walk could not be
  measured. New: Gyroscope Uncalibrated (0x07), raw rate plus the hub's own bias estimate as separate
  numbers. gz now shows real noise (about 0.08 deg/s stdev at rest), and the EKF estimates the bias
  itself using the two-GPS heading.
- **New fields.** `gbx/gby/gbz_dps` (hub bias estimate), `gx/gy/gz_radps`, `rv_ok/lin_ok/gyro_ok`,
  `rv_age_ms/lin_age_ms/gyro_age_ms` (how stale each report is), `yaw_mag_deg` and `yaw_true_deg`
  (declination applied), `quat_acc/lin_acc/gyro_acc` (hub accuracy 0 to 3), compass direction label.
- **Startup and diagnostics.** `#` comment lines for the I2C scan, bus recovery, found / not found, and
  report re-enable after a hub reset. The old firmware printed nothing diagnostic.
- **Robustness.** 100 ms hard reset with a 300 ms settle in a retry loop, so a chip hung by a
  mid-transaction reboot recovers without unplugging. The old firmware had no recovery.

### Unchanged for the EKF side

Heading is still computed on the laptop from the quaternion, linear acceleration is still
gravity-compensated by the hub, and `bno086.py` writes the same CSV as before plus three bias columns,
so old logs still load.

## Wiring (confirmed 2026-12-12)

| BNO086 pin | RP2350-Plus pin | Note |
| --- | --- | --- |
| GND | GND | |
| 3V3 | 3V3 | |
| SDA | GP0 | I2C0 |
| SCL | GP1 | I2C0 |
| INT | GP2 | |
| RST | GP3 | lets the firmware revive a hung chip |

The Pico column that starts at the pin marked "1" on the front runs GP0, GP1, GND, GP2, GP3, GP4
from the top. The pin labels are printed on the back, mirror-imaged relative to the front.

The I2C address is 0x4B (SparkFun default); 0x4A (Adafruit) is tried as a fallback. The bus runs at
**100 kHz**: at 400 kHz the chip stops answering over these jumper wires.

## Things that bit during bring-up (so nobody repeats them)

- **The SparkFun library drops reports.** It services one I2C packet per `getSensorEvent()` and keeps
  only the last report in it, and the hub packs several reports per packet, so the rotation vector
  arrived about once a second. The sketch registers its own `sh2_setSensorCallback` and sees every report.
- **The library reads in 32-byte chunks**, each with its own 4-byte header transaction, which saturated
  the 100 kHz bus. The sketch raises its `_maxBufferSize` global to 128.
- **Polling without INT floods the bus.** With INT on GP2 the library only reads when data is ready.
- **The chip hangs** if the Pico reboots mid-transaction (every upload does this) or after 400 kHz
  attempts. It then ACKs nothing on I2C. The library's own 10 ms reset pulse does not always revive it;
  the sketch's startup loop holds RST low for 100 ms and waits 300 ms, which does. Without a working
  RST wire the only cure is pulling the USB cable.
- The hub's per-report timestamp is unusable through this library (runs backwards near the 32-bit
  wrap), so `t_ms` is Pico `millis()` at print time. The hub delivers reports in bursts, so steps
  alternate around 6 and 14 ms even though the sensor samples on a strict 10 ms grid; the mean step is
  10.0 ms and `imu_allan.py` uses the mean, so this is harmless.

## Tools (installed on this laptop)

- `arduino-cli` 1.6.0 at `C:\Program Files\Arduino CLI\arduino-cli.exe`
- board package `rp2040:rp2040` 6.5.0 (Earle Philhower's Arduino-Pico), which includes `picotool`
- library "SparkFun BNO08x Cortex Based IMU" 1.0.6

On another machine:

```
arduino-cli config add board_manager.additional_urls https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
arduino-cli core update-index
arduino-cli core install rp2040:rp2040
arduino-cli lib install "SparkFun BNO08x Cortex Based IMU"
```

## Build and flash

From the repo root, in PowerShell, with the board plugged in and nothing else using its COM port:

```
& "C:\Program Files\Arduino CLI\arduino-cli.exe" compile --fqbn rp2040:rp2040:waveshare_rp2350_plus --output-dir firmware\imu_bno086\build firmware\imu_bno086
```

```
& "C:\Program Files\Arduino CLI\arduino-cli.exe" upload --fqbn rp2040:rp2040:waveshare_rp2350_plus -p COM6 firmware\imu_bno086
```

The upload reboots the board into its bootloader by itself; no BOOT button needed. If the IMU is hung
afterwards the firmware resets it via GP3 on startup. If that ever fails, unplug and replug the USB cable.

Manual alternative: hold BOOT while plugging in, then copy `firmware\imu_bno086\build\imu_bno086.ino.uf2`
onto the `RP2350` drive that appears.

## Check it works

Lines starting with `#` are status messages; expect `# BNO08x found` and
`# reports rv=1 lin=1 gyro_uncal=1`, then `IMU1,...` lines at 100 Hz. With the IMU still:

- `gz_dps` is a small noisy number around a constant offset (e.g. `0.000`, `0.112`, `-0.112`
  alternating), not a flat `0.000`. The report's resolution is 0.112 deg/s per step, about the size of
  the sensor noise.
- rotating the IMU by hand swings `gz_dps` to tens of deg/s.
- `bash scripts/log_imu.sh COM6 logs/test.csv` for a minute, then `bash scripts/check_log.sh logs/test.csv`
  shows about 100 Hz and no dropped `seq`.

## Going back

`backup_original.uf2.gz` is the full flash of the board as it was before this firmware (picotool
`save --all`, 32 MB, gzip-compressed to 0.5 MB so it fits in git). To restore the original IMU
firmware, first unpack it (this writes `backup_original.uf2` next to it, which is git-ignored):

```
gzip -d -k firmware/imu_bno086/backup_original.uf2.gz
```

(Git Bash has `gzip`; 7-Zip or WinRAR also open .gz files.) Then hold BOOT while plugging the board in,
and either copy `backup_original.uf2` onto the `RP2350` drive or run

```
& "$env:LOCALAPPDATA\Arduino15\packages\rp2040\tools\pqt-picotool\5.0.0-9576866\picotool.exe" load firmware\imu_bno086\backup_original.uf2
```
