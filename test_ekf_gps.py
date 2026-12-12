#!/usr/bin/env python3
"""Run EKF_Localizer live on any mix of the GEM1305 GPS and the BNO086 IMU, and plot the result.

    python3 test_ekf_gps.py                       # GPS only: /dev/ttyACM0, with RTK corrections
    python3 test_ekf_gps.py -p COM5 --no-ntrip
    python3 test_ekf_gps.py --approx 40.4237,-86.9212
    python3 test_ekf_gps.py --init-pos 10 0       # start the EKF wrong and watch it recover
    python3 test_ekf_gps.py --sensors imu --imu-port COM6 --log logs/imu_only.csv
    python3 test_ekf_gps.py --sensors gps,imu -p COM5 --imu-port COM6

GPS: positions are converted to a local east/north frame (meters) centred on the
first fix. Every fix is plotted as a raw GPS point, but only RTK FIXED fixes go
into the filter: it starts on the first one, and float/single fixes are never fed in.

IMU: the samples drive the predict step. Without --sensors imu the predict step
is fed fake readings instead: zero accel and gyro (the kart is assumed stationary)
plus Gaussian noise at the datasheet ACCEL_STDEV / GYRO_STDEV, which lets the
covariance grow between fixes. With no GPS nothing corrects the estimate, so
expect it to drift, and the EKF starts at --init-pos or (0, 0).

No drive encoder.
"""
import argparse

from ekf_gps_viewer import show_window
from gps_sensor import GpsSensor
from imu_sensor import Bno086Sensor, FakeImu
from read_gps import NTRIP_PASSWORD, NTRIP_URL, NTRIP_USER
from sensor_runner import SensorEkfRunner

SENSOR_CHOICES = {"gps", "imu"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sensors", default="gps", help="comma-separated: gps, imu, or gps,imu")
    ap.add_argument("-p", "--port", default="/dev/ttyACM0", help="GPS serial port")
    ap.add_argument("-b", "--baud", type=int, default=460800, help="PC-side baud (PC_BAUD in firmware)")
    ap.add_argument("--gps-baud", type=int, default=230400, help="receiver baud (GPS_BAUD in firmware)")
    ap.add_argument("--no-ntrip", action="store_true", help="don't fetch RTK corrections")
    ap.add_argument("--ntrip-url", default=NTRIP_URL, help="host:port/mountpoint")
    ap.add_argument("--ntrip-user", default=NTRIP_USER)
    ap.add_argument("--ntrip-password", default=NTRIP_PASSWORD)
    ap.add_argument("--approx", metavar="LAT,LON[,ALT]",
                    help="position to send the caster until the receiver has its own fix")
    ap.add_argument("--imu-port", help="BNO086 serial port, required with --sensors imu")
    ap.add_argument("--imu-baud", type=int, default=460800)
    ap.add_argument("--min-span", type=float, default=1.0, help="smallest plot width in meters")
    ap.add_argument("--log", metavar="CSV", help="write every IMU sample / GPS fix and the EKF state after it to this CSV")
    ap.add_argument("--init-pos", type=float, nargs=2, metavar=("X", "Y"),
                    help="start the EKF here (east, north meters; the first fix is 0, 0) instead of on the first RTK FIXED fix")
    args = ap.parse_args()
    approx = tuple(float(x) for x in args.approx.split(",")) if args.approx else None

    chosen = {name.strip() for name in args.sensors.split(",")}
    if not chosen or chosen - SENSOR_CHOICES:
        ap.error(f"--sensors must be gps, imu, or gps,imu, not {args.sensors!r}")
    if "imu" in chosen and not args.imu_port:
        ap.error("--sensors imu needs --imu-port")

    sensors = []
    if "gps" in chosen:
        sensors.append(GpsSensor(args.port, args.baud, args.gps_baud, use_ntrip=not args.no_ntrip,
                                 ntrip_url=args.ntrip_url, ntrip_user=args.ntrip_user,
                                 ntrip_password=args.ntrip_password, approx=approx))
    sensors.append(Bno086Sensor(args.imu_port, args.imu_baud) if "imu" in chosen else FakeImu())

    runner = SensorEkfRunner(sensors, args.init_pos, args.log)
    for sensor in sensors:
        sensor.start()
    runner.start()

    try:
        show_window(runner, f"EKF test ({' + '.join(sorted(chosen))})", args.min_span)
    finally:
        runner.stop_event.set()
        runner.join(timeout=1)
        for sensor in sensors:
            sensor.stop()


if __name__ == "__main__":
    main()
