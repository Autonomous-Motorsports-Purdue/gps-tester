#!/usr/bin/env python3
"""Allan deviation of a stationary raw IMU log, giving the noise constants for ekf_localizer_new.py.

    python bno086.py --port COM6 --raw-log logs/imu_static.csv     # IMU sitting still, Ctrl+C to stop
    python imu_log_check.py logs/imu_static.csv                    # check for gaps first
    python imu_allan.py logs/imu_static.csv

Prints ACCEL_STDEV, GYRO_STDEV and BIAS_WALK_RATE_STDEV, each with a 95 % confidence interval, and
saves the Allan plot next to the log. It can be run while the log is still being written, to see how
the values and their intervals are coming along.

The white noise values come from the part of the curve with slope -1/2, read at tau = 1 s.
The bias walk rate comes from the part with slope +1/2, read at tau = 3 s (sigma = K * sqrt(tau / 3)).
The +1/2 part only shows up at long tau, so it needs hours of data; without it the script says so.
"""
import argparse
import math
import os

import numpy as np

from imu_log_check import COLUMNS, load

POINTS_PER_DECADE = 12
MIN_WINDOWS = 9  # longest tau is the log length over this; beyond it the curve is too noisy to read
SLOPE_TOLERANCE = 0.15  # a point belongs to the -1/2 or +1/2 region if its slope is this close
BIAS_INSTABILITY_SCALE = 0.664  # the flat bottom of the curve sits at 0.664 * B
Z_95 = 1.96


def allan_deviation(rate, tau0):
    """Overlapping Allan deviation of an evenly spaced series. Returns (taus, sigmas, rel_errs).

    rel_errs is the 1-sigma error of each sigma as a fraction of it: 1 / sqrt(2 * (n / m - 1)), from IEEE 952.
    """
    n = len(rate)
    theta = np.concatenate(([0.0], np.cumsum(rate))) * tau0  # the integrated signal
    max_m = n // MIN_WINDOWS
    count = max(int(POINTS_PER_DECADE * math.log10(max_m)), 2)
    ms = np.unique(np.logspace(0, math.log10(max_m), count).astype(int))
    sigmas = []
    for m in ms:
        second_diff = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        sigmas.append(math.sqrt(np.mean(second_diff ** 2) / (2 * (m * tau0) ** 2)))
    return ms * tau0, np.array(sigmas), 1 / np.sqrt(2 * (n / ms - 1))


def fit_region(taus, sigmas, rel_errs, slope, mask, worst_case_err=False):
    """Fits a line of the given slope through the masked points (in log-log), trusting low-error points more.

    Returns (line as a function of tau, 1-sigma error of the line as a fraction of its value), or
    (None, None) if fewer than two of the masked points have roughly that slope.
    """
    local_slope = np.gradient(np.log(sigmas), np.log(taus))
    use = mask & (np.abs(local_slope - slope) < SLOPE_TOLERANCE)
    if use.sum() < 2:
        return None, None
    weights = 1 / rel_errs[use] ** 2
    intercept = np.average(np.log(sigmas[use]) - slope * np.log(taus[use]), weights=weights)
    # neighbouring taus reuse the same data, so their errors don't average out: treat them as fully correlated
    rel_err = rel_errs[use].max() if worst_case_err else np.average(rel_errs[use], weights=weights)
    return (lambda tau: math.exp(intercept) * tau ** slope), rel_err


def analyse(rate, tau0):
    """Returns the Allan curve of one axis with its white noise and bias walk fits."""
    taus, sigmas, rel_errs = allan_deviation(rate, tau0)
    bottom = int(np.argmin(sigmas))
    index = np.arange(len(taus))
    white, white_err = fit_region(taus, sigmas, rel_errs, -0.5, index <= bottom)
    # the +1/2 points still carry some white noise, which the averaged error doesn't cover, so the walk
    # fit is taken to be only as good as its worst point
    walk, walk_err = fit_region(taus, sigmas, rel_errs, 0.5, index >= bottom, worst_case_err=True)
    return {
        "taus": taus,
        "sigmas": sigmas,
        "white": white,
        "walk": walk,
        "white_noise": white(1.0) if white else None,
        "white_noise_err": white_err,
        "bias_walk": walk(3.0) if walk else None,
        "bias_walk_err": walk_err,
        "bias_instability": sigmas[bottom] / BIAS_INSTABILITY_SCALE,
        "bottom_tau": taus[bottom],
    }


def interval(value, rel_err):
    """The 95 % confidence interval of a value whose 1-sigma error is rel_err of it, as text."""
    spread = math.exp(Z_95 * rel_err)  # the error is in log(sigma), so the interval is a factor each way
    return f"95% CI {value / spread:.3e} to {value * spread:.3e}"


def fmt(value, rel_err):
    return "not found" if value is None else f"{value:.3e}   {interval(value, rel_err)}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    data = load(args.csv)
    col = {name: data[:, i] for i, name in enumerate(COLUMNS)}
    n = len(data)
    if n < 1000:
        raise SystemExit("not enough samples")

    steps = np.diff(col["t_ms"])
    steps = steps[np.isfinite(steps) & (steps >= 0)]
    tau0 = steps.sum() / 1000 / len(steps)
    hours = n * tau0 / 3600
    print(f"{n} samples at {1 / tau0:.2f} Hz, {hours:.2f} h")

    # accel is already in m/s^2; the gyro is logged in deg/s and the EKF works in rad/s
    axes = {
        "ax": (col["ax"], "m/s^2"),
        "ay": (col["ay"], "m/s^2"),
        "gz": (np.radians(col["gz"]), "rad/s"),
    }
    results = {}
    for name, (series, unit) in axes.items():
        bad = ~np.isfinite(series)
        if bad.any():
            # the Allan sums need every sample, so invalid readings are filled from their neighbours
            series = series.copy()
            series[bad] = np.interp(np.flatnonzero(bad), np.flatnonzero(~bad), series[~bad])
            print(f"{name}: filled {int(bad.sum())} invalid readings")
        if np.ptp(series) == 0:
            # e.g. a gyro report that the IMU zeroes while it is still: there is no noise to measure
            print(f"\n{name}   every reading is {series[0]}, so it has no noise to analyse")
            continue
        result = analyse(series, tau0)
        results[name] = (result, unit)
        print(f"\n{name}   mean {np.mean(series):+.3e} {unit}, per-sample stdev {np.std(series):.3e} {unit}")
        print(f"  white noise (slope -1/2 at tau=1)   {fmt(result['white_noise'], result['white_noise_err'])} {unit}/sqrt(Hz)")
        print(f"  bias instability                    {result['bias_instability']:.3e} {unit}"
              f"   (curve bottoms out at tau={result['bottom_tau']:.0f} s)")
        print(f"  bias walk rate (slope +1/2 at tau=3) {fmt(result['bias_walk'], result['bias_walk_err'])} {unit}/sqrt(s)")

    no_fit = {"white_noise": None, "bias_walk": None}
    ax, ay, gz = (results[name][0] if name in results else no_fit for name in ("ax", "ay", "gz"))
    print("\nfor ekf_localizer_new.py:")
    if ax["white_noise"] is not None and ay["white_noise"] is not None:
        worst = max(ax, ay, key=lambda result: result["white_noise"])
        print(f"  ACCEL_STDEV = {worst['white_noise']:.3e}   # the larger of ax and ay, "
              f"{interval(worst['white_noise'], worst['white_noise_err'])}")
    else:
        print("  ACCEL_STDEV: no slope -1/2 region found on ax or ay, look at the plot")
    if gz["white_noise"] is not None:
        print(f"  GYRO_STDEV = {gz['white_noise']:.3e}   # {interval(gz['white_noise'], gz['white_noise_err'])}")
    else:
        print("  GYRO_STDEV: no slope -1/2 region found on gz, look at the plot")
    if gz["bias_walk"] is not None:
        print(f"  BIAS_WALK_RATE_STDEV = {gz['bias_walk']:.3e}   # {interval(gz['bias_walk'], gz['bias_walk_err'])}")
    else:
        print(f"  BIAS_WALK_RATE_STDEV: no slope +1/2 region in {hours:.2f} h of data, log for longer")

    if not args.no_plot and results:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, plots = plt.subplots(1, len(results), figsize=(6 * len(results), 5), squeeze=False)
        plots = plots[0]
        for plot, (name, (result, unit)) in zip(plots, results.items()):
            taus = result["taus"]
            plot.loglog(taus, result["sigmas"], ".-", label="Allan deviation")
            if result["white"]:
                plot.loglog(taus, [result["white"](t) for t in taus], "--", label="slope -1/2 fit")
            if result["walk"]:
                plot.loglog(taus, [result["walk"](t) for t in taus], "--", label="slope +1/2 fit")
            plot.set_ylim(result["sigmas"].min() / 3, result["sigmas"].max() * 3)
            plot.set_xlabel("tau (s)")
            plot.set_ylabel(f"sigma ({unit})")
            plot.set_title(name)
            plot.grid(True, which="both", alpha=0.3)
            plot.legend()
        fig.tight_layout()
        out = os.path.splitext(args.csv)[0] + "_allan.png"
        fig.savefig(out, dpi=120)
        print(f"\nplot saved to {out}")


if __name__ == "__main__":
    main()
