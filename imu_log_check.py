#!/usr/bin/env python3
"""Checks a raw IMU log from `bno086.py --raw-log` for dropped or unevenly spaced samples.

    python bno086.py --port COM6 --raw-log logs/imu_static.csv     # Ctrl+C to stop
    python imu_log_check.py logs/imu_static.csv

The Allan and drift analyses need an evenly spaced series with no gaps, so run this first.
"""
import argparse
from collections import Counter

import numpy as np

COLUMNS = ("rx_monotonic_ns", "seq", "t_ms", "heading", "ax", "ay", "az", "gx", "gy", "gz")
MAX_STEP_ROWS = 8  # how many distinct t_ms step sizes to list


def load(path):
    """Returns the log as a float array, one row per sample. A missing seq or t_ms ("None") becomes NaN."""
    rows = []
    with open(path) as f:
        header = f.readline().strip().split(",")
        if tuple(header) != COLUMNS:
            raise SystemExit(f"{path}: unexpected header {header}")
        for line in f:
            parts = line.strip().split(",")
            if len(parts) != len(COLUMNS):
                continue  # a line cut short when logging was stopped
            try:
                rows.append([float(p) if p != "None" else np.nan for p in parts])
            except ValueError:
                continue
    return np.array(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    args = ap.parse_args()

    data = load(args.csv)
    n = len(data)
    if n < 2:
        raise SystemExit("not enough samples")
    col = {name: data[:, i] for i, name in enumerate(COLUMNS)}

    t_ms, seq = col["t_ms"], col["seq"]
    steps = np.diff(t_ms)
    steps = steps[np.isfinite(steps)]
    restarts = int((steps < 0).sum())  # the board's clock went backwards
    good_steps = steps[steps >= 0]
    board_s = good_steps.sum() / 1000
    pc_s = (col["rx_monotonic_ns"][-1] - col["rx_monotonic_ns"][0]) / 1e9

    print(f"{n} samples, {board_s:.1f} s by the board clock, {pc_s:.1f} s by the PC clock")
    if board_s > 0:
        print(f"mean rate {len(good_steps) / board_s:.2f} Hz")

    print("\nt_ms step sizes (should be one value, or two neighbours if the period isn't a whole ms):")
    counts = Counter(good_steps.astype(int))
    for step, count in counts.most_common(MAX_STEP_ROWS):
        print(f"  {step:>6} ms   {count:>9}   {100 * count / len(good_steps):6.2f} %")
    if len(counts) > MAX_STEP_ROWS:
        print(f"  ... and {len(counts) - MAX_STEP_ROWS} other step sizes, up to {int(good_steps.max())} ms")

    seq_steps = np.diff(seq)
    seq_steps = seq_steps[np.isfinite(seq_steps)]
    gaps = seq_steps[seq_steps > 1]
    missed = int((gaps - 1).sum())
    print(f"\nseq: {missed} samples missed in {len(gaps)} gaps"
          + (f", biggest gap {int(gaps.max() - 1)} samples" if len(gaps) else "")
          + f"   ({100 * missed / (n + missed):.3f} % lost)")
    backwards = int((seq_steps < 1).sum())
    if backwards or restarts:
        print(f"seq went backwards or repeated {backwards} times, t_ms went backwards {restarts} times (board restart?)")

    print("\ninvalid (NaN) readings:")
    for name in ("ax", "ay", "az", "gx", "gy", "gz"):
        print(f"  {name}  {int(np.isnan(col[name]).sum())}")


if __name__ == "__main__":
    main()
