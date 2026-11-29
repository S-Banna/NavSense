#!/usr/bin/env python3
"""
Is this phone's gyro real? Works on a session's mav0/imu0/data.csv (EuRoC layout).

  py check_gyro.py <session>/mav0/imu0/data.csv
  py check_gyro.py data.csv --expect 90 --from-s 5 --to-s 20     # you turned the car/phone by 90 degrees in that window

What it prints
  1. timing   period, jitter, and how far the period is from a round number. A software timer gives exactly the
              requested period; a sensor's own clock (FIFO / sensor hub) gives an odd, slightly-off period.
  2. quantisation  smallest step in the gyro values. Fractions of the sensor's LSB mean the hub averages raw samples.
  3. rest noise    std and bias of the gyro in the first second (the phone should be still then).
  4. turn test     integrates the gyro about the vertical axis (gravity direction from the accelerometer, so it works
                   whatever way the phone is mounted) and prints the accumulated heading. THE decisive test:
                   a real gyro gives ~90 deg for a 90 deg turn, a fake or dead one gives ~0.
"""
import argparse

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--from-s", type=float, default=0.0, help="start of the window for the turn test (s)")
    ap.add_argument("--to-s", type=float, default=None, help="end of the window for the turn test (s)")
    ap.add_argument("--expect", type=float, default=None, help="known turn angle in degrees (for a pass/fail)")
    a = ap.parse_args()

    d = np.loadtxt(a.csv, delimiter=",", comments="#")
    t = (d[:, 0] - d[0, 0]) * 1e-9
    w, acc = d[:, 1:4], d[:, 4:7]
    dt = np.diff(t)
    med = float(np.median(dt))

    print(f"samples {len(t)} | span {t[-1]:.1f} s | rate {1 / med:.1f} Hz")
    print(f"[timing] period {med * 1e3:.4f} ms | jitter (std) {np.std(dt) * 1e6:.2f} us | "
          f"{(med / round(med, 3) - 1) * 100:+.2f}% from the nearest round ms value")
    print("         -> evenly spaced stamps with an ODD period = the sensor's own clock (FIFO batching), which is normal for real IMUs.")
    print("            A software generator would give exactly the requested period, or ms-level jitter.")

    steps = []
    for k in range(3):
        diffs = np.abs(np.diff(w[:, k]))
        diffs = diffs[diffs > 1e-9]
        if len(diffs):
            steps.append(diffs.min())
    if steps:
        print(f"[quantisation] smallest gyro step {min(steps):.3e} rad/s")

    rest = t < min(1.0, t[-1])
    print(f"[rest] first {rest.sum()} samples: std {np.array2string(w[rest].std(axis=0), precision=5)} rad/s, "
          f"bias {np.array2string(w[rest].mean(axis=0), precision=5)} rad/s")
    if np.all(w == 0) or np.all(w.std(axis=0) < 1e-9):
        print("         !!! gyro output is constant/zero: dead or fake")

    up = acc[rest].mean(axis=0)
    up = up / np.linalg.norm(up)
    print(f"[mount] gravity (up) in device axes: {np.array2string(up, precision=2)}  (|a| = {np.linalg.norm(acc[rest].mean(axis=0)):.2f} m/s^2)")

    sel = (t >= a.from_s) & ((t <= a.to_s) if a.to_s is not None else True)
    if sel.sum() < 10:
        print("[turn] window too small")
        return
    wz = (w - w[rest].mean(axis=0)) @ up                       # yaw rate about the vertical axis, bias removed
    ts, ws = t[sel], wz[sel]
    ang = np.concatenate([[0.0], np.cumsum(0.5 * (ws[1:] + ws[:-1]) * np.diff(ts))])
    deg = np.degrees(ang)
    print(f"[turn] window {ts[0]:.1f}-{ts[-1]:.1f} s | peak yaw rate {np.degrees(np.abs(ws).max()):.1f} deg/s | "
          f"net heading change {deg[-1]:+.1f} deg | max swing {deg.max() - deg.min():.1f} deg")
    if a.expect is not None:
        err = abs(abs(deg[-1]) - a.expect) / a.expect * 100
        print(f"       expected {a.expect:.0f} deg -> error {err:.1f}%  ->  "
              + ("REAL: the gyro measures rotation" if err < 15 else "does NOT match: check the window, or the gyro is not measuring rotation"))
    elif np.degrees(np.abs(ws).max()) < 3:
        print("       no rotation in this window: do the 90 deg turn test (see --expect) to settle it")


if __name__ == "__main__":
    main()