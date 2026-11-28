#!/usr/bin/env python3
"""Analyse a rwan capture.

Usage:  python analyze.py [capture.csv]     (default: newest file in captures/)

Method
  * Gyro Z  -> instantaneous speed (fast, clean, but scale/offset not exact)
  * Accel X/Y -> the platter's tiny tilt makes gravity rotate once per revolution
    in the sensor frame; its frequency, timed by the nRF52840 crystal, gives the
    absolute average speed. That is then used to calibrate the gyro scale.
"""
import glob
import os
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # project root
import sys

import numpy as np
from scipy.optimize import minimize_scalar

GYRO_DPS_PER_LSB = 0.0175   # +/-500 dps range
ACC_G_PER_LSB = 0.061e-3    # +/-2 g range
NOMINALS = (100 / 3, 45.0, 78.26)
TRIM_START_S = 5.0          # ignore first seconds after spin-up
TRIM_END_S = 1.0


def load(path):
    d = np.loadtxt(path, delimiter=",", skiprows=1, dtype=np.int64)
    if d.ndim != 2 or len(d) < 1000:
        sys.exit("Capture too short.")
    idx, t_raw = d[:, 0], d[:, 1]
    dt = np.diff(t_raw) % (1 << 32)                      # undo 32-bit wrap
    t = np.concatenate([[0], np.cumsum(dt)]) * 1e-6       # seconds, crystal time
    g = d[:, 2:5] * GYRO_DPS_PER_LSB
    a = d[:, 5:8] * ACC_G_PER_LSB
    return idx, t, g, a


def longest_run(mask):
    m = np.concatenate([[False], mask, [False]]).astype(np.int8)
    edges = np.flatnonzero(np.diff(m))
    starts, ends = edges[::2], edges[1::2]
    if len(starts) == 0:
        return 0, 0
    k = np.argmax(ends - starts)
    return starts[k], ends[k]


def _power(f, t, z):
    return np.abs(np.dot(z, np.exp(-2j * np.pi * f * t))) ** 2


def est_freq(t, z, f0, span=0.05, npts=201):
    """Frequency of a rotating phasor in z(t), searched near +/-f0.
    Returns (f, amplitude, 1-sigma white-noise uncertainty of f)."""
    t = t - t.mean()
    best_f, best_p = None, -1.0
    for sign in (1, -1):
        grid = sign * f0 * np.linspace(1 - span, 1 + span, npts)
        p = np.abs(np.exp(-2j * np.pi * np.outer(grid, t)) @ z) ** 2
        k = int(np.argmax(p))
        if p[k] > best_p:
            best_p, best_f = p[k], grid[k]
    step = f0 * 2 * span / (npts - 1)
    r = minimize_scalar(lambda f: -_power(f, t, z),
                        bounds=(best_f - step, best_f + step),
                        method="bounded", options={"xatol": 1e-10})
    f = r.x
    c = np.mean(z * np.exp(-2j * np.pi * f * t))
    resid = z - c * np.exp(2j * np.pi * f * t)
    amp = abs(c)
    n, T = len(t), t[-1] - t[0]
    sig_f = np.sqrt(6 * np.mean(np.abs(resid) ** 2)) / (2 * np.pi * amp * np.sqrt(n) * T)
    return f, amp, sig_f


def smooth(x, n):
    n = max(1, int(n))
    return np.convolve(x, np.ones(n) / n, mode="same")


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        files = sorted(glob.glob("captures/*.csv"))
        if not files:
            sys.exit("No captures found in captures/")
        path = files[-1]
    print(f"File: {path}")

    idx, t, g, a = load(path)
    n = len(t)
    lost = int(idx[-1] - idx[0] + 1 - n)
    fs = (idx[-1] - idx[0]) / t[-1]
    print(f"Samples: {n}   lost: {lost}   duration: {t[-1]:.1f} s")
    print(f"IMU sample rate measured against crystal: {fs:.3f} Hz "
          f"({(fs / 208 - 1) * 100:+.2f}% vs nominal 208 Hz)")

    gz = g[:, 2]

    # --- gyro zero offset from the stopped part --------------------------------
    s0, s1 = longest_run(np.abs(gz) < 30)
    trim = int(0.5 * fs)
    if (s1 - s0) > 2 * fs + 2 * trim:
        offset = float(np.median(gz[s0 + trim:s1 - trim]))
        print(f"Gyro offset (platter stopped, {(s1 - s0) / fs:.1f} s): {offset:+.3f} dps")
    else:
        offset = 0.0
        print("WARNING: no stopped section found - gyro offset not removed "
              "(the accelerometer result is unaffected).")

    # --- steady spinning section --------------------------------------------
    gzc = gz - offset
    r0, r1 = longest_run(np.abs(gzc) > 100)
    r1 = np.searchsorted(t, t[r1 - 1] - TRIM_END_S)
    # wait until the platter has really settled (belt drives take a while)
    sp = smooth(np.abs(gzc[r0:r1]), 2 * fs)
    one = int(fs)
    final = sp[-10 * one:-one].mean()
    for tol in (0.001, 0.003, 0.01):
        bad = np.flatnonzero(np.abs(sp[:-one] / final - 1) > tol)
        start = r0 + (bad[-1] + 1 if len(bad) else 0) + one
        if r1 - start >= 20 * fs:
            break
    print(f"Platter up to speed ~{t[r0]:.1f} s, settled within {tol * 100:.1f}% "
          f"at {t[start]:.1f} s")
    r0 = start
    if r1 - r0 < 20 * fs:
        sys.exit("Need at least ~26 s of steady spinning.")
    seg = slice(r0, r1)
    ts, gs = t[seg], gzc[seg]
    T = ts[-1] - ts[0]
    print(f"Steady section used: {T:.1f} s")

    rpm_gyro = abs(gs.mean()) / 6

    # --- accelerometer (gravity) method -------------------------------------
    z = a[seg, 0] + 1j * a[seg, 1]
    z = z - z.mean()
    f, amp, sig_f = est_freq(ts, z, rpm_gyro / 60)
    rpm_acc = 60 * abs(f)
    sig_rpm = 60 * sig_f
    tilt_deg = np.degrees(np.arcsin(min(amp, 1.0)))
    k = rpm_acc / rpm_gyro
    nominal = min(NOMINALS, key=lambda r: abs(r - rpm_acc))

    # --- repeatability: independent windows ---------------------------------
    win_results = {}
    for W in (10, 20, 30):
        vals = []
        for w0 in np.arange(ts[0], ts[-1] - W + 1e-9, W):
            m = (ts >= w0) & (ts < w0 + W)
            zw = z[m] - z[m].mean()
            fw, _, _ = est_freq(ts[m], zw, rpm_acc / 60, span=0.03, npts=121)
            vals.append(60 * abs(fw))
        if len(vals) >= 2:
            win_results[W] = np.array(vals)

    # --- calibrated instantaneous speed --------------------------------------
    rpm_inst = k * np.abs(gs) / 6
    rpm_s = smooth(rpm_inst, 0.25 * fs)
    core = slice(int(fs), -int(fs))         # avoid smoothing edge effects
    dev = (rpm_s[core] / rpm_acc - 1) * 100

    print()
    print("================ RESULT ================")
    print(f"Nominal speed:          {nominal:.3f} RPM")
    print(f"Accel (absolute):       {rpm_acc:.4f} RPM   "
          f"({(rpm_acc / nominal - 1) * 100:+.3f}% vs nominal)")
    print(f"  white-noise limit:    +/-{sig_rpm:.5f} RPM  ({sig_rpm / rpm_acc * 100:.4f}%)")
    print(f"  tilt signal:          {amp * 1000:.2f} mg  (= {tilt_deg:.3f} deg platter tilt)")
    print(f"Gyro (uncalibrated):    {rpm_gyro:.4f} RPM   -> gyro scale correction {k:.5f}")
    for W, v in win_results.items():
        print(f"  {W:2d} s windows (n={len(v)}): mean {v.mean():.4f}  "
              f"spread (std) {v.std(ddof=1):.5f} RPM = {v.std(ddof=1) / v.mean() * 100:.4f}%")
    print(f"Speed variation (gyro, 0.25 s avg): "
          f"{dev.min():+.3f}% .. {dev.max():+.3f}%   rms {dev.std():.4f}%")
    print("========================================")

    # --- plots ---------------------------------------------------------------
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(3, 1, figsize=(11, 10))

    ax[0].plot(ts - ts[0], rpm_s, lw=0.8, label="gyro, calibrated, 0.25 s avg")
    ax[0].plot(ts - ts[0], smooth(rpm_inst, 2 * fs), lw=1.5, label="2 s avg")
    ax[0].axhline(rpm_acc, color="k", ls="--", lw=1, label=f"accel mean {rpm_acc:.4f}")
    ax[0].axhline(nominal, color="r", ls=":", lw=1, label=f"nominal {nominal:.3f}")
    ax[0].set_ylabel("RPM")
    ax[0].set_title(os.path.basename(path))
    ax[0].legend(fontsize=8, loc="upper right")
    ax[0].set_xlim(1, T - 1)
    lo, hi = min(rpm_s[core].min(), nominal), max(rpm_s[core].max(), nominal)
    pad = 0.15 * (hi - lo) + 1e-3
    ax[0].set_ylim(lo - pad, hi + pad)

    m = (ts - ts[0]) < 12
    ax[1].plot(ts[m] - ts[0], smooth(z.real, fs / 10)[m] * 1000, label="accel X")
    ax[1].plot(ts[m] - ts[0], smooth(z.imag, fs / 10)[m] * 1000, label="accel Y")
    ax[1].set_ylabel("mg (mean removed)")
    ax[1].set_xlabel("s")
    ax[1].set_title("Gravity tilt signal (should be two clean sine waves, 90 deg apart)")
    ax[1].legend(fontsize=8)

    for W, v in win_results.items():
        ax[2].plot(np.full(len(v), W) + np.linspace(-1, 1, len(v)), v, "o", label=f"{W} s")
    ax[2].axhline(rpm_acc, color="k", ls="--", lw=1)
    ax[2].set_xlabel("window length (s)")
    ax[2].set_ylabel("RPM")
    ax[2].set_title("Accel estimate per independent window (spread = real-world precision)")
    ax[2].legend(fontsize=8)

    fig.tight_layout()
    png = os.path.splitext(path)[0] + ".png"
    fig.savefig(png, dpi=120)
    print(f"Plot saved: {png}")
    plt.show()


if __name__ == "__main__":
    main()
