#!/usr/bin/env python3
"""Plot one hover flight from its rosbag CSV exports.

Usage (from the phase1-hover folder):
    python3 analysis/plot_flight.py hover6 --title "Ki=1, i_range +-50, midpoint 1390"

Reads   data/<flight>_range.csv, _fly_commands.csv, _picamera_twist.csv, _battery.csv
Writes  plots/<flight>_analysis.png  and prints a short summary.
"""
import argparse
import csv
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

TARGET_CM = 20.0          # takeoff target set in pid_controller.py reset()
BAND_CM = 3.0             # success band: 20 +- 3 cm
PITCH_LIMIT = 1400        # lower clamp of the roll/pitch PID output


def load(path, cols):
    """Return {col: np.array}; '%time' (ns) becomes 't' (s)."""
    out = {c: [] for c in cols}
    t = []
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                vals = [float(row[c]) for c in cols]
            except (ValueError, KeyError):
                continue
            t.append(int(row["%time"]) * 1e-9)
            for c, v in zip(cols, vals):
                out[c].append(v)
    out = {c: np.array(v) for c, v in out.items()}
    out["t"] = np.array(t)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("flight", help="e.g. hover6")
    ap.add_argument("--title", default="")
    ap.add_argument("--data", default="data")
    ap.add_argument("--out", default="plots")
    a = ap.parse_args()
    p = lambda s: os.path.join(a.data, "%s_%s.csv" % (a.flight, s))

    rng = load(p("range"), ["field.range"])
    cmd = load(p("fly_commands"), ["field.roll", "field.pitch", "field.throttle"])
    has_flow = os.path.exists(p("picamera_twist"))
    if has_flow:
        flow = load(p("picamera_twist"), ["field.twist.linear.x", "field.twist.linear.y"])
        has_flow = len(flow["t"]) > 1
    if not has_flow:   # e.g. hover1/2: camera sent no frames
        flow = {"t": np.array([0.0, 1.0]), "field.twist.linear.x": np.zeros(2),
                "field.twist.linear.y": np.zeros(2)}
    bat = load(p("battery"), ["field.vbat"]) if os.path.exists(p("battery")) else None

    # fly_commands is only published while FLYING -> its first message = takeoff
    t0, t1 = cmd["t"][0], cmd["t"][-1]
    lo, hi = t0 - 0.5, t1 + 1.0

    def win(d):
        m = (d["t"] >= lo) & (d["t"] <= hi)
        return {k: v[m] for k, v in d.items()}

    rng = win(rng)
    if has_flow:
        flow = win(flow)
    h = rng["field.range"] * 100.0
    h[h > 100] = np.nan                      # 8.19 m = VL53L0X "invalid"

    # optical flow velocity (m/s) -> displacement (cm), integrated from takeoff
    ft = flow["t"]
    dt = np.diff(ft, prepend=ft[0])
    after = ft >= t0
    x = np.cumsum(flow["field.twist.linear.x"] * dt * after) * 100.0
    y = np.cumsum(flow["field.twist.linear.y"] * dt * after) * 100.0

    # summary over the airborne part (height > 8 cm)
    air = (rng["t"] >= t0) & (rng["t"] <= t1) & (h > 8)
    in_band = np.abs(h[air] - TARGET_CM) <= BAND_CM
    print("flight            :", a.flight)
    print("commanded time    : %.1f s" % (t1 - t0))
    print("airborne (>8 cm)  : %.1f s" % (air.sum() / 30.0))
    if air.any():
        print("height mean / std : %.1f / %.1f cm" % (np.nanmean(h[air]), np.nanstd(h[air])))
        print("in 20 +- 3 cm     : %.0f %%" % (100.0 * in_band.mean()))
    print("throttle mean     : %.0f" % cmd["field.throttle"].mean())
    print("pitch mean        : %.0f" % cmd["field.pitch"].mean())
    if has_flow:
        print("drift fwd / right : %.0f / %.0f cm" % (y[-1], x[-1]))
    else:
        print("drift             : no optical flow data")
    if bat is not None:
        b = win(bat)["field.vbat"]
        if len(b):
            print("battery (web)     : %.1f -> %.1f V" % (b[0], b[-1]))

    # ---- plot ----
    blue, orange, grey = "#2a6fdb", "#d9822b", "#888888"
    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    title = a.flight + (" - " + a.title if a.title else "")
    fig.suptitle(title, fontsize=13)

    ax[0].axhspan(TARGET_CM - BAND_CM, TARGET_CM + BAND_CM, color=blue, alpha=0.08)
    ax[0].axhline(TARGET_CM, color="#333", ls="--", lw=1)
    ax[0].text(0, TARGET_CM + 1, "target 20 cm", fontsize=9)
    ax[0].plot(rng["t"] - t0, h, color=blue, lw=2)
    ax[0].set_ylabel("height (cm)")

    ax[1].axhline(1500, color=grey, lw=1)
    ax[1].axhline(PITCH_LIMIT, color="#c0392b", ls=":", lw=1)
    ax[1].plot(cmd["t"] - t0, cmd["field.pitch"], color=orange, lw=2,
               label="pitch (<1500 = lean back)")
    ax[1].plot(cmd["t"] - t0, cmd["field.roll"], color=blue, lw=1, alpha=0.8, label="roll")
    ax[1].set_ylabel("RC")
    ax[1].legend(frameon=False, fontsize=9)

    ax[2].axhline(0, color=grey, lw=1)
    if has_flow:
        ax[2].plot(ft - t0, y, color=orange, lw=2, label="forward (+y)")
        ax[2].plot(ft - t0, x, color=blue, lw=2, label="right (+x)")
    else:
        ax[2].text(0.5, 0.5, "no optical flow data", transform=ax[2].transAxes,
                   ha="center", color=grey)
    ax[2].set_ylabel("optical-flow\ndisplacement (cm)")
    ax[2].set_xlabel("time after takeoff (s)")
    if has_flow:
        ax[2].legend(frameon=False, fontsize=9)

    for a_ in ax:
        a_.grid(alpha=0.25)
        a_.spines[["top", "right"]].set_visible(False)

    os.makedirs(a.out, exist_ok=True)
    out = os.path.join(a.out, a.flight + "_analysis.png")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print("saved             :", out)


if __name__ == "__main__":
    main()
