#!/usr/bin/env python3
"""
plot_mag_spin.py  —  quick-look plots for a magnetometer SPIN log.

Usage:
    python plot_mag_spin.py RUN0023_MAG.csv
    python plot_mag_spin.py RUN0023_MAG.csv --sensor s1     # just one sensor
    python plot_mag_spin.py RUN0023_MAG.csv --save-only     # don't pop a window, just save PNG

Expects the FRIENDS column format: s1_x,s1_y,s1_z (and/or s2_x,s2_y,s2_z).
For each sensor it shows three panels:
  1. each axis + magnitude over time  (see the spin happen)
  2. X vs Y with a fitted circle       (the calibration view)
  3. field magnitude over time: raw vs after removing the circle's centre

WHY A CIRCLE?  When you spin the board about a vertical axis (components up),
the sensor reads:   m = (rotating Earth-field vector) + (fixed sensor offset).
The horizontal part of Earth's field keeps the SAME length but its direction
turns as you spin, so on its own it would trace a circle centred on zero.
The sensor's fixed hard-iron offset just SHIFTS that circle's centre away from
the origin. So the X-Y readings must lie on a circle whose
    centre = the hard-iron offset      radius = the horizontal field strength.
Fitting a circle is how we read those two numbers off the data. (A full 3-D
tumble traces a sphere the same way; a single-axis spin is one slice = a circle.)
"""
import argparse
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


def circle_fit(P2):
    """Least-squares circle through 2-D points P2 (N x 2).
    Solve  x^2+y^2 = 2*a*x + 2*b*y + c  ->  centre (a,b), radius sqrt(c+a^2+b^2)."""
    x, y = P2[:, 0], P2[:, 1]
    A = np.column_stack([2*x, 2*y, np.ones(len(x))])
    d = x**2 + y**2
    a, b, c = np.linalg.lstsq(A, d, rcond=None)[0]
    centre = np.array([a, b])
    R = np.sqrt(c + a*a + b*b)
    return centre, R


def analyse(df, sensor):
    P = df[[f"{sensor}_x", f"{sensor}_y", f"{sensor}_z"]].to_numpy(float)
    t = (df["ms"] - df["ms"].iloc[0]) / 1000.0
    raw = np.linalg.norm(P, axis=1)
    # fit the circle in the X-Y plane (the two axes that sweep during a flat spin)
    centre, R = circle_fit(P[:, :2])
    recentred = np.sqrt((P[:, 0]-centre[0])**2 + (P[:, 1]-centre[1])**2)
    return dict(P=P, t=t, raw=raw, centre=centre, R=R, recentred=recentred,
                cv_raw=100*raw.std()/raw.mean(),
                cv_recentred=100*recentred.std()/recentred.mean())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--sensor", default="both", choices=["s1", "s2", "both"])
    ap.add_argument("--save-only", action="store_true")
    args = ap.parse_args()

    df = pd.read_csv(args.csv)
    sensors = ["s1", "s2"] if args.sensor == "both" else [args.sensor]
    AX = {"x": "#e34948", "y": "#eb6834", "z": "#2a78d6", "mag": "#008300"}

    fig, axes = plt.subplots(len(sensors), 3, figsize=(15, 4.4*len(sensors)), squeeze=False)
    for row, s in enumerate(sensors):
        r = analyse(df, s)
        print(f"\n{s}: circle centre (offset) = ({r['centre'][0]:.0f}, {r['centre'][1]:.0f}) counts, "
              f"radius (field) = {r['R']:.0f} counts")
        print(f"    magnitude scatter: raw {r['cv_raw']:.0f}%  ->  after removing offset {r['cv_recentred']:.0f}%")

        a0, a1, a2 = axes[row]
        # panel 1: axes + magnitude over time
        for comp, col in [("x", AX["x"]), ("y", AX["y"]), ("z", AX["z"])]:
            a0.plot(r["t"], df[f"{s}_{comp}"], color=col, lw=0.7, label=comp)
        a0.plot(r["t"], r["raw"], color=AX["mag"], lw=0.7, label="|m|")
        a0.set_title(f"{s}: readings over time", loc="left", fontweight="bold")
        a0.set_xlabel("time (s)"); a0.set_ylabel("counts"); a0.legend(ncol=4, fontsize=8)

        # panel 2: X-Y circle
        a1.scatter(r["P"][:, 0], r["P"][:, 1], s=4, color="#9ec5f4", alpha=0.5, label="samples")
        th = np.linspace(0, 2*np.pi, 200)
        a1.plot(r["centre"][0]+r["R"]*np.cos(th), r["centre"][1]+r["R"]*np.sin(th),
                color="#2a78d6", lw=1.8, label=f"fitted circle (R={r['R']:.0f})")
        a1.scatter(*r["centre"], marker="*", s=200, color="#2a78d6", edgecolor="k", lw=.5, label="offset (centre)")
        a1.scatter(0, 0, marker="+", s=140, color="k")
        a1.annotate("origin", (0, 0), xytext=(6, 4), textcoords="offset points", fontsize=8)
        a1.set_aspect("equal"); a1.set_title(f"{s}: X vs Y (circle fit)", loc="left", fontweight="bold")
        a1.set_xlabel("X (counts)"); a1.set_ylabel("Y (counts)"); a1.legend(fontsize=8)

        # panel 3: magnitude raw vs recentred
        a2.plot(r["t"], r["raw"], color="#e34948", lw=0.8, label=f"raw |m| (CV {r['cv_raw']:.0f}%)")
        a2.plot(r["t"], r["recentred"], color="#1baf7a", lw=0.8,
                label=f"offset removed (CV {r['cv_recentred']:.0f}%)")
        a2.axhline(r["R"], color="k", lw=1, ls="--", label="true field (circle R)")
        a2.set_title(f"{s}: is |m| constant?", loc="left", fontweight="bold")
        a2.set_xlabel("time (s)"); a2.set_ylabel("field magnitude (counts)"); a2.legend(fontsize=8)

    for ax in axes.ravel():
        ax.grid(True, color="#e1e0d9", lw=0.6)
        ax.spines[["top", "right"]].set_visible(False)
    fig.suptitle(f"{args.csv} — spin quick-look", x=0.01, ha="left", fontsize=14, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.97])

    out = args.csv.rsplit(".", 1)[0] + "_plot.png"
    fig.savefig(out, dpi=170, bbox_inches="tight")
    print(f"\nsaved {out}")
    if not args.save_only:
        plt.show()


if __name__ == "__main__":
    main()
