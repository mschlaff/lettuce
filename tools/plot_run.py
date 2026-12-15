#!/usr/bin/env python3
"""Plot a lettuce CSV log: ground track, altitude, airspeed and bank.

Usage:
    ./build/lettuce --csv run.csv
    python3 tools/plot_run.py run.csv            # opens a window
    python3 tools/plot_run.py run.csv out.png    # saves an image
"""
import csv
import sys

import matplotlib
matplotlib.rcParams["axes.prop_cycle"] = matplotlib.cycler(color=["#3f8f2c", "#d98a1c"])  # Lettuce green, target amber

if len(sys.argv) > 2:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

WAYPOINTS = [(0, 1500), (1500, 1500), (1500, 0), (0, 0)]


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)

    cols = {}
    with open(sys.argv[1]) as f:
        for row in csv.DictReader(f):
            for k, v in row.items():
                try:
                    cols.setdefault(k, []).append(float(v))
                except ValueError:
                    cols.setdefault(k, []).append(v)  # text columns, e.g. the flight mode

    t = cols["t"]
    fig, ax = plt.subplots(2, 2, figsize=(11, 8))
    fig.suptitle("Lettuce: survey box mission")

    track = ax[0][0]
    track.plot(cols["east"], cols["north"], lw=2, label="flight path")
    if "est_east" in cols:
        track.plot(cols["est_east"], cols["est_north"], lw=1, ls="--", color="#2b7fa0", label="EKF estimate")
    wx, wy = zip(*WAYPOINTS)
    track.scatter(wx, wy, marker="x", s=80, color="crimson", zorder=3, label="waypoints")
    track.scatter([0], [0], marker="o", s=50, color="black", zorder=3, label="start")
    track.set_xlabel("East (m)")
    track.set_ylabel("North (m)")
    track.set_title("Ground track")
    track.set_aspect("equal")
    track.legend(loc="center")
    track.grid(alpha=0.3)

    alt = ax[0][1]
    alt.plot(t, cols["alt"], lw=2, label="altitude")
    alt.plot(t, cols["target_alt"], "--", label="target")
    alt.set_xlabel("time (s)")
    alt.set_ylabel("altitude (m)")
    alt.set_title("Altitude")
    alt.legend()
    alt.grid(alpha=0.3)

    spd = ax[1][0]
    spd.plot(t, cols["airspeed"], lw=2)
    spd.set_xlabel("time (s)")
    spd.set_ylabel("airspeed (m/s)")
    spd.set_title("Airspeed")
    spd.grid(alpha=0.3)

    bank = ax[1][1]
    bank.plot(t, cols["bank_deg"], lw=2)
    bank.axhline(35, color="gray", ls=":")
    bank.axhline(-35, color="gray", ls=":")
    bank.set_xlabel("time (s)")
    bank.set_ylabel("bank (deg)")
    bank.set_title("Bank angle (limit 35 deg)")
    bank.grid(alpha=0.3)

    fig.tight_layout()
    if len(sys.argv) > 2:
        fig.savefig(sys.argv[2], dpi=110)
        print("saved", sys.argv[2])
    else:
        plt.show()


if __name__ == "__main__":
    main()
