"""Live top-down plot of a flight.

Run it in a second terminal while a flight script runs (on a computer with a
screen), or afterwards to replay a log:

    python3 21_live_plot.py                              # follows flight_logs/latest.csv
    python3 21_live_plot.py flight_logs/flight_20261102_141500.csv

Blue = where the drone is, orange dashes = where smile_pixhawk told it to go.
"""

import csv
import sys

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from smile_pixhawk import SafetyConfig

path = sys.argv[1] if len(sys.argv) > 1 else "flight_logs/latest.csv"
cfg = SafetyConfig()

fig, ax = plt.subplots(figsize=(6, 6))
for half, style in ((cfg.half_box_m, "-"), (cfg.breach_limit_m, "--"), (cfg.command_limit_m, ":")):
    ax.plot([-half, half, half, -half, -half], [half, half, -half, -half, half], "k" + style, lw=1)
actual, = ax.plot([], [], color="tab:blue", label="drone")
target, = ax.plot([], [], "--", color="tab:orange", label="setpoint")
dot, = ax.plot([], [], "o", color="tab:blue")
lim = cfg.half_box_m + 0.1
ax.set_xlim(-lim, lim)
ax.set_ylim(-lim, lim)
ax.set_aspect("equal")
ax.set_xlabel("y (m), right")
ax.set_ylabel("x (m), forward")
ax.legend(loc="upper right")
title = ax.set_title(path)


def update(_):
    try:
        with open(path) as f:
            rows = [r for r in csv.DictReader(f) if r["x"]]
    except (FileNotFoundError, KeyError):
        return actual, target, dot
    if rows:
        actual.set_data([float(r["y"]) for r in rows], [float(r["x"]) for r in rows])
        target.set_data([float(r["sp_y"]) for r in rows], [float(r["sp_x"]) for r in rows])
        dot.set_data([float(rows[-1]["y"])], [float(rows[-1]["x"])])
        r = rows[-1]
        title.set_text(f"t={r['time_s']} s  height={float(r['height']):.2f} m  {r['mode']}")
    return actual, target, dot


anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
plt.show()
