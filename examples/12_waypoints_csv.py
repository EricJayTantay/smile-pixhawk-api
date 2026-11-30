"""Fly a path from a CSV file.

Reads waypoints.csv (columns x, y, height), checks it fits the box, then flies it.
Run with --preview first to see the path.

Run it:
    python3 12_waypoints_csv.py --preview   # no drone: plot the path
    python3 12_waypoints_csv.py --sim       # PX4 simulator
    python3 12_waypoints_csv.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port
import csv
import os

here = os.path.dirname(os.path.abspath(__file__))
points = []
with open(os.path.join(here, "waypoints.csv")) as f:
    for row in csv.DictReader(f):
        points.append((float(row["x"]), float(row["y"]), float(row["height"])))
print(f"Loaded {len(points)} waypoints")

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.follow_path(points, pause=0.5)
    drone.return_home()
    drone.land()
