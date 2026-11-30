"""Triangle to hexagon.

One loop adds a side each time.

Run it:
    python3 08_polygons.py --preview   # no drone: plot the path
    python3 08_polygons.py --sim       # PX4 simulator
    python3 08_polygons.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    for sides in range(3, 7):
        print(f"{sides} sides")
        drone.polygon(sides, radius=0.5)
    drone.land()
