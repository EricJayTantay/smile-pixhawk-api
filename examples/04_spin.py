"""Spin in place.

Turns a full circle in 90-degree steps, then faces forward again.

Run it:
    python3 04_spin.py --preview   # no drone: plot the path
    python3 04_spin.py --sim       # PX4 simulator
    python3 04_spin.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    for _ in range(4):
        drone.turn(90)      # positive = clockwise, seen from above
        drone.hover(1)
    drone.face(0)           # back to the takeoff heading
    drone.land()
