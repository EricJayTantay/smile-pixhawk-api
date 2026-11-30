"""Fly a square.

A 1 m square, clockwise, then the same square counter-clockwise.

Run it:
    python3 06_square.py --preview   # no drone: plot the path
    python3 06_square.py --sim       # PX4 simulator
    python3 06_square.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.square(side=1.0)
    drone.square(side=1.0, clockwise=False)
    drone.land()
