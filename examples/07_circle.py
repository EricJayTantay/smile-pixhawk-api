"""Fly a circle.

Two laps of a 0.5 m circle around the takeoff spot.

Run it:
    python3 07_circle.py --preview   # no drone: plot the path
    python3 07_circle.py --sim       # PX4 simulator
    python3 07_circle.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.circle(radius=0.5, laps=2)
    drone.land()
