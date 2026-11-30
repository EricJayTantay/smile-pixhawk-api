"""Figure eight.

A 1 m long figure eight through the takeoff spot.

Run it:
    python3 10_figure_eight.py --preview   # no drone: plot the path
    python3 10_figure_eight.py --sim       # PX4 simulator
    python3 10_figure_eight.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.figure_eight(size=1.0, laps=2)
    drone.land()
