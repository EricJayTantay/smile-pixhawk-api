"""Take off, hover, land.

The simplest flight: 1 m up, hover for 10 seconds, land.

Run it:
    python3 02_hover.py --preview   # no drone: plot the path
    python3 02_hover.py --sim       # PX4 simulator
    python3 02_hover.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.hover(10)
    drone.land()
