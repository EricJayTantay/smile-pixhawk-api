"""Spiral up.

Circles while climbing from 0.5 m to 1.3 m: a 3D path.

Run it:
    python3 11_helix.py --preview   # no drone: plot the path
    python3 11_helix.py --sim       # PX4 simulator
    python3 11_helix.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=0.5)
    drone.helix(radius=0.4, start_height=0.5, end_height=1.3, turns=2)
    drone.land()
