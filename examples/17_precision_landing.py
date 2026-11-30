"""Land on a mark.

Lands on a taped mark at (0.4, 0.3) and reports how far off it touched down.

Run it:
    python3 17_precision_landing.py --preview   # no drone: plot the path
    python3 17_precision_landing.py --sim       # PX4 simulator
    python3 17_precision_landing.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port
import math

MARK = (0.4, 0.3)

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.goto(*MARK)
    drone.goto(*MARK, height=0.4, speed=0.15)
    drone.hover(2)
    drone.land(speed=0.15)
    p = drone.position
    print(f"Landed {math.hypot(p.x - MARK[0], p.y - MARK[1]) * 100:.1f} cm from the mark")
