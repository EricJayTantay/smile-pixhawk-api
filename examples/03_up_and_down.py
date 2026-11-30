"""Height steps.

Climbs in steps, hovering at each height. Heights are in meters.

Run it:
    python3 03_up_and_down.py --preview   # no drone: plot the path
    python3 03_up_and_down.py --sim       # PX4 simulator
    python3 03_up_and_down.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=0.5)
    for height in [0.5, 1.0, 1.5, 1.0, 0.5]:
        drone.goto(0, 0, height=height)
        print(f"At {height} m")
        drone.hover(3)
    drone.land()
