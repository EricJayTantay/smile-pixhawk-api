"""Visit the corners of the safe box.

Flies to four corners 0.5 m from the takeoff spot, then home.
Try changing a corner to 0.8: smile_pixhawk refuses before anything moves.

Run it:
    python3 05_goto_corners.py --preview   # no drone: plot the path
    python3 05_goto_corners.py --sim       # PX4 simulator
    python3 05_goto_corners.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

corners = [(0.5, 0.5), (0.5, -0.5), (-0.5, -0.5), (-0.5, 0.5)]

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    for x, y in corners:
        drone.goto(x, y)
        print("Now at", drone.position)
        drone.hover(1)
    drone.return_home()
    drone.land()
