"""Same square, three speeds.

Flies the square at 0.1, 0.2 and 0.3 m/s. Compare the flight logs afterwards:
faster usually means bigger tracking error.

Run it:
    python3 16_speed_test.py --preview   # no drone: plot the path
    python3 16_speed_test.py --sim       # PX4 simulator
    python3 16_speed_test.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    for speed in [0.1, 0.2, 0.3]:
        print(f"Speed {speed} m/s")
        drone.square(side=1.0, speed=speed, pause=0.5)
    drone.land()
