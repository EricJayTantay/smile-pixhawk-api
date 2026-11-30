"""Drive with the keyboard.

w/s = forward/back, a/d = left/right, r/f = up/down, q/e = turn,
Enter after each key; x = land. Each press moves 10 cm.
The safe box still applies: a move past the edge is refused.

Run it:
    python3 18_keyboard_control.py --preview   # no drone: plot the path
    python3 18_keyboard_control.py --sim       # PX4 simulator
    python3 18_keyboard_control.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port
from smile_pixhawk import OutsideBoxError

STEP = 0.10
KEYS = {"w": (STEP, 0, 0), "s": (-STEP, 0, 0), "a": (0, -STEP, 0), "d": (0, STEP, 0),
        "r": (0, 0, STEP), "f": (0, 0, -STEP)}

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    while True:
        key = input("w a s d / r f / q e / x to land: ").strip().lower()
        if key == "x":
            break
        try:
            if key in KEYS:
                f, r, u = KEYS[key]
                drone.move(forward=f, right=r, up=u, speed=0.2)
            elif key == "q":
                drone.turn(-30)
            elif key == "e":
                drone.turn(30)
            drone.status()
        except OutsideBoxError as e:
            print("Can't go there:", e)
    drone.land()
