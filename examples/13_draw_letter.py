"""Draw a letter in the air.

Traces letters in the vertical plane in front of the takeoff spot:
x = 0, y is left-right, height is up-down. Add your own letters.

Run it:
    python3 13_draw_letter.py --preview   # no drone: plot the path
    python3 13_draw_letter.py --sim       # PX4 simulator
    python3 13_draw_letter.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

LETTERS = {  # strokes as (sideways, height) points, about 0.8 m wide and tall
    "N": [(-0.4, 0.5), (-0.4, 1.3), (0.4, 0.5), (0.4, 1.3)],
    "Z": [(-0.4, 1.3), (0.4, 1.3), (-0.4, 0.5), (0.4, 0.5)],
    "M": [(-0.4, 0.5), (-0.4, 1.3), (0.0, 0.8), (0.4, 1.3), (0.4, 0.5)],
}
letter = "M"

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    path = [(0.0, side, height) for side, height in LETTERS[letter]]
    drone.follow_path(path, speed=0.2, pause=0.5)
    drone.goto(0, 0, height=1.0)
    drone.land()
