"""How still can it hover?

Hovers for 30 s, measures the distance from the target 10 times a second,
and prints the RMS and worst error.

Run it:
    python3 14_hover_accuracy.py --preview   # no drone: plot the path
    python3 14_hover_accuracy.py --sim       # PX4 simulator
    python3 14_hover_accuracy.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port
import math

errors = []
with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.hover(3)                      # settle first
    for _ in range(300):                # 30 s at 10 Hz
        p = drone.position
        errors.append(math.hypot(p.x, p.y))
        drone.hover(0.1)
    drone.land()

rms = math.sqrt(sum(e * e for e in errors) / len(errors))
print(f"Hover error: RMS {rms * 100:.1f} cm, worst {max(errors) * 100:.1f} cm")
