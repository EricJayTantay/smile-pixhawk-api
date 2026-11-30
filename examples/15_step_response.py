"""Step response: a first controls lesson.

Moves 0.5 m sideways and records how the drone gets there.
Prints the overshoot and settling time; the flight log has the full curve.

Run it:
    python3 15_step_response.py --preview   # no drone: plot the path
    python3 15_step_response.py --sim       # PX4 simulator
    python3 15_step_response.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

samples = []
with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.goto(0, -0.25)
    drone.hover(3)
    t0 = drone.time()
    drone.goto(0, 0.25, speed=0.5)
    while drone.time() - t0 < 8:
        samples.append((drone.time() - t0, drone.position.y))
        drone.hover(0.05)
    drone.return_home()
    drone.land()

target = 0.25
peak = max(y for _, y in samples)
settled = None
for t, y in reversed(samples):          # last moment it was more than 3 cm off
    if abs(y - target) >= 0.03:
        break
    settled = t
print(f"Overshoot: {max(0.0, peak - target) * 100:.1f} cm")
print(f"Settled within 3 cm after: {settled:.1f} s" if settled is not None
      else "Did not settle within 3 cm")
