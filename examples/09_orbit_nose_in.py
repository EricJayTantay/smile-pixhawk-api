"""Orbit while facing the center.

Like a camera drone filming something in the middle of the room.

Run it:
    python3 09_orbit_nose_in.py --preview   # no drone: plot the path
    python3 09_orbit_nose_in.py --sim       # PX4 simulator
    python3 09_orbit_nose_in.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)
    drone.circle(radius=0.5, face_center=True, speed=0.2)
    drone.face(0)
    drone.land()
