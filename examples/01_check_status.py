"""Check the drone without flying.

Connects, runs the preflight checklist and prints position and battery.
Props can stay off: nothing is armed.

Run it:
    python3 01_check_status.py --preview   # no drone: plot the path
    python3 01_check_status.py --sim       # PX4 simulator
    python3 01_check_status.py             # the real drone (Pixhawk on USB)
"""

from smile_pixhawk import Drone, choose_port

drone = Drone.connect(choose_port())
try:
    drone.status()
    drone.preflight_check()
finally:
    drone.close()
