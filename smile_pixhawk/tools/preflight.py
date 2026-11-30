"""Run the smile_pixhawk preflight checklist without flying.

    smile-pixhawk-preflight            # Pixhawk on USB
    smile-pixhawk-preflight --sim      # PX4 SITL

Prints each check with OK / WARN / FAIL and what to fix, then exits.
Nothing is armed.
"""

import sys

from smile_pixhawk import Drone, choose_port


def main():
    drone = Drone.connect(choose_port())
    try:
        ok = drone.preflight_check(verbose=True)
        drone.status()
    finally:
        drone.close()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
