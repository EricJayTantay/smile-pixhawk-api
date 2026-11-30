"""smile_pixhawk: simple, safe drone flights for beginners (PX4 + MAVSDK + mocap).

    from smile_pixhawk import Drone

    with Drone.connect() as drone:
        drone.takeoff(height=1.0)
        drone.circle(radius=0.5)
        drone.land()
"""

from .config import SafetyConfig, ft
from .drone import Battery, Drone, Position
from .errors import (BoxBreach, FlightAborted, FlightTimeLimit, FlightTimeout, SmilePixhawkError,
                     LinkLost, LowBattery, MocapLost, OutsideBoxError, PilotTookOver,
                     PreflightError)
from .preview import choose_port, preview

__version__ = "0.1.0"

__all__ = [
    "Drone", "SafetyConfig", "ft", "preview", "choose_port", "Position", "Battery",
    "SmilePixhawkError", "LinkLost", "PreflightError", "OutsideBoxError", "FlightTimeout",
    "FlightAborted", "MocapLost", "BoxBreach", "LowBattery", "FlightTimeLimit", "PilotTookOver",
]
