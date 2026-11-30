"""Errors with plain-word messages that say what to do next.

Any of these raised inside a `with Drone.connect() as drone:` block makes
the drone land before the error is shown.
"""


class SmilePixhawkError(Exception):
    """Base class for every smile_pixhawk error."""


class LinkLost(SmilePixhawkError):
    """Could not reach PX4, or the connection dropped."""


class PreflightError(SmilePixhawkError):
    """A check before arming failed, so the drone did not take off."""


class OutsideBoxError(SmilePixhawkError):
    """A requested position is outside the safe box. Nothing moved."""


class FlightTimeout(SmilePixhawkError):
    """The drone did not reach its target in time."""


class FlightAborted(SmilePixhawkError):
    """A safety watchdog stopped the flight."""


class MocapLost(FlightAborted):
    """Position updates stopped arriving (mocap or bridge down)."""


class BoxBreach(FlightAborted):
    """The measured position left the safe area."""


class LowBattery(FlightAborted):
    """Battery voltage too low to fly."""


class FlightTimeLimit(FlightAborted):
    """The flight ran longer than the configured limit."""


class PilotTookOver(FlightAborted):
    """PX4 left Offboard mode (RC pilot or a PX4 failsafe). smile_pixhawk stops commanding."""
