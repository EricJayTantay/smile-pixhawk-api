"""Keeps every setpoint inside the safe box.

Coordinates here are smile_pixhawk coordinates: meters from the takeoff spot,
x and y along the mocap room axes, height positive up.
"""

from .errors import OutsideBoxError

EPS = 1e-6


class Geofence:
    def __init__(self, config):
        self.cfg = config

    @property
    def limit(self):
        return self.cfg.command_limit_m

    def check_point(self, x, y, h, allow_low=False, what="That point"):
        """Raise OutsideBoxError with a helpful message if the point is not allowed."""
        lim = self.limit
        problems = []
        if abs(x) > lim + EPS:
            problems.append(f"x = {x:+.2f} m is past the +/-{lim:.2f} m limit")
        if abs(y) > lim + EPS:
            problems.append(f"y = {y:+.2f} m is past the +/-{lim:.2f} m limit")
        low = 0.0 if allow_low else self.cfg.min_height_m
        if h < low - EPS:
            problems.append(f"height {h:.2f} m is below the {low:.2f} m minimum")
        if h > self.cfg.max_height_m + EPS:
            problems.append(f"height {h:.2f} m is above the {self.cfg.max_height_m:.2f} m maximum")
        if problems:
            raise OutsideBoxError(
                f"{what} is outside the safe box: " + "; ".join(problems) +
                ". Nothing moved. The 6 ft square leaves room for the drone's own size, "
                f"so keep x and y between -{lim:.2f} and +{lim:.2f} m.")

    def check_path(self, points, allow_low=False, what="This path"):
        for i, p in enumerate(points):
            self.check_point(p.x, p.y, p.h, allow_low=allow_low,
                             what=f"{what} (point {i + 1} of {len(points)})")

    def clamp(self, x, y, h, allow_low=False):
        """Last line of defense: force a setpoint inside the box."""
        lim = self.limit
        low = 0.0 if allow_low else self.cfg.min_height_m
        cx = max(-lim, min(lim, x))
        cy = max(-lim, min(lim, y))
        ch = max(low, min(self.cfg.max_height_m, h))
        return cx, cy, ch

    def breach(self, x, y, h):
        """Return a message if the MEASURED position is unsafe, else None."""
        lim = self.cfg.breach_limit_m
        if abs(x) > lim or abs(y) > lim:
            return (f"drone measured at x = {x:+.2f}, y = {y:+.2f} m, past the "
                    f"+/-{lim:.2f} m breach limit (frame touching the 6 ft line)")
        if h > self.cfg.breach_height_m:
            return f"drone measured at {h:.2f} m height, above the {self.cfg.breach_height_m:.2f} m limit"
        return None
