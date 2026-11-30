"""Shape generators and a smooth path follower.

Every shape is a list of Waypoints in smile_pixhawk coordinates (meters from the
takeoff spot, height positive up, yaw in degrees in the PX4 local frame or
None to keep the current heading). PathProfile turns a list of waypoints
into a timed path that speeds up and slows down smoothly.
"""

import math
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class Waypoint:
    x: float
    y: float
    h: float
    yaw: Optional[float] = None


def wrap_deg(a):
    """Wrap an angle to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


# --------------------------------------------------------------------------
# Shapes. "Clockwise" is as seen from above, with +x toward the top of the
# picture and +y to the right (the PX4 local frame: x north, y east).
# --------------------------------------------------------------------------

def square_corners(side, center, h, clockwise=True):
    cx, cy = center
    s = side / 2.0
    corners = [(cx + s, cy - s), (cx + s, cy + s), (cx - s, cy + s), (cx - s, cy - s)]
    if not clockwise:
        corners = [corners[0]] + corners[:0:-1]
    return [Waypoint(x, y, h) for x, y in corners]


def polygon_corners(sides, radius, center, h, clockwise=True, start_angle_deg=0.0):
    if sides < 3:
        raise ValueError("A polygon needs at least 3 sides.")
    cx, cy = center
    sign = 1 if clockwise else -1
    pts = []
    for i in range(sides):
        a = math.radians(start_angle_deg) + sign * 2 * math.pi * i / sides
        pts.append(Waypoint(cx + radius * math.cos(a), cy + radius * math.sin(a), h))
    return pts


def circle_points(radius, center, h, laps=1, clockwise=True, start_angle_rad=math.pi,
                  face_center=False, points_per_lap=72, h_end=None):
    """Dense points around a circle (or a helix, if h_end differs from h)."""
    cx, cy = center
    sign = 1 if clockwise else -1
    n = max(8, int(points_per_lap * laps))
    h_end = h if h_end is None else h_end
    pts = []
    for i in range(n + 1):
        f = i / n
        a = start_angle_rad + sign * 2 * math.pi * laps * f
        x = cx + radius * math.cos(a)
        y = cy + radius * math.sin(a)
        yaw = math.degrees(math.atan2(cy - y, cx - x)) if face_center else None
        pts.append(Waypoint(x, y, h + (h_end - h) * f, yaw))
    return pts


def figure_eight_points(size, center, h, laps=1, points_per_lap=120):
    """Lemniscate through the center: size long in x, size/2 wide in y."""
    cx, cy = center
    n = max(16, int(points_per_lap * laps))
    pts = []
    for i in range(n + 1):
        t = 2 * math.pi * laps * i / n
        pts.append(Waypoint(cx + size / 2 * math.sin(t), cy + size / 4 * math.sin(2 * t), h))
    return pts


# --------------------------------------------------------------------------
# Timed path with a trapezoidal speed profile along the path length.
# --------------------------------------------------------------------------

class PathProfile:
    def __init__(self, waypoints: List[Waypoint], speed, accel, vertical_speed, start_yaw):
        if len(waypoints) < 2:
            waypoints = list(waypoints) * 2
        self.wps = waypoints
        self.cum = [0.0]
        dz_total = 0.0
        for a, b in zip(waypoints, waypoints[1:]):
            d = math.dist((a.x, a.y, a.h), (b.x, b.y, b.h))
            self.cum.append(self.cum[-1] + d)
            dz_total += abs(b.h - a.h)
        self.length = self.cum[-1]

        # Fill in yaw: None means "keep the previous heading".
        yaw = start_yaw
        self.yaws = []
        for w in waypoints:
            if w.yaw is not None:
                yaw = w.yaw
            self.yaws.append(yaw)

        v = speed
        if dz_total > 1e-6:
            # Keep the climb/descent rate under vertical_speed.
            v = min(v, vertical_speed * self.length / dz_total)
        self.v = max(v, 1e-3)
        self.a = accel
        if self.length < 1e-6:
            self.t_acc = self.t_cruise = 0.0
        else:
            t_acc = self.v / self.a
            d_acc = 0.5 * self.a * t_acc ** 2
            if 2 * d_acc > self.length:  # never reaches full speed
                t_acc = math.sqrt(self.length / self.a)
                self.v = self.a * t_acc
                d_acc = self.length / 2
            self.t_acc = t_acc
            self.t_cruise = (self.length - 2 * d_acc) / self.v
        self.duration = 2 * self.t_acc + self.t_cruise

        # Yaw-only changes (same position) still need time to turn.
        self.yaw_change = sum(abs(wrap_deg(b - a)) for a, b in zip(self.yaws, self.yaws[1:])
                              if a is not None and b is not None)

    def distance_at(self, t):
        if t <= 0:
            return 0.0
        if t >= self.duration:
            return self.length
        a, v, ta, tc = self.a, self.v, self.t_acc, self.t_cruise
        if t < ta:
            return 0.5 * a * t * t
        d_acc = 0.5 * a * ta * ta
        if t < ta + tc:
            return d_acc + v * (t - ta)
        td = t - ta - tc
        return d_acc + v * tc + v * td - 0.5 * a * td * td

    def speed_at(self, t):
        if t <= 0 or t >= self.duration:
            return 0.0
        a, v, ta, tc = self.a, self.v, self.t_acc, self.t_cruise
        if t < ta:
            return a * t
        if t < ta + tc:
            return v
        return max(0.0, v - a * (t - ta - tc))

    def velocity_at(self, t):
        """Feed-forward velocity (vx, vy, vh) along the path at time t."""
        sp = self.speed_at(t)
        if sp == 0.0:
            return 0.0, 0.0, 0.0
        s = self.distance_at(t)
        i = 1
        while i < len(self.cum) - 1 and self.cum[i] < s:
            i += 1
        a, b = self.wps[i - 1], self.wps[i]
        seg = self.cum[i] - self.cum[i - 1]
        if seg < 1e-9:
            return 0.0, 0.0, 0.0
        return (sp * (b.x - a.x) / seg, sp * (b.y - a.y) / seg, sp * (b.h - a.h) / seg)

    def at(self, t):
        """Return (x, y, h, yaw) at time t seconds into the path."""
        s = self.distance_at(t)
        i = 1
        while i < len(self.cum) - 1 and self.cum[i] < s:
            i += 1
        a, b = self.wps[i - 1], self.wps[i]
        seg = self.cum[i] - self.cum[i - 1]
        f = 0.0 if seg < 1e-9 else (s - self.cum[i - 1]) / seg
        f = max(0.0, min(1.0, f))
        ya, yb = self.yaws[i - 1], self.yaws[i]
        if ya is None or yb is None:
            yaw = yb if yb is not None else ya
        else:
            yaw = wrap_deg(ya + wrap_deg(yb - ya) * f)
        return (a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.h + (b.h - a.h) * f, yaw)

    @property
    def end(self):
        w = self.wps[-1]
        return w.x, w.y, w.h, self.yaws[-1]
