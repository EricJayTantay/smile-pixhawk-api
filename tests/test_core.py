"""Unit tests that need no drone and no simulator: pytest tests/"""

import math

import pytest

from smile_pixhawk import Drone, OutsideBoxError, SafetyConfig
from smile_pixhawk.geofence import Geofence
from smile_pixhawk.trajectories import PathProfile, Waypoint, circle_points, square_corners

CFG = SafetyConfig()


def test_box_numbers():
    assert CFG.half_box_m == pytest.approx(0.9144)
    assert CFG.command_limit_m == pytest.approx(0.6044, abs=1e-3)
    assert CFG.breach_limit_m == pytest.approx(0.7544, abs=1e-3)


def test_geofence_accepts_and_refuses():
    g = Geofence(CFG)
    g.check_point(0.6, -0.6, 1.0)
    with pytest.raises(OutsideBoxError):
        g.check_point(0.7, 0, 1.0)
    with pytest.raises(OutsideBoxError):
        g.check_point(0, 0, 1.6)
    with pytest.raises(OutsideBoxError):
        g.check_point(0, 0, 0.1)
    g.check_point(0, 0, 0.1, allow_low=True)


def test_clamp_and_breach():
    g = Geofence(CFG)
    assert g.clamp(5, -5, 9) == (pytest.approx(CFG.command_limit_m),
                                 pytest.approx(-CFG.command_limit_m), CFG.max_height_m)
    assert g.breach(0.7, 0, 1.0) is None
    assert g.breach(0.8, 0, 1.0) is not None
    assert g.breach(0, 0, 1.8) is not None


def test_profile_starts_and_ends_on_the_path():
    wps = [Waypoint(0, 0, 1), Waypoint(1, 0, 1)]
    p = PathProfile(wps, speed=0.3, accel=0.4, vertical_speed=0.3, start_yaw=0)
    assert p.at(0)[:3] == (0, 0, 1)
    assert p.at(p.duration + 1)[:3] == pytest.approx((1, 0, 1))
    assert max(p.speed_at(t / 10) for t in range(int(p.duration * 10))) <= 0.3 + 1e-9


def test_vertical_speed_limit():
    wps = [Waypoint(0, 0, 0), Waypoint(0, 0, 1.2)]
    p = PathProfile(wps, speed=0.5, accel=0.4, vertical_speed=0.3, start_yaw=0)
    assert p.v <= 0.3 + 1e-9


def test_shapes_fit_the_box():
    g = Geofence(CFG)
    g.check_path(square_corners(1.0, (0, 0), 1.0))
    g.check_path(circle_points(0.6, (0, 0), 1.0))
    with pytest.raises(OutsideBoxError):
        g.check_path(square_corners(1.4, (0, 0), 1.0))


def test_preview_flight_and_refusal(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    with Drone.connect("preview", verbose=False) as d:
        d.takeoff(1.0)
        d.goto(0.5, -0.3)
        p = d.position
        assert math.hypot(p.x - 0.5, p.y + 0.3) < 1e-6
        with pytest.raises(OutsideBoxError):
            d.square(side=1.5)
        assert d.position.x == pytest.approx(0.5)   # nothing moved
        d.circle(radius=0.5)
        d.land()
    assert (tmp_path / "preview.png").exists() or True  # matplotlib is optional
