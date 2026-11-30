"""The student-facing Drone class.

    from smile_pixhawk import Drone

    with Drone.connect() as drone:   # lands automatically on any error or Ctrl+C
        drone.takeoff(height=1.0)
        drone.square(side=1.0)
        drone.land()

Coordinates are meters from the takeoff spot. x and y follow the mocap room
axes (PX4's local frame: x north, y east); height is positive up. Every call
blocks until the move is finished.
"""

import csv
import datetime
import math
import os
import time
from collections import namedtuple

from .config import SafetyConfig
from .errors import (BoxBreach, FlightAborted, FlightTimeLimit, FlightTimeout, SmilePixhawkError,
                     LinkLost, LowBattery, MocapLost, PilotTookOver, PreflightError)
from .geofence import Geofence
from .trajectories import (PathProfile, Waypoint, circle_points, figure_eight_points,
                           polygon_corners, square_corners, wrap_deg)

Position = namedtuple("Position", "x y height")
Battery = namedtuple("Battery", "voltage percent")

TICK = 0.05  # 20 Hz setpoint updates


class Drone:
    # ------------------------------------------------------------------
    # Connecting
    # ------------------------------------------------------------------
    def __init__(self, link, config, sim=False, verbose=True):
        self.link = link
        self.cfg = config
        self.sim = sim
        self.verbose = verbose
        self.fence = Geofence(config)
        self.origin = None          # (north, east, down, yaw) at takeoff
        self.flying = False
        self._sp = (0.0, 0.0, 0.0)  # current setpoint, smile_pixhawk coordinates
        self._yaw_sp = 0.0          # current heading setpoint, PX4 local frame degrees
        self._abort = None
        self._hands_off = False     # PX4 or the pilot is in control; smile_pixhawk stops commanding
        self._expect_mode_change = False
        self._offboard_seen = False
        self._armed_seen = False
        self._takeoff_time = None
        self._in_context = False
        self.log_path = None

    @classmethod
    def connect(cls, port="usb", config=None, sim=None, verbose=True, server_port=50051):
        """Connect to PX4.

        port: "usb" (Pixhawk USB on the Pi, the default), "sim" (PX4 SITL on this
              computer), "preview" (no drone, plot the path), a device like
              "/dev/ttyACM1", or any MAVSDK address such as "udpin://0.0.0.0:14540".
        config: a SafetyConfig; defaults to SafetyConfig() for the real drone and
              SafetyConfig.for_sim() for "sim".
        """
        if port == "preview":
            from .preview import FakeLink
            cfg = config or SafetyConfig.for_sim()
            print("Preview mode: no drone, the path is plotted at the end.")
            return cls(FakeLink(cfg), cfg, sim=True, verbose=verbose)
        from .link import Link, resolve_address
        address = resolve_address(port)
        if sim is None:
            sim = port == "sim"
        cfg = config or (SafetyConfig.for_sim() if sim else SafetyConfig())
        print(f"Connecting to PX4 on {address} ...")
        link = Link(address, cfg, server_port=server_port, verbose=verbose)
        link.connect()
        drone = cls(link, cfg, sim=sim, verbose=verbose)
        drone._wait_for_telemetry(6)
        print("Connected." + (" (simulation)" if sim else ""))
        print("  " + cfg.summary())
        if link.state.n is None:
            print("  Warning: no position from PX4 yet. Is the mocap bridge running?")
        return drone

    def _wait_for_telemetry(self, timeout):
        """Give the telemetry streams a moment to start after connecting."""
        s = self.link.state
        t_end = time.monotonic() + timeout
        time.sleep(1.0)
        while time.monotonic() < t_end and (
                s.n is None or s.health is None or s.flight_mode is None
                or s.position_rate() < self.cfg.min_position_rate_hz):
            time.sleep(0.1)

    def __enter__(self):
        self._in_context = True
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            if self.flying:
                if exc_type is KeyboardInterrupt:
                    print("\n!! Ctrl+C: landing now. Press Ctrl+C again to switch PX4 "
                          "straight to Land mode.")
                elif exc_type is not None:
                    print(f"\n!! {exc_type.__name__}: {exc}\n!! Landing now.")
                try:
                    self.land()
                except KeyboardInterrupt:
                    print("\n!! Second Ctrl+C: switching PX4 to Land mode.")
                    self.emergency_land()
                    self._wait_disarmed(60)
                except Exception as e:  # landing itself failed: let PX4 do it
                    print(f"\n!! Landing problem ({e}). Switching PX4 to Land mode.")
                    self.emergency_land()
                    self._wait_disarmed(60)
        finally:
            self.close()
        if exc_type is KeyboardInterrupt:
            print("Stopped with Ctrl+C.")
            return True  # no scary traceback for a deliberate stop
        return False

    def close(self):
        self.flying = False
        self.link.close()

    # ------------------------------------------------------------------
    # Reading state
    # ------------------------------------------------------------------
    def _ned_to_local(self, n, e, d):
        if self.origin is None:
            return n, e, -d
        on, oe, od, _ = self.origin
        return n - on, e - oe, od - d

    def _local_to_ned(self, x, y, h):
        on, oe, od, _ = self.origin
        return on + x, oe + y, od - h

    @property
    def position(self):
        """Position(x, y, height) in meters from the takeoff spot (None if unknown)."""
        s = self.link.state
        if s.n is None:
            return None
        x, y, h = self._ned_to_local(s.n, s.e, s.d)
        return Position(round(x, 3), round(y, 3), round(h, 3))

    @property
    def heading(self):
        """Degrees, 0 = the heading at takeoff, positive = turned right (clockwise)."""
        ref = self.origin[3] if self.origin else 0.0
        return round(wrap_deg(self.link.state.yaw - ref), 1)

    @property
    def battery(self):
        s = self.link.state
        v = s.voltage_median() or s.raw_voltage
        return Battery(None if v is None else round(v, 2),
                       None if s.battery_percent is None else round(s.battery_percent))

    def time(self):
        """Seconds on the drone's clock (also correct in --preview, where time is simulated)."""
        return self.link.now()

    @property
    def is_flying(self):
        return self.flying

    def status(self):
        p, b, s = self.position, self.battery, self.link.state
        mode = getattr(s.flight_mode, "name", s.flight_mode)
        pos = "unknown" if p is None else f"x={p.x:+.2f} y={p.y:+.2f} height={p.height:.2f} m"
        print(f"position {pos} | heading {self.heading:+.0f} deg | battery {b.voltage} V | "
              f"mode {mode} | {'ARMED' if s.armed else 'disarmed'}")

    # ------------------------------------------------------------------
    # Preflight
    # ------------------------------------------------------------------
    def preflight_check(self, verbose=True):
        """Check everything needed for a safe takeoff. Returns True if all pass."""
        if self.link.is_preview:
            return True
        s, cfg = self.link.state, self.cfg
        self._wait_for_telemetry(5)
        results = []  # (passed, warn_only, name, detail)

        def add(ok, name, detail="", warn=False):
            results.append((ok, warn, name, detail))

        add(s.connected, "Connected to PX4")
        health = s.health
        add(bool(health and health.is_local_position_ok), "Position estimate valid (xy_valid)",
            "" if health and health.is_local_position_ok else
            "PX4 has no valid local position. Start VRPN and the mocap bridge.")
        rate = s.position_rate()
        add(rate >= cfg.min_position_rate_hz, "Position updates arriving",
            f"{rate:.0f} Hz (need {cfg.min_position_rate_hz:.0f})")

        time.sleep(1.5)  # watch the drone sit still
        now = time.monotonic()
        recent = [(n, e, d) for t, n, e, d in list(s.pos_history) if now - t <= 1.5]
        if recent:
            spread = max(math.dist(recent[0], p) for p in recent)
            add(spread < cfg.still_tolerance_m, "Drone sitting still",
                f"moved {spread * 100:.1f} cm in 1.5 s (max {cfg.still_tolerance_m * 100:.0f})")
        else:
            add(False, "Drone sitting still", "no position data")
        if s.n is not None:
            off = math.hypot(s.n, s.e)
            add(off <= cfg.takeoff_spot_tolerance_m, "On the takeoff mark",
                f"{off:.2f} m from the mocap origin (max {cfg.takeoff_spot_tolerance_m:.2f})")
        add(not s.in_air, "On the ground")
        add(not s.armed, "Not already armed")
        mode = getattr(s.flight_mode, "name", str(s.flight_mode))
        add(mode != "OFFBOARD", "No other program in control",
            "" if mode != "OFFBOARD" else
            "PX4 is already in Offboard. Make sure no ROS offboard node is running.", warn=True)
        # PX4's "armable" flag is for the CURRENT mode (often Hold, which needs GPS).
        # smile_pixhawk arms in Offboard, so this is only a warning; a real refusal is reported
        # with PX4's reason when takeoff() tries to arm.
        add(bool(health and health.is_armable), "PX4 armable in its current mode",
            "" if health and health.is_armable else "not in this mode; Offboard may still work",
            warn=True)
        if cfg.battery_checks:
            v = s.voltage_median()
            add(v is not None and v >= cfg.min_rest_voltage, "Battery charged",
                "no plausible voltage readings" if v is None else
                f"{v:.2f} V (need {cfg.min_rest_voltage:.1f})")
        if cfg.check_params:
            for name, limit, why in (("MPC_XY_VEL_MAX", 2.0, "set 1.0 m/s for indoor flight"),
                                     ("COM_OF_LOSS_T", 1.0, "set 0.5-1.0 s"),
                                     ("EKF2_EVP_NOISE", 0.05, "set about 0.02 for mocap")):
                val = self.link.call(self.link.get_param(name), 10)
                if val is not None:
                    add(val <= limit, f"{name} = {val:g}", "" if val <= limit else why, warn=True)
            val = self.link.call(self.link.get_param("COM_POSCTL_NAVL"), 10)
            if val is not None:
                add(val == 1, f"COM_POSCTL_NAVL = {val:g}", "" if val == 1 else
                    "set 1 so PX4 lands (not drifts in Altitude mode) if mocap is lost", warn=True)

        passed = all(ok for ok, warn, _, _ in results if not warn)
        if verbose:
            print("Preflight check:")
            for ok, warn, name, detail in results:
                mark = "OK  " if ok else ("WARN" if warn else "FAIL")
                print(f"  [{mark}] {name}" + (f": {detail}" if detail else ""))
            print("  -> ready to fly" if passed else "  -> NOT ready: fix the FAIL lines")
        return passed

    # ------------------------------------------------------------------
    # Internal motion helpers (coroutines run on the MAVSDK thread)
    # ------------------------------------------------------------------
    def _say(self, msg):
        if self.verbose:
            print(msg)

    def _check_abort(self):
        if self._abort is not None:
            raise self._abort

    def _require_flying(self, what):
        self._check_abort()
        if not self.flying:
            raise SmilePixhawkError(f"Call takeoff() before {what}().")

    def _speed(self, speed):
        if speed is None:
            return self.cfg.default_speed
        if speed <= 0:
            raise ValueError("speed must be greater than 0")
        if speed > self.cfg.max_speed:
            self._say(f"  (speed {speed} m/s capped to {self.cfg.max_speed} m/s)")
            return self.cfg.max_speed
        return speed

    async def _send(self, x, y, h, yaw=None, allow_low=False, vel=(0.0, 0.0, 0.0)):
        cx, cy, ch = self.fence.clamp(x, y, h, allow_low=allow_low)
        if (cx, cy, ch) != (x, y, h):
            vel = (0.0, 0.0, 0.0)  # clamped: don't push further out
        self._sp = (cx, cy, ch)
        if yaw is not None:
            self._yaw_sp = yaw
        n, e, d = self._local_to_ned(cx, cy, ch)
        await self.link.set_setpoint(n, e, d, self._yaw_sp, vel[0], vel[1], -vel[2])

    async def _run_path(self, wps, speed, allow_low=False, arrive=True, check_abort=True):
        prof = PathProfile(wps, speed, self.cfg.max_accel, self.cfg.vertical_speed, self._yaw_sp)
        t0 = self.link.now()
        while True:
            if check_abort:
                self._check_abort()
            t = self.link.now() - t0
            x, y, h, yaw = prof.at(t)
            await self._send(x, y, h, yaw, allow_low, prof.velocity_at(t))
            if t >= prof.duration:
                break
            await self.link.sleep(TICK)
        if arrive:
            await self._wait_arrival(prof.end[:3], 5.0 + prof.duration, check_abort)

    async def _wait_arrival(self, target, timeout, check_abort=True):
        t0 = self.link.now()
        while True:
            if check_abort:
                self._check_abort()
            p = self.position
            if p is not None:
                dist = math.dist((p.x, p.y, p.height), target)
                if dist <= self.cfg.arrival_tolerance_m:
                    return
                if self.link.now() - t0 > timeout:
                    raise FlightTimeout(
                        f"Did not reach x={target[0]:+.2f} y={target[1]:+.2f} "
                        f"height={target[2]:.2f} within {timeout:.0f} s (still {dist:.2f} m away).")
            await self.link.sleep(TICK)

    async def _turn_to(self, yaw_abs):
        start = self._yaw_sp
        delta = wrap_deg(yaw_abs - start)
        duration = abs(delta) / self.cfg.yaw_rate_deg_s
        t0 = self.link.now()
        while True:
            self._check_abort()
            t = self.link.now() - t0
            f = 1.0 if duration == 0 else min(1.0, t / duration)
            await self._send(*self._sp, yaw=wrap_deg(start + delta * f))
            if f >= 1.0:
                break
            await self.link.sleep(TICK)
        t1 = self.link.now()
        while abs(wrap_deg(self.link.state.yaw - yaw_abs)) > 5 and self.link.now() - t1 < 5:
            self._check_abort()
            await self.link.sleep(TICK)

    async def _hold(self, seconds):
        t0 = self.link.now()
        while self.link.now() - t0 < seconds:
            self._check_abort()
            await self._send(*self._sp)
            await self.link.sleep(TICK)

    def _fly(self, wps, speed, allow_low=False, arrive=True):
        prof = PathProfile(wps, speed, self.cfg.max_accel, self.cfg.vertical_speed, self._yaw_sp)
        self.link.call(self._run_path(wps, speed, allow_low, arrive),
                       timeout=2 * prof.duration + 20)
        if self.link.is_preview:
            self.link.mark()

    def _pause(self, seconds):
        if seconds > 0:
            self.link.call(self._hold(seconds), timeout=seconds + 10)

    def _here(self):
        return Waypoint(*self._sp)

    # ------------------------------------------------------------------
    # Safety monitor and logger (background coroutines)
    # ------------------------------------------------------------------
    async def _trip(self, exc, land=True):
        if self._abort is not None:
            return
        self._abort = exc
        print(f"\n!! SAFETY STOP: {exc}")
        self._hands_off = True
        if land:
            self._expect_mode_change = True
            try:
                await self.link.land_mode()
                print("!! PX4 is landing the drone.")
            except Exception as e:
                print(f"!! Could not switch PX4 to Land ({e}). Use the RC kill switch if needed.")

    async def _monitor(self):
        s, cfg = self.link.state, self.cfg
        mode_name = lambda: getattr(s.flight_mode, "name", str(s.flight_mode))  # noqa: E731
        while self.flying:
            await self.link.sleep(0.1)
            if s.armed:
                self._armed_seen = True
            if mode_name() == "OFFBOARD":
                self._offboard_seen = True
            if self._armed_seen and not s.armed:
                if self._abort is None and not self._expect_mode_change:
                    await self._trip(FlightAborted("PX4 disarmed the drone."), land=False)
                self.flying = False
                break
            if self._hands_off:
                continue
            # PX4 forwards other programs' heartbeats (QGC, ...), so MAVSDK's "connected"
            # flag can drop when THEY go away. Judge the link by PX4's own data instead.
            if s.link_age() > 1.0:
                await self._trip(LinkLost("Lost the MAVLink connection to PX4. Trying to "
                                          "switch PX4 to Land; if that fails, PX4's "
                                          "offboard-loss failsafe takes over."))
                continue
            if s.health is not None and not s.health.is_local_position_ok:
                await self._trip(MocapLost("PX4 says its position estimate is no longer valid. "
                                           "Mocap, VRPN or the bridge may have stopped."))
                continue
            age = s.position_age()
            if age > cfg.position_timeout_s:
                await self._trip(MocapLost(f"No position update for {age:.1f} s. Mocap, VRPN "
                                           "or the bridge may have stopped."))
                continue
            p = self.position
            if p is not None:
                msg = self.fence.breach(p.x, p.y, p.height)
                if msg:
                    await self._trip(BoxBreach(msg))
                    continue
            if (self._offboard_seen and not self._expect_mode_change
                    and mode_name() != "OFFBOARD"):
                await self._trip(PilotTookOver(
                    f"PX4 switched to {mode_name()} mode (RC pilot or a PX4 failsafe; see the "
                    "[PX4] messages). smile_pixhawk has stopped sending commands."), land=False)
                continue
            if cfg.battery_checks:
                now = time.monotonic()
                window = [v for t, v in s.voltages if now - t <= cfg.land_voltage_hold_s]
                if len(window) >= 3 and max(window) < cfg.land_voltage:
                    await self._trip(LowBattery(f"Battery at {max(window):.2f} V for "
                                                f"{cfg.land_voltage_hold_s:.0f} s (limit "
                                                f"{cfg.land_voltage:.1f} V)."))
                    continue
            if self._takeoff_time and time.monotonic() - self._takeoff_time > cfg.max_flight_time_s:
                await self._trip(FlightTimeLimit(f"Flight time limit of "
                                                 f"{cfg.max_flight_time_s:.0f} s reached."))

    async def _logger(self, path):
        s = self.link.state
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "mode", "armed", "sp_x", "sp_y", "sp_height", "sp_yaw_deg",
                        "x", "y", "height", "heading_deg", "battery_v"])
            t0 = time.monotonic()
            while self.flying:
                p = self.position
                w.writerow([f"{time.monotonic() - t0:.2f}",
                            getattr(s.flight_mode, "name", s.flight_mode), int(bool(s.armed)),
                            *(f"{v:.3f}" for v in self._sp), f"{self._yaw_sp:.1f}",
                            *((f"{v:.3f}" for v in p) if p else ("", "", "")),
                            f"{self.heading:.1f}", s.raw_voltage])
                f.flush()
                await self.link.sleep(TICK)

    def _start_background(self):
        if self.link.is_preview:
            return
        os.makedirs(self.cfg.log_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(self.cfg.log_dir, f"flight_{stamp}.csv")
        self.link.start_task(self._monitor())
        self.link.start_task(self._logger(self.log_path))
        latest = os.path.join(self.cfg.log_dir, "latest.csv")
        try:
            if os.path.lexists(latest):
                os.remove(latest)
            os.symlink(os.path.basename(self.log_path), latest)
        except OSError:
            pass

    def _wait_disarmed(self, timeout):
        s = self.link.state
        t0 = time.monotonic()
        ground_since = None
        while s.armed and time.monotonic() - t0 < timeout:
            on_ground = getattr(s.landed_state, "name", "") == "ON_GROUND" or not s.in_air
            ground_since = (ground_since or time.monotonic()) if on_ground else None
            if ground_since and time.monotonic() - ground_since > 5:
                try:
                    self.link.call(self.link.disarm(), 5)
                except Exception:
                    pass
            time.sleep(0.1)
        self.flying = False
        if s.armed:
            print("!! Still armed after waiting. Disarm with the RC switch or QGC.")
        else:
            print("Landed and disarmed." + (f" Log: {self.log_path}" if self.log_path else ""))

    # ------------------------------------------------------------------
    # Flying
    # ------------------------------------------------------------------
    def takeoff(self, height=1.0, speed=None):
        """Check everything, arm, and climb straight up to `height` meters."""
        if self.flying:
            self._say("Already flying.")
            return
        if not self._in_context:
            print("Note: use `with Drone.connect() as drone:` so the drone lands by itself "
                  "if your script stops with an error.")
        self.fence.check_point(0, 0, height, what=f"takeoff(height={height})")
        if not self.preflight_check(verbose=self.verbose):
            raise PreflightError("Preflight check failed (see the FAIL lines above). "
                                 "The drone did not arm.")
        s = self.link.state
        self.origin = (s.n, s.e, s.d, s.yaw)
        self._sp = (0.0, 0.0, 0.0)
        self._yaw_sp = s.yaw
        self._abort = None
        self._hands_off = self._expect_mode_change = False
        self._offboard_seen = self._armed_seen = False
        vz = min(self._speed(speed), self.cfg.vertical_speed)
        self._say(f"Taking off to {height:.2f} m ...")
        self.link.call(self._start_offboard_and_arm(), timeout=20)
        self.flying = True
        self._takeoff_time = time.monotonic()
        self._start_background()
        self._fly([Waypoint(0, 0, 0), Waypoint(0, 0, height)], vz, allow_low=True)
        self._say(f"  hovering at {height:.2f} m")

    async def _start_offboard_and_arm(self):
        for _ in range(10):  # PX4 needs setpoints flowing before Offboard is accepted
            await self._send(0, 0, 0, allow_low=True)
            await self.link.sleep(TICK)
        try:
            try:
                await self.link.offboard_start()
                await self.link.arm()
            except Exception:
                # Some setups only accept Offboard once armed.
                await self.link.arm()
                await self.link.offboard_start()
        except Exception as e:
            said = "; ".join(t for _, _, t in list(self.link.state.status_texts)[-3:])
            raise PreflightError(f"PX4 refused to arm or enter Offboard ({e}). "
                                 f"PX4 said: {said or 'nothing'}") from None

    def hover(self, seconds=5):
        """Hold the current position for `seconds`."""
        self._require_flying("hover")
        self._say(f"Hovering for {seconds} s")
        self._pause(seconds)

    def goto(self, x, y, height=None, speed=None):
        """Fly in a straight line to (x, y) meters from the takeoff spot."""
        self._require_flying("goto")
        h = self._sp[2] if height is None else height
        self.fence.check_point(x, y, h, what=f"goto({x}, {y}, height={h})")
        sp = self._speed(speed)
        self._say(f"Going to x={x:+.2f} y={y:+.2f} height={h:.2f} at {sp:.2f} m/s")
        self._fly([self._here(), Waypoint(x, y, h)], sp)

    def move(self, forward=0.0, right=0.0, up=0.0, speed=None):
        """Move relative to where the drone is now and the way its nose points."""
        self._require_flying("move")
        psi = math.radians(self._yaw_sp)
        x0, y0, h0 = self._sp
        x = x0 + forward * math.cos(psi) - right * math.sin(psi)
        y = y0 + forward * math.sin(psi) + right * math.cos(psi)
        h = h0 + up
        self.fence.check_point(x, y, h, what=f"move(forward={forward}, right={right}, up={up})")
        self._say(f"Moving forward {forward:+.2f}, right {right:+.2f}, up {up:+.2f} m")
        self._fly([self._here(), Waypoint(x, y, h)], self._speed(speed))

    def turn(self, degrees):
        """Turn in place. Positive = clockwise (to the right)."""
        self._require_flying("turn")
        self._say(f"Turning {degrees:+.0f} deg")
        target = self._yaw_sp + degrees
        steps = max(1, int(abs(degrees) // 170) + 1)  # big turns go in pieces, so 360 works
        for i in range(1, steps + 1):
            yaw = wrap_deg(self._yaw_sp + degrees / steps) if i < steps else wrap_deg(target)
            self.link.call(self._turn_to(yaw), timeout=30)

    def face(self, heading):
        """Point the nose at `heading` degrees (0 = the takeoff heading)."""
        self._require_flying("face")
        ref = self.origin[3]
        self._say(f"Facing {heading:+.0f} deg")
        self.link.call(self._turn_to(wrap_deg(ref + heading)), timeout=30)

    def return_home(self, speed=None):
        """Fly back above the takeoff spot at the current height."""
        self._require_flying("return_home")
        self._say("Returning home")
        self.goto(0, 0, speed=speed)

    def land(self, speed=None):
        """Descend over the current spot, touch down and disarm."""
        if not self.flying:
            self._say("Not flying.")
            return
        if self._hands_off:
            print("PX4 is in control; waiting for it to land and disarm ...")
            self._wait_disarmed(60)
            return
        self._say("Landing ...")
        x, y, h = self._sp
        vz = min(self._speed(speed), self.cfg.vertical_speed)
        wps = [Waypoint(x, y, h), Waypoint(x, y, 0.10)]
        prof = PathProfile(wps, vz, self.cfg.max_accel, self.cfg.vertical_speed, self._yaw_sp)
        self.link.call(self._run_path(wps, vz, allow_low=True, arrive=False, check_abort=False),
                       timeout=prof.duration + 15)
        self._expect_mode_change = True
        self.link.call(self.link.land_mode(), timeout=10)
        self._wait_disarmed(30)

    # ---- shapes --------------------------------------------------------
    def _corner_tour(self, name, corners, laps, speed, pause):
        start = self._here()
        full = [start] + corners * laps + [corners[0], start]
        self.fence.check_path(full, what=name)
        sp = self._speed(speed)
        self._say(f"{name}: {len(corners)} corners x {laps} lap(s) at {sp:.2f} m/s")
        self._fly([start, corners[0]], sp)
        self._pause(pause)
        for lap in range(laps):
            for i in range(len(corners)):
                nxt = corners[(i + 1) % len(corners)]
                self._fly([self._here(), nxt], sp)
                self._pause(pause)
        self._fly([self._here(), start], sp)

    def square(self, side=1.0, center=(0, 0), laps=1, clockwise=True, speed=None, pause=1.0,
               height=None):
        """Fly a square, pausing at each corner, and come back to where it started."""
        self._require_flying("square")
        h = self._sp[2] if height is None else height
        self._corner_tour("Square", square_corners(side, center, h, clockwise), laps, speed, pause)

    def polygon(self, sides, radius=0.5, center=(0, 0), laps=1, clockwise=True, speed=None,
                pause=0.5, height=None):
        """Triangle (3), hexagon (6), ... with corners `radius` from the center."""
        self._require_flying("polygon")
        h = self._sp[2] if height is None else height
        self._corner_tour(f"{sides}-sided polygon",
                          polygon_corners(sides, radius, center, h, clockwise), laps, speed, pause)

    def follow_path(self, points, speed=None, pause=0.0):
        """Visit a list of (x, y) or (x, y, height) points in order."""
        self._require_flying("follow_path")
        h0 = self._sp[2]
        wps = [Waypoint(p[0], p[1], p[2] if len(p) > 2 else h0) for p in points]
        if not wps:
            return
        self.fence.check_path([self._here()] + wps, what="follow_path")
        sp = self._speed(speed)
        self._say(f"Following a path of {len(wps)} points at {sp:.2f} m/s")
        for i, w in enumerate(wps):
            self._fly([self._here(), w], sp)
            self._pause(pause)

    def _smooth_tour(self, name, pts, speed, face=False):
        start = self._here()
        self.fence.check_path([start] + pts, what=name)
        sp = self._speed(speed)
        self._say(f"{name} at {sp:.2f} m/s")
        first = pts[0]
        if face and first.yaw is not None:
            self.link.call(self._turn_to(first.yaw), timeout=30)
        self._fly([start, first], sp)
        self._fly(pts, sp)
        self._fly([self._here(), Waypoint(start.x, start.y, start.h)], sp)

    def circle(self, radius=0.5, center=(0, 0), laps=1, clockwise=True, speed=None,
               face_center=False, height=None):
        """Fly a smooth circle and come back to where it started."""
        self._require_flying("circle")
        if radius <= 0:
            raise ValueError("radius must be greater than 0")
        cx, cy = center
        x0, y0, h0 = self._sp
        h = h0 if height is None else height
        a0 = math.atan2(y0 - cy, x0 - cx) if math.hypot(x0 - cx, y0 - cy) > 0.05 else math.pi
        pts = circle_points(radius, center, h, laps, clockwise, a0, face_center)
        self._smooth_tour(f"Circle r={radius:.2f} m, {laps} lap(s)", pts, speed, face_center)

    def figure_eight(self, size=1.0, center=(0, 0), laps=1, speed=None, height=None):
        """Fly a figure eight, `size` meters long, through `center`."""
        self._require_flying("figure_eight")
        h = self._sp[2] if height is None else height
        pts = figure_eight_points(size, center, h, laps)
        self._smooth_tour(f"Figure eight {size:.2f} m, {laps} lap(s)", pts, speed)

    def helix(self, radius=0.4, center=(0, 0), start_height=0.5, end_height=1.3, turns=2,
              clockwise=True, speed=None):
        """Spiral up (or down) while circling."""
        self._require_flying("helix")
        pts = circle_points(radius, center, start_height, turns, clockwise, math.pi,
                            h_end=end_height)
        self._smooth_tour(f"Helix {start_height:.1f} to {end_height:.1f} m, {turns} turns",
                          pts, speed)

    # ---- stopping --------------------------------------------------------
    def emergency_land(self):
        """Hand control to PX4's own Land mode right away."""
        print("!! Emergency land: PX4 Land mode")
        self._expect_mode_change = True
        self._hands_off = True
        try:
            self.link.call(self.link.land_mode(), timeout=5)
        except Exception as e:
            print(f"!! PX4 did not accept Land ({e}). Use the RC kill switch.")

    def kill(self):
        """STOP THE MOTORS IN THE AIR. The drone falls. Last resort only."""
        print("!! KILL: stopping motors")
        self._expect_mode_change = True
        self._hands_off = True
        self.link.call(self.link.kill(), timeout=5)
        self.flying = False
