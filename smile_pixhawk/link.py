"""Connection to PX4 through MAVSDK.

MAVSDK's Python API is asyncio-based. Students should never see that, so
this module runs MAVSDK on its own event loop in a background thread and
gives the rest of smile_pixhawk a blocking `call()` plus a live telemetry cache.

Everything MAVSDK-specific lives here and in nowhere else, so switching the
transport later (for example to the native MAVSDK v4 binding or pymavlink)
only touches this file.
"""

import asyncio
import concurrent.futures
import statistics
import threading
import time
from collections import deque

from .errors import LinkLost

try:  # The gRPC wrapper was renamed to mavsdk-grpc; `mavsdk` 4.x is a different API.
    import mavsdk_grpc as _mavsdk
except ImportError:  # pragma: no cover - fallback for mavsdk<4 installs
    import mavsdk as _mavsdk
    if not hasattr(_mavsdk, "System"):
        raise ImportError("smile_pixhawk needs the gRPC MAVSDK wrapper: pip install mavsdk-grpc")

System = _mavsdk.System

_orig_del = getattr(System, "__del__", None)


def _quiet_del(self):  # MAVSDK's __del__ prints an ImportError when Python exits
    try:
        if _orig_del:
            _orig_del(self)
    except Exception:
        pass


System.__del__ = _quiet_del
from importlib import import_module as _imp  # noqa: E402

_pkg = _mavsdk.__name__
_offboard = _imp(_pkg + ".offboard")
_telemetry = _imp(_pkg + ".telemetry")
PositionNedYaw = _offboard.PositionNedYaw
VelocityNedYaw = _offboard.VelocityNedYaw
OffboardError = _offboard.OffboardError
FlightMode = _telemetry.FlightMode
LandedState = _telemetry.LandedState


SHORTCUTS = {
    "usb": "serial:///dev/ttyACM0:921600",
    "sim": "udpin://0.0.0.0:14540",
}


def resolve_address(port):
    """Turn 'usb', 'sim', '/dev/ttyACM0' or a full MAVSDK URL into a MAVSDK URL."""
    if port in SHORTCUTS:
        return SHORTCUTS[port]
    if port.startswith("/dev/"):
        return f"serial://{port}:921600"
    return port


def start_server(address, port, log_dir="flight_logs", sysid=245):
    """Start mavsdk_server so that it dies with this Python program.

    MAVSDK keeps re-sending the last offboard setpoint. If Python were killed
    and the server lived on, the drone would hover forever. Tying the server's
    life to ours (Linux PR_SET_PDEATHSIG) means a crash stops the setpoints,
    and PX4's offboard-loss failsafe lands the drone. Returns None where this
    is not possible (then MAVSDK starts its own server as usual).
    """
    import os
    import subprocess
    import sys
    if not sys.platform.startswith("linux"):
        return None
    try:
        from importlib.resources import files
        binary = os.fspath(files(_pkg + ".bin").joinpath("mavsdk_server"))
        if not os.path.exists(binary):
            return None
    except Exception:
        return None

    def die_with_parent():
        import ctypes
        import signal
        ctypes.CDLL("libc.so.6").prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG

    os.makedirs(log_dir, exist_ok=True)
    logf = open(os.path.join(log_dir, "mavsdk_server.log"), "ab")
    return subprocess.Popen([binary, "-p", str(port), "--sysid", str(sysid), address], stdout=logf,
                            stderr=subprocess.STDOUT, preexec_fn=die_with_parent)


class TelemetryState:
    """Latest values from PX4, updated in the background."""

    def __init__(self):
        self.connected = False
        self.n = self.e = self.d = None      # local NED position, meters
        self.vn = self.ve = self.vd = 0.0
        self.pos_time = None                  # time.monotonic() of last position
        self.pos_times = deque(maxlen=200)
        self.pos_history = deque(maxlen=200)  # (t, n, e, d)
        self.yaw = 0.0                        # degrees, PX4 local frame
        self.att_time = None                  # time.monotonic() of last attitude (link alive)
        self.voltages = deque()               # (t, volts), plausible readings only
        self.raw_voltage = None
        self.battery_percent = None
        self.armed = False
        self.in_air = False
        self.flight_mode = None
        self.landed_state = None
        self.health = None
        self.status_texts = deque(maxlen=50)

    def position_age(self):
        return float("inf") if self.pos_time is None else time.monotonic() - self.pos_time

    def link_age(self):
        return float("inf") if self.att_time is None else time.monotonic() - self.att_time

    def position_rate(self, window=1.0):
        now = time.monotonic()
        return sum(1 for t in self.pos_times if now - t <= window) / window

    def voltage_median(self, window=2.0):
        now = time.monotonic()
        vals = [v for t, v in self.voltages if now - t <= window]
        return statistics.median(vals) if vals else None


class Link:
    """Real connection to PX4 (hardware over USB, or SITL over UDP)."""

    is_preview = False

    def __init__(self, address, config, server_port=50051, verbose=True):
        self.address = address
        self.cfg = config
        self.verbose = verbose
        self.state = TelemetryState()
        self.system = None
        self._tasks = []
        self.loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self.loop.run_forever, name="smile-pixhawk-mavsdk",
                                        daemon=True)
        self._thread.start()
        self._server_port = server_port
        self._server = None

    # ---- running coroutines from the main thread -----------------------
    def call(self, coro, timeout=None):
        """Run a coroutine on the MAVSDK loop and wait for it (Ctrl+C safe)."""
        fut = asyncio.run_coroutine_threadsafe(coro, self.loop)
        try:
            return fut.result(timeout)
        except KeyboardInterrupt:
            fut.cancel()
            raise
        except concurrent.futures.TimeoutError:
            fut.cancel()
            raise

    def start_task(self, coro):
        """Start a background coroutine (safety monitor, logger) without waiting."""
        return asyncio.run_coroutine_threadsafe(coro, self.loop)

    def now(self):
        return time.monotonic()

    async def sleep(self, dt):
        await asyncio.sleep(dt)

    # ---- connecting -----------------------------------------------------
    def connect(self):
        try:
            self.call(self._connect(), timeout=self.cfg.connect_timeout_s)
        except concurrent.futures.TimeoutError:
            raise LinkLost(
                f"No heartbeat from PX4 on {self.address} after "
                f"{self.cfg.connect_timeout_s:.0f} s. Check the USB cable (or that SITL is "
                "running), and that no other program is using the port.") from None

    async def _connect(self):
        self._server = start_server(self.address, self._server_port, self.cfg.log_dir)
        if self._server is not None:
            await asyncio.sleep(0.5)
            if self._server.poll() is not None:
                raise LinkLost(f"mavsdk_server exited at once (port {self._server_port} busy, "
                               f"or bad address {self.address}). See "
                               f"{self.cfg.log_dir}/mavsdk_server.log.")
            self.system = System(mavsdk_server_address="localhost", port=self._server_port)
            await self.system.connect()
        else:
            self.system = System(port=self._server_port)
            await self.system.connect(system_address=self.address)
        async for st in self.system.core.connection_state():
            if st.is_connected:
                break
        self.state.connected = True
        for name in ("position_velocity_ned", "attitude", "battery", "armed", "in_air",
                     "flight_mode", "landed_state", "health", "status_text", "connection"):
            self._tasks.append(asyncio.ensure_future(getattr(self, "_watch_" + name)()))
        await self._set_rates()

    async def _set_rates(self):
        tel = self.system.telemetry
        for fn, hz in ((tel.set_rate_position_velocity_ned, 30.0),
                       (tel.set_rate_attitude_euler, 20.0),
                       (tel.set_rate_battery, 5.0)):
            try:
                await asyncio.wait_for(fn(hz), 2.0)
            except Exception:
                pass  # PX4 keeps its default rate; not fatal

    # ---- telemetry watchers --------------------------------------------
    async def _forever(self, stream_fn, handler):
        while True:
            try:
                async for msg in stream_fn():
                    handler(msg)
            except asyncio.CancelledError:
                raise
            except Exception:
                await asyncio.sleep(0.2)

    async def _watch_position_velocity_ned(self):
        s = self.state

        def h(m):
            now = time.monotonic()
            s.n, s.e, s.d = m.position.north_m, m.position.east_m, m.position.down_m
            s.vn, s.ve, s.vd = m.velocity.north_m_s, m.velocity.east_m_s, m.velocity.down_m_s
            s.pos_time = now
            s.pos_times.append(now)
            s.pos_history.append((now, s.n, s.e, s.d))
        await self._forever(self.system.telemetry.position_velocity_ned, h)

    async def _watch_attitude(self):
        def h(m):
            self.state.yaw = m.yaw_deg
            self.state.att_time = time.monotonic()
        await self._forever(self.system.telemetry.attitude_euler, h)

    async def _watch_battery(self):
        s = self.state
        lo, hi = self.cfg.voltage_plausible

        def h(m):
            now = time.monotonic()
            s.raw_voltage = m.voltage_v
            if m.remaining_percent is not None and m.remaining_percent == m.remaining_percent:
                p = m.remaining_percent
                s.battery_percent = p * 100 if p <= 1.0 else p
            if lo <= m.voltage_v <= hi:
                s.voltages.append((now, m.voltage_v))
            while s.voltages and now - s.voltages[0][0] > 10:
                s.voltages.popleft()
        await self._forever(self.system.telemetry.battery, h)

    async def _watch_armed(self):
        def h(m):
            self.state.armed = m
        await self._forever(self.system.telemetry.armed, h)

    async def _watch_in_air(self):
        def h(m):
            self.state.in_air = m
        await self._forever(self.system.telemetry.in_air, h)

    async def _watch_flight_mode(self):
        def h(m):
            self.state.flight_mode = m
        await self._forever(self.system.telemetry.flight_mode, h)

    async def _watch_landed_state(self):
        def h(m):
            self.state.landed_state = m
        await self._forever(self.system.telemetry.landed_state, h)

    async def _watch_health(self):
        def h(m):
            self.state.health = m
        await self._forever(self.system.telemetry.health, h)

    async def _watch_status_text(self):
        def h(m):
            self.state.status_texts.append((time.monotonic(), str(m.type), m.text))
            if self.verbose:
                print(f"  [PX4] {m.text}")
        await self._forever(self.system.telemetry.status_text, h)

    async def _watch_connection(self):
        def h(m):
            self.state.connected = m.is_connected
        await self._forever(self.system.core.connection_state, h)

    # ---- commands (all coroutines, run via call()) ---------------------
    async def set_setpoint(self, n, e, d, yaw_deg, vn=0.0, ve=0.0, vd=0.0):
        """Position setpoint plus feed-forward velocity (so the drone doesn't lag the path)."""
        await self.system.offboard.set_position_velocity_ned(
            PositionNedYaw(n, e, d, yaw_deg), VelocityNedYaw(vn, ve, vd, yaw_deg))

    async def offboard_start(self):
        await self.system.offboard.start()

    async def offboard_stop(self):
        await self.system.offboard.stop()

    async def arm(self):
        await self.system.action.arm()

    async def disarm(self):
        await self.system.action.disarm()

    async def land_mode(self):
        await self.system.action.land()

    async def kill(self):
        await self.system.action.kill()

    async def get_param(self, name):
        p = self.system.param
        try:
            return await asyncio.wait_for(p.get_param_float(name), 3.0)
        except Exception:
            try:
                return await asyncio.wait_for(p.get_param_int(name), 3.0)
            except Exception:
                return None

    def close(self):
        for t in self._tasks:
            self.loop.call_soon_threadsafe(t.cancel)
        try:
            if getattr(self, "_server", None) is not None:
                self._server.kill()
            elif self.system is not None and hasattr(self.system, "_stop_mavsdk_server"):
                self.system._stop_mavsdk_server()
        except Exception:
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)
