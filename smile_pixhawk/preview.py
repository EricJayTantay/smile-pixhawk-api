"""Preview mode: run a flight script with no drone and plot the path.

Any script works unchanged if it connects with Drone.connect(choose_port()):

    python3 06_square.py --preview

The fake drone follows every setpoint perfectly and instantly, so a preview
shows the planned path, and every geofence error you would get in the air.
"""

import asyncio
import os
import time
from types import SimpleNamespace

from .link import TelemetryState


class FakeLink:
    is_preview = True

    def __init__(self, config, save="preview.png", show=None):
        self.cfg = config
        self.save = save
        self.show = show
        self.loop = asyncio.new_event_loop()
        self.t = 0.0
        self.track = []      # (t, n, e, d)
        self.marks = []      # (n, e, d) at the end of each move
        s = self.state = TelemetryState()
        s.connected = True
        s.n = s.e = s.d = 0.0
        s.pos_time = time.monotonic()
        s.yaw = 0.0
        s.att_time = time.monotonic()
        s.flight_mode = SimpleNamespace(name="READY")
        s.health = SimpleNamespace(is_local_position_ok=True, is_armable=True)
        s.raw_voltage = 16.2

    def call(self, coro, timeout=None):
        return self.loop.run_until_complete(coro)

    def start_task(self, coro):
        coro.close()

    def now(self):
        return self.t

    async def sleep(self, dt):
        self.t += dt

    def _record(self):
        s = self.state
        s.pos_time = time.monotonic()
        self.track.append((self.t, s.n, s.e, s.d))

    async def set_setpoint(self, n, e, d, yaw_deg, vn=0.0, ve=0.0, vd=0.0):
        s = self.state
        s.n, s.e, s.d, s.yaw = n, e, d, yaw_deg
        self._record()

    def mark(self):
        s = self.state
        self.marks.append((s.n, s.e, s.d))

    async def offboard_start(self):
        self.state.flight_mode = SimpleNamespace(name="OFFBOARD")

    async def offboard_stop(self):
        pass

    async def arm(self):
        self.state.armed = True

    async def disarm(self):
        self.state.armed = False

    async def land_mode(self):
        s = self.state
        s.flight_mode = SimpleNamespace(name="LAND")
        steps = max(1, int(abs(s.d) / (0.5 * 0.05)))
        d0 = s.d
        for i in range(steps):
            self.t += 0.05
            s.d = d0 * (1 - (i + 1) / steps)
            self._record()
        s.armed = False

    async def kill(self):
        self.state.armed = False

    async def get_param(self, name):
        return None

    def close(self):
        if self.track:
            plot_track(self.track, self.marks, self.cfg, self.save, self.show)


def plot_track(track, marks, cfg, save="preview.png", show=None):
    t = [p[0] for p in track]
    x = [p[1] for p in track]
    y = [p[2] for p in track]
    h = [-p[3] for p in track]
    print(f"Preview: {t[-1]:.0f} s of flight, max height {max(h):.2f} m, "
          f"x {min(x):+.2f} to {max(x):+.2f} m, y {min(y):+.2f} to {max(y):+.2f} m")
    try:
        import matplotlib
        if show is None:
            show = bool(os.environ.get("DISPLAY")) or os.name == "nt"
        if not show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  (install matplotlib to see a picture: pip install matplotlib)")
        return

    fig, (top, side) = plt.subplots(1, 2, figsize=(11, 5),
                                    gridspec_kw={"width_ratios": [1, 1.3]})
    for half, style, label in ((cfg.half_box_m, "-", "6 ft square (walls)"),
                               (cfg.breach_limit_m, "--", "center lands past here"),
                               (cfg.command_limit_m, ":", "commanded limit")):
        top.plot([-half, half, half, -half, -half], [half, half, -half, -half, half],
                 "k" + style, lw=1, label=label)
    top.plot(y, x, color="tab:blue", lw=1.5, label="path")
    if marks:
        top.plot([m[1] for m in marks], [m[0] for m in marks], "o", color="tab:blue", ms=3)
    top.plot([0], [0], "s", color="tab:green", ms=7, label="takeoff")
    top.set_aspect("equal")
    lim = cfg.half_box_m + 0.1
    top.set_xlim(-lim, lim)
    top.set_ylim(-lim, lim)
    top.set_xlabel("y (m), right")
    top.set_ylabel("x (m), forward")
    top.set_title("Top view")
    top.legend(fontsize=7, loc="upper right")

    side.plot(t, h, color="tab:blue")
    side.axhline(cfg.max_height_m, color="k", ls=":", lw=1, label="max height")
    side.axhline(cfg.min_height_m, color="k", ls=":", lw=1, label="min height")
    side.set_xlabel("time (s)")
    side.set_ylabel("height (m)")
    side.set_title("Height")
    side.legend(fontsize=7)
    fig.tight_layout()
    if save:
        fig.savefig(save, dpi=110)
        print(f"  picture saved to {save}")
    if show:
        plt.show()


def preview(mission, config=None, save="preview.png", show=None):
    """Run mission(drone) on a fake drone and plot the result."""
    from .config import SafetyConfig
    from .drone import Drone
    cfg = config or SafetyConfig.for_sim()
    with Drone(FakeLink(cfg, save, show), cfg, sim=True) as drone:
        mission(drone)


def choose_port(default="usb"):
    """Pick the connection from the command line: --preview, --sim, or --port X."""
    import sys
    args = sys.argv[1:]
    if "--preview" in args:
        return "preview"
    if "--sim" in args:
        return "sim"
    if "--port" in args:
        i = args.index("--port")
        if i + 1 < len(args):
            return args[i + 1]
    return default
