"""Safety limits and defaults.

Students never need to touch this file. Instructors can pass a custom
SafetyConfig to Drone.connect(), for example:

    Drone.connect(config=SafetyConfig(default_speed=0.2))
"""

from dataclasses import dataclass, replace

FOOT = 0.3048  # meters in one foot


def ft(feet):
    """Convert feet to meters, so students can write goto(ft(2), 0)."""
    return feet * FOOT


@dataclass
class SafetyConfig:
    # --- The flight area -------------------------------------------------
    box_size_m: float = 6 * FOOT        # 6 ft square, centered on the takeoff spot
    airframe_half_diag_m: float = 0.16  # half the diagonal of the 25 x 20 cm frame
    tracking_margin_m: float = 0.15     # room for the drone to overshoot a setpoint
    breach_extra_m: float = 0.0         # sim only: the simulated drone wobbles more

    min_height_m: float = 0.30          # lowest commanded height (except takeoff/land)
    max_height_m: float = 1.50          # highest commanded height (ceiling is 6 ft)
    breach_height_m: float = 1.70       # measured height that triggers a landing

    # --- Speeds ----------------------------------------------------------
    default_speed: float = 0.3          # m/s, used when a call gives no speed
    max_speed: float = 0.5              # m/s, faster requests are capped
    vertical_speed: float = 0.3         # m/s, climb and descent
    yaw_rate_deg_s: float = 45.0        # deg/s, for turn() and face()
    max_accel: float = 0.4              # m/s^2, how quickly paths speed up and slow down

    # --- Watchdogs -------------------------------------------------------
    max_flight_time_s: float = 120.0    # land after this long in the air
    position_timeout_s: float = 0.5     # no position update this long = mocap lost
    min_position_rate_hz: float = 15.0  # preflight: position must arrive at least this fast
    arrival_tolerance_m: float = 0.10   # how close counts as "arrived"
    takeoff_spot_tolerance_m: float = 0.5  # preflight: max distance from the mocap origin
    still_tolerance_m: float = 0.03     # preflight: max wander while sitting still
    connect_timeout_s: float = 20.0

    # --- Battery (4S pack) -----------------------------------------------
    battery_checks: bool = True
    min_rest_voltage: float = 15.2      # preflight: 3.8 V per cell
    land_voltage: float = 14.0          # in flight: 3.5 V per cell, sustained
    land_voltage_hold_s: float = 3.0
    voltage_plausible: tuple = (12.0, 17.0)  # readings outside this are ignored (sensor fault)

    # --- Parameter warnings (preflight prints a warning, does not block) --
    check_params: bool = True

    # --- Logging ---------------------------------------------------------
    log_dir: str = "flight_logs"

    @property
    def half_box_m(self):
        """Distance from the center to the edge of the 6 ft square."""
        return self.box_size_m / 2

    @property
    def command_limit_m(self):
        """Furthest a setpoint may be from the takeoff spot, in x or y."""
        return self.half_box_m - self.airframe_half_diag_m - self.tracking_margin_m

    @property
    def breach_limit_m(self):
        """Measured x or y beyond this means the frame touches the 6 ft line."""
        return self.half_box_m - self.airframe_half_diag_m + self.breach_extra_m

    @classmethod
    def for_sim(cls, **overrides):
        """Defaults for PX4 SITL: no real battery or mocap, so those checks relax.

        The commanded box is the same as on the real drone (so the same scripts are
        accepted or refused), but the simulated drone wobbles more than the real one,
        so the breach limit gets 0.25 m of extra room.
        """
        base = cls(battery_checks=False, check_params=False,
                   takeoff_spot_tolerance_m=1.0, still_tolerance_m=0.15,
                   arrival_tolerance_m=0.25, breach_extra_m=0.25)
        return replace(base, **overrides)

    def summary(self):
        return (f"safe box: +/-{self.command_limit_m:.2f} m commanded, "
                f"land if past +/-{self.breach_limit_m:.2f} m; "
                f"height {self.min_height_m:.1f}-{self.max_height_m:.1f} m; "
                f"speed {self.default_speed:.1f} m/s (max {self.max_speed:.1f})")
