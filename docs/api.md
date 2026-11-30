# API reference

Simple, safe drone flights for beginners, on PX4 with OptiTrack motion capture.

```python
from smile_pixhawk import Drone

with Drone.connect() as drone:      # lands by itself on any error
    drone.takeoff(height=1.0)
    drone.square(side=1.0)
    drone.circle(radius=0.5, laps=2)
    drone.goto(x=0.5, y=-0.3)
    drone.land()
```

smile_pixhawk talks to the Pixhawk through MAVSDK over the USB cable. The existing
mocap path (OptiTrack → `vrpn_mocap` → `mocap_px4_bridge` → uXRCE-DDS) stays
exactly as it is and must be running before every flight.

Every script can run three ways without changing a line:

| Command | What happens |
| --- | --- |
| `python3 my_flight.py --preview` | No drone. Plots the planned path and shows any safe-box errors. |
| `python3 my_flight.py --sim` | Flies PX4 in the simulator (see [Simulator](06_simulator.md)). |
| `python3 my_flight.py` | Flies the real drone (Pixhawk on USB, `/dev/ttyACM0`). |

(Scripts get this by connecting with `Drone.connect(choose_port())`, as all the examples do.)

## Install

On the Raspberry Pi, follow [Pi setup § 11](01_pi_setup.md#11-install-the-smile-pixhawk-api) (runs from the folder through `PYTHONPATH`).

On a laptop (for `--preview` and `--sim`), from the repository root:

```bash
pip install -e ".[plot]"     # installs mavsdk-grpc and matplotlib
```

Requires Python 3.8+.

## Coordinates

* Meters, measured from the **takeoff spot** (wherever `takeoff()` starts).
* `x` and `y` follow the mocap room axes (PX4's local frame: x = north, y = east).
  If the drone faces the room's x axis at takeoff, x is forward and y is to the right.
* `height` is up from the floor at the takeoff spot.
* `move(forward=, right=, up=)` moves relative to where the nose points.
* Feet: `from smile_pixhawk import ft` then `drone.goto(ft(2), 0)`.

## The safe box

The whole 25 × 20 cm airframe must stay inside the 6 ft (1.83 m) square
centred on the takeoff spot, under the 6 ft ceiling.

| Limit | Value |
| --- | --- |
| Commanded x and y | ±0.60 m (anything further raises `OutsideBoxError` before moving) |
| Measured x or y that triggers a landing | ±0.75 m (frame touching the 6 ft line) |
| Commanded height | 0.3 to 1.5 m; measured height above 1.70 m triggers a landing |
| Speed | 0.3 m/s default, 0.5 m/s maximum; climb and descent 0.3 m/s |

Largest square: 1.2 m side. Largest circle: 0.6 m radius.

## API

### Connecting and status

| Call | What it does |
| --- | --- |
| `Drone.connect(port="usb", config=None)` | Connect. `port` is `"usb"`, `"sim"`, `"preview"`, `"/dev/ttyACM1"` or any MAVSDK address. |
| `drone.preflight_check()` | Prints OK / WARN / FAIL for every check, returns True if ready. |
| `drone.position` | `Position(x, y, height)` in meters from the takeoff spot. |
| `drone.heading` | Degrees from the takeoff heading, positive = clockwise. |
| `drone.battery` | `Battery(voltage, percent)`, voltage median-filtered. |
| `drone.status()` | One line with all of the above. |
| `drone.time()` | Seconds on the drone's clock (correct in preview too). |

### Flying (each call waits until the move is finished)

| Call | What it does |
| --- | --- |
| `takeoff(height=1.0)` | Preflight check, arm, climb straight up. |
| `hover(seconds=5)` | Hold position. |
| `goto(x, y, height=None, speed=None)` | Straight line to a point. |
| `move(forward=0, right=0, up=0, speed=None)` | Relative move, nose-relative. |
| `turn(degrees)` / `face(heading)` | Yaw in place. |
| `square(side=1.0, center=(0, 0), laps=1, clockwise=True, speed=None, pause=1.0)` | Square, pausing at corners, back to the start. |
| `circle(radius=0.5, center=(0, 0), laps=1, clockwise=True, speed=None, face_center=False)` | Smooth circle; `face_center=True` keeps the nose pointed in. |
| `polygon(sides, radius=0.5, ...)` | Triangle, hexagon, ... |
| `figure_eight(size=1.0, laps=1)` | Figure eight through the centre. |
| `helix(radius=0.4, start_height=0.5, end_height=1.3, turns=2)` | Spiral. |
| `follow_path(points, speed=None, pause=0)` | List of `(x, y)` or `(x, y, height)`. |
| `return_home()` | Back above the takeoff spot. |
| `land()` | Descend, touch down, disarm. |
| `emergency_land()` | Hand over to PX4's Land mode at once. |
| `kill()` | Stop the motors in the air. The drone falls. Last resort. |

### Errors

All errors explain what to do. Inside `with Drone.connect() as drone:` any error
lands the drone first.

`PreflightError`, `OutsideBoxError`, `FlightTimeout`, `LinkLost`, and the safety
stops `MocapLost`, `BoxBreach`, `LowBattery`, `FlightTimeLimit`, `PilotTookOver`
(all subclasses of `FlightAborted`).

## Safety features

**Before arming** (`preflight_check`, run by `takeoff`): PX4 link, valid position
(`xy_valid`), position arriving at 15 Hz or more, drone sitting still, drone on its
mark near the mocap origin, on the ground, not armed, battery at least 15.2 V
(median-filtered, readings outside 12–17 V ignored because of the sensing fault),
and warnings for risky PX4 parameters.

**In flight** (a background thread, independent of the student's code):

* every setpoint is checked against the box, then clamped as a last line of defence;
* measured position past ±0.75 m or above 1.70 m → PX4 Land;
* no position for 0.5 s or PX4's estimate invalid → PX4 Land;
* no data from PX4 for 1 s → PX4 Land (and PX4's own offboard-loss failsafe);
* PX4 leaves Offboard (RC pilot or a PX4 failsafe) → smile_pixhawk stops sending commands;
* battery under 14.0 V for 3 s, or flight longer than 120 s → PX4 Land;
* a move that doesn't arrive in time → `FlightTimeout`, then a normal landing;
* Ctrl+C is meant to land normally (twice: PX4 Land), but **in this version it also stops the MAVSDK server**, so the script loses the drone and PX4's offboard-loss failsafe has to land it. Stop flights with the RC instead (see [Flying § 6](03_flying.md#6-stopping-a-flight));
* if Python crashes or is killed, its MAVSDK server dies with it, setpoints stop,
  and PX4's offboard-loss failsafe lands the drone.

The **RC kill switch stays the primary emergency stop.** `smile-pixhawk-kill` is a backup
for a second person; see [Backup kill switch](07_backup_kill_switch.md).

### Recommended PX4 parameters

| Parameter | Set to | Why |
| --- | --- | --- |
| `MPC_XY_VEL_MAX` | 1.0 | Currently 12 m/s; far too fast indoors |
| `COM_OF_LOSS_T` | 0.5 | Seconds without setpoints before PX4's failsafe acts |
| `COM_OBL_RC_ACT` | Land | What PX4 does when offboard setpoints stop |
| `COM_POSCTL_NAVL` | 1 | Land, rather than drift in Altitude mode, if mocap is lost |
| `EKF2_EVP_NOISE` | 0.02 | Trust millimetre-accurate mocap more |
| `MPC_LAND_SPEED` | 0.4 | Gentler touchdown in PX4 Land mode |

`smile-pixhawk-preflight` warns about the first, second, fourth and fifth.

## Tools

| Command | What it does |
| --- | --- |
| `smile-pixhawk-preflight` (`--sim`) | Run the checklist without flying. |
| `smile-pixhawk-kill --sim` / `--connect ADDRESS` | Emergency stop from another terminal. |
| `python3 -m smile_pixhawk.tools.sim_mocap` | Fake mocap for the simulator (see [Simulator](06_simulator.md)). |

## Flight logs

Every flight writes `flight_logs/flight_YYYYMMDD_HHMMSS.csv` (and `flight_logs/latest.csv`)
at 20 Hz: time, mode, setpoint, measured position, heading, battery voltage.
`examples/21_live_plot.py` plots one, live or afterwards.

## Examples

`examples/01_check_status.py` to `examples/21_live_plot.py`, each adding one idea:
status, hover, height steps, spin, corners, square, circle, polygons, nose-in orbit,
figure eight, helix, CSV waypoints, letters in the air, hover accuracy, step response,
speed test, precision landing, keyboard control, dance, and the live plot.
(Idea 20, following a handheld mocap wand, needs a second VRPN tracker and is left for later.)

## First real flights

1. Props off: `python3 examples/01_check_status.py`, then an arm/disarm test with `02_hover.py`,
   stopped with the RC kill switch right after "Taking off".
2. Every script in `--preview`, then `--sim`.
3. Props on, RC pilot on the kill switch: `02_hover.py`.
4. Shapes at `speed=0.2` first, then the 0.3 m/s default. Compare the flight-script CSV with the ULog.

## Layout

```
smile_pixhawk/      the library
  drone.py        Drone class: the student-facing API, safety monitor, logger
  link.py         MAVSDK connection on a background thread, telemetry cache
  geofence.py     box checks and clamping
  trajectories.py shapes and the smooth path follower
  config.py       SafetyConfig: every limit in one place
  errors.py       plain-word exceptions
  preview.py      fake drone for --preview, choose_port()
  tools/          preflight, kill, sim_mocap
examples/         01 ... 21
docs/             setup, flying, logs, troubleshooting, this reference
tests/            unit tests (pytest)
```
