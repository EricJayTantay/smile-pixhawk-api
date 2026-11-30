# 3. Flying

This is the checklist for every flight session. If you're new, read it all the way through once before your first session, and fly with someone who has done it before.

## Contents

1. [Roles](#1-roles)
2. [Before you start](#2-before-you-start)
3. [Start the mocap path (terminals 1–3)](#3-start-the-mocap-path-terminals-13)
4. [Props-off check](#4-props-off-check)
5. [Fly a script (terminal 4)](#5-fly-a-script-terminal-4)
6. [Stopping a flight](#6-stopping-a-flight)
7. [After the session](#7-after-the-session)
8. [The example scripts](#8-the-example-scripts)
9. [Writing your own script](#9-writing-your-own-script)

## 1. Roles

| Role | Job |
| --- | --- |
| **RC pilot** | Holds the transmitter for the whole flight, watches the drone, takes over or kills if needed |
| **Operator** | Runs the terminals and scripts on the laptop |

Never fly alone.

## 2. Before you start

**Motive PC**
- Run `ipconfig` and note its IPv4 address (`<MOTIVE_PC_IP>`).
- VRPN streaming is on, port 3883.
- The `drone2` rigid body is enabled and tracked (visible in Motive).

**Drone**
- Battery charged (about 16.8 V for a full 4S pack).
- Propellers off for now.
- USB-C cable from the Pixhawk to the Pi.
- QGroundControl is **not** connected over USB (it would hold the port the flight scripts need). Over the telemetry radio is fine.

**RC**
- Transmitter on first, then the drone battery.
- Kill switch **off**, mode switch **high (Offboard)**.

**Laptop**
- SSH into the Pi in four terminals: `ssh <user>@<PI_IP>`.

## 3. Start the mocap path (terminals 1–3)

PX4 has no position without these three running. If any of them stops mid-flight, PX4 lands the drone.

### Terminal 1: DDS agent

Clears out any old copies, then starts the Pi ↔ PX4 link:

```bash
pkill -9 -f MicroXRCEAgent; pkill -9 -f bridge_node; pkill -9 -f vrpn
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600
```

You should see it create a session once the Pixhawk connects.

### Terminal 2: motion capture

```bash
source /opt/ros/humble/setup.bash
ros2 launch vrpn_mocap client.launch.yaml server:=tcp://<MOTIVE_PC_IP> port:=3883
```

**Wait for `Created new tracker drone2`.** If it never appears, see [Troubleshooting](05_troubleshooting.md#motion-capture).

> The `tcp://` prefix matters. Without it, VRPN waits for Motive to connect back to the Pi, which a guest network blocks.

### Terminal 3: bridge

```bash
source /opt/ros/humble/setup.bash
source ~/install/setup.bash        # lab Pi only: px4_msgs lives here
source ~/mocap_ws/install/setup.bash
ros2 run mocap_px4_bridge bridge_node
```

The bridge listens on `/vrpn_mocap/drone2/pose`. If the Motive rigid body is ever renamed, change the topic in `ros2/mocap_px4_bridge/mocap_px4_bridge/bridge_node.py` and rebuild.

### Optional: check the data is flowing

In a spare terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/mocap_ws/install/setup.bash
ros2 topic hz /vrpn_mocap/drone2/pose
ros2 topic hz /fmu/in/vehicle_visual_odometry
```

Both should show a steady rate. Press `Ctrl+C` to stop.

## 4. Props-off check

In terminal 4:

```bash
cd ~/smile-pixhawk-api
python3 examples/01_check_status.py
```

This connects, prints position, heading and battery, and runs the preflight checklist. **It never arms**, so it's safe with props off. Every line should be `[OK]` and it should end with `-> ready to fly`.

Then move the drone by hand and watch the printed position change in the right direction (x = room north, y = room east).

Also do the RC props-off tests in [Pixhawk setup § 5](02_pixhawk_setup.md#props-off-tests-do-these-every-session) if this is the first flight of the day.

## 5. Fly a script (terminal 4)

1. Put the propellers on.
2. Place the drone on its mark in the middle of the mocap area, nose pointing room north.

   > 📷 **Photo to add:** `docs/media/drone_on_mark.jpg`
3. RC pilot ready: kill switch off, mode switch Offboard.
4. Run the script:

   ```bash
   python3 examples/02_hover.py
   ```

The script checks everything again, arms, takes off, flies and lands by itself. Its flight log is saved in `~/smile-pixhawk-api/flight_logs/`.

### Order for any new script

| Step | Command | Why |
| --- | --- | --- |
| 1 | `python3 examples/06_square.py --preview` | No drone: plots the path to `preview.png` and reports anything the box would refuse |
| 2 | `python3 examples/06_square.py --sim` | Simulator, if you have one set up |
| 3 | Real drone with `speed=0.2` | Slow first run |
| 4 | Real drone at the default speed | Only if step 3 looked clean |

### The safe box

The library keeps the drone inside a 6 ft (1.83 m) square centred on the takeoff spot, under a 6 ft ceiling.

| Limit | Value |
| --- | --- |
| Commanded x, y | ±0.60 m (further is refused before anything moves) |
| Measured x or y that triggers landing | ±0.75 m |
| Commanded height | 0.3 to 1.5 m (measured above 1.70 m triggers landing) |
| Speed | 0.3 m/s default, 0.5 m/s max |

It also lands the drone automatically if mocap is lost for 0.5 s, PX4 data stops for 1 s, the battery reads under 14.0 V for 3 s, or a flight runs over 120 s.

## 6. Stopping a flight

| Situation | Action |
| --- | --- |
| Normal end | Nothing: the script lands by itself |
| Stop early | RC pilot flips the mode switch to **Position**. The drone holds its spot; lower the throttle below centre to descend, hold it down after touchdown to disarm |
| Emergency (about to hit something or someone) | RC pilot flips the **kill switch**. The motors stop and the drone drops |

> [!IMPORTANT]
> **Don't stop a flight with `Ctrl+C`.** In this version, Ctrl+C also stops the MAVSDK server, so the script loses contact with the drone mid-flight and only PX4's offboard-loss failsafe brings it down. Always stop with the RC.

## 7. After the session

1. Unplug the drone battery, then turn off the transmitter.
2. Stop terminals 1–3 with `Ctrl+C`.
3. Copy the logs to your laptop (see [Flight logs](04_flight_logs.md)).
4. Note which battery flew which flight.

## 8. The example scripts

All are in `~/smile-pixhawk-api/examples/`, and each accepts `--preview`, `--sim`, or nothing for the real drone.

| Script | What it does |
| --- | --- |
| `01_check_status.py` | Prints status and runs the preflight checklist. Arms nothing |
| `02_hover.py` | Take off to 1 m, hover 10 s, land |
| `03_up_and_down.py` | Height steps, hovering at each |
| `04_spin.py` | Full turn in 90° steps |
| `05_goto_corners.py` | Visits four corners 0.5 m out, then home |
| `06_square.py` | 1 m square clockwise, then counter-clockwise |
| `07_circle.py` | Two laps of a 0.5 m circle |
| `08_polygons.py` | Triangle up to hexagon |
| `09_orbit_nose_in.py` | Circle while facing the centre |
| `10_figure_eight.py` | 1 m figure eight |
| `11_helix.py` | Spiral climb from 0.5 m to 1.3 m |
| `12_waypoints_csv.py` | Flies the points in `waypoints.csv` |
| `13_draw_letter.py` | Traces letters in the vertical plane |
| `14_hover_accuracy.py` | 30 s hover; prints RMS and worst position error |
| `15_step_response.py` | 0.5 m sideways step; prints overshoot and settling time |
| `16_speed_test.py` | Same square at 0.1, 0.2 and 0.3 m/s |
| `17_precision_landing.py` | Lands on a mark at (0.4, 0.3) and reports the miss |
| `18_keyboard_control.py` | Drive with w/a/s/d, r/f, q/e (+ Enter), x = land |
| `19_dance.py` | Timed choreography |
| `21_live_plot.py` | Not a flight: live top-down plot of the latest log |

Suggested order for a new pilot: 01 → 02 → 03 → 04 → 05 → 15 → 06 → 07.

## 9. Writing your own script

```python
from smile_pixhawk import Drone, choose_port, ft

with Drone.connect(choose_port()) as drone:
    drone.takeoff(height=1.0)                 # metres
    drone.move(forward=0.3)                   # relative to the nose
    drone.goto(x=0.4, y=-0.2)                 # metres from the takeoff spot
    drone.turn(90)
    drone.circle(radius=0.4, laps=1, speed=0.2)
    drone.land()
```

- `choose_port()` reads `--preview`, `--sim` or `--port`, so the same script runs everywhere.
- Coordinates are metres from the takeoff spot: `x` = room north, `y` = room east, `height` = up. `ft(2)` converts feet.
- Anything outside the safe box raises `OutsideBoxError` **before** the drone moves.
- Always try `--preview` first.

Every call is listed in the [API reference](api.md).
