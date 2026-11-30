# SMILE Pixhawk API

Indoor PX4 drone with motion capture, flown from Python. Developed at the SysteMs & InteLligEnce (SMILE) Laboratory, San Diego State University.

This repository documents how to set up and fly our indoor research drone: a PX4 quadcopter that knows its position from an **OptiTrack** motion-capture system and is flown from Python with **`smile_pixhawk`**, a beginner-friendly flight library.

```python
from smile_pixhawk import Drone, choose_port

with Drone.connect(choose_port()) as drone:   # lands by itself on any error
    drone.takeoff(height=1.0)
    drone.square(side=1.0)
    drone.land()
```

> [!WARNING]
> This is a real drone with spinning propellers. Never fly without an RC pilot holding the transmitter with the **kill switch** in reach, and always remove the propellers for bench tests.

> 🎥 **Video to add:** a short real flight, e.g. `docs/media/demo_square.mp4` (drag the file into the GitHub editor here to embed it).

## How it fits together

| Part | What it is | Role |
| --- | --- | --- |
| Drone | QAV-PRO Mini Whoop 3.5", 4S battery | The airframe |
| Flight controller | Holybro Pixhawk 6C Mini, PX4 v1.16.1 | Stabilises the drone and runs the position estimator (EKF2) |
| Companion computer | Raspberry Pi 4 Model B, Ubuntu 22.04, ROS 2 Humble | Rides on the drone; forwards mocap position to PX4 and runs the flight scripts |
| Motion capture | OptiTrack cameras + Motive on a lab Windows PC | Measures the drone's position and heading (rigid body `drone2`) |
| RC transmitter | FrSky Taranis + R9 module, R9 SX receiver on the drone | Manual takeover and the kill switch |
| Ground station | QGroundControl on a laptop | Parameters, calibration, logs |

There are two separate paths into PX4: the **mocap path** tells PX4 where the drone is, and **`smile_pixhawk`** tells it where to go.

```
OptiTrack cameras ─► Motive PC ──VRPN (tcp, port 3883)──► vrpn_mocap (ROS 2, on the Pi)
                                                              │ /vrpn_mocap/drone2/pose
                                                              ▼
                                                        mocap_px4_bridge
                                                              │ /fmu/in/vehicle_visual_odometry
                                                              ▼
                                               MicroXRCEAgent ──serial──► Pixhawk TELEM2
                                                                              │
                                                                   PX4 EKF2 fuses mocap
                                                                              ▲
          smile_pixhawk script ──MAVSDK──────────── USB ─────────────────────┘
```

## Documentation

| Guide | Read it when |
| --- | --- |
| [1. Raspberry Pi setup](docs/01_pi_setup.md) | Setting up a new Pi from a blank SD card |
| [2. Pixhawk and RC setup](docs/02_pixhawk_setup.md) | Wiring the Pi to the Pixhawk, setting PX4 parameters, checking the RC |
| [3. Flying](docs/03_flying.md) | Every flight session: start the mocap path, run checks, fly scripts |
| [4. Flight logs](docs/04_flight_logs.md) | Getting flight-script and PX4 logs off the drone and plotting them |
| [5. Troubleshooting](docs/05_troubleshooting.md) | Something doesn't work |
| [6. Simulator](docs/06_simulator.md) | Flying scripts in PX4 SITL instead of the real drone |
| [7. Backup kill switch](docs/07_backup_kill_switch.md) | Setting up a second-terminal emergency stop |
| [API reference](docs/api.md) | Every call, error and safety limit in `smile_pixhawk` |

**New to the project?** Read this page, then go straight to [Flying](docs/03_flying.md) with someone who has flown before. The setup guides are only needed for a new Pi or Pixhawk.

## Repository layout

```
smile_pixhawk/   the Python library (Drone class, safety monitor, tools)
examples/        01_check_status.py ... 21_live_plot.py, one idea each
tests/           unit tests: python3 -m pytest tests/
ros2/            mocap_px4_bridge, the ROS 2 node that feeds mocap into PX4
docs/            setup, flying, logs, troubleshooting, API reference
pyproject.toml   package metadata
```

## Quick start (already set up)

On the Pi, in four SSH terminals:

```bash
# Terminal 1: DDS agent (Pi <-> PX4 link)
MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600

# Terminal 2: motion capture (wait for "Created new tracker drone2")
ros2 launch vrpn_mocap client.launch.yaml server:=tcp://<MOTIVE_PC_IP> port:=3883

# Terminal 3: bridge
ros2 run mocap_px4_bridge bridge_node

# Terminal 4: fly
cd ~/smile-pixhawk-api
python3 examples/01_check_status.py   # props off; nothing arms
python3 examples/02_hover.py          # first real flight
```

The full checklist, including what to source in each terminal, is in [Flying](docs/03_flying.md).

## Safety rules

1. An RC pilot holds the transmitter for every flight, with the kill switch off and the mode switch in Offboard.
2. To stop a script early, flip the mode switch to **Position**. Use the kill switch only in an emergency: the drone drops. **Don't stop a flight with Ctrl+C** (see [Flying § 6](docs/03_flying.md#6-stopping-a-flight)).
3. Every new script runs first with `--preview`, then at `speed=0.2` on the real drone.
4. The library keeps the drone inside a 6 ft (1.83 m) square around the takeoff spot and lands it automatically if anything goes wrong. It is a safety net, not a substitute for the pilot.

## Credits

Developed at the SysteMs & InteLligEnce (SMILE) Laboratory, San Diego State University.

| Maintainer | Contact |
| --- | --- |
| Eric Tantay (primary) | ericjaytantay@gmail.com |
| Junfei Xie | jxie4@sdsu.edu |
| Sakshi Bharambe | sakshi558701@gmail.com |



## License

BSD 3-Clause. See [LICENSE](LICENSE).
