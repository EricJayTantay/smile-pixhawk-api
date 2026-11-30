# 4. Flight logs

Each flight produces two logs:

| Log | Where | What's in it |
| --- | --- | --- |
| **Flight-script CSV** | Pi: `~/smile-pixhawk-api/flight_logs/` | What the script asked for vs where PX4 thought the drone was, at 20 Hz |
| **PX4 ULog** | Pixhawk SD card | Everything PX4 knew: raw mocap input, estimator state, motor outputs, failsafes |

Start with the CSV. Get the ULog when you need to know *why* PX4 did something (a failsafe, an estimator jump, a motor problem).

## Flight-script CSV logs

### Copy them to your laptop

On your laptop (not the Pi):

```bash
rsync -av <user>@<PI_IP>:~/smile-pixhawk-api/flight_logs ./
```

On Windows PowerShell, use `scp` instead:

```powershell
scp -r <user>@<PI_IP>:~/smile-pixhawk-api/flight_logs ./
```

### What's in them

Each flight writes `flight_YYYYMMDD_HHMMSS.csv` (named by start time), and `latest.csv` is always a copy of the most recent one.

| Column | Meaning |
| --- | --- |
| `time_s` | Seconds since the log started |
| `mode` | PX4 flight mode (`OFFBOARD`, `LAND`, …) |
| `armed` | 1 when the motors are armed |
| `sp_x`, `sp_y`, `sp_height`, `sp_yaw_deg` | Setpoint: what the script asked for |
| `x`, `y`, `height`, `heading_deg` | PX4's position estimate |
| `battery_v` | Battery voltage PX4 reported |

> `x, y, height` are PX4's **estimate**, not raw mocap. If the estimate is wrong, the log is wrong too, which is when you need the ULog.

### Plot a flight

On a computer with a screen and matplotlib:

```bash
python3 examples/21_live_plot.py flight_logs/flight_20261116_142640.csv
```

Things worth looking for:
- **Setpoint vs position:** how closely the drone followed, and overshoot at corners.
- **Jumps:** position changing by more than a few cm between two rows (50 ms) is an estimator problem, not real motion.
- **`battery_v`:** readings of 0 V or above 16.8 V point to a bad voltage-sense wire, not a bad battery.

## PX4 ULog

1. Connect QGroundControl to the drone. USB is much faster than the telemetry radio.
2. Open **Analyze Tools → Log Download** and click **Refresh**.
3. Tick the logs matching your flight times and click **Download**.
4. QGroundControl saves `.ulg` files to its log folder, usually `Documents/QGroundControl/Logs`.

> Close QGroundControl's USB connection afterwards, before running a flight script again.

To view a ULog, open it in [PX4 Flight Review](https://review.px4.io/) (upload in a browser) or [PlotJuggler](https://plotjuggler.io/).

Useful topics:

| Topic | Shows |
| --- | --- |
| `vehicle_visual_odometry` | Raw mocap position PX4 received |
| `vehicle_local_position` | PX4's position estimate |
| `estimator_status_flags` | Whether EKF2 is using or rejecting the mocap data |
| `battery_status` | Voltage and battery warnings |
| `failsafe_flags` | Which failsafe fired |

Tip: the library's `mavsdk_server.log` prints the ULog's file name when PX4 starts logging (for example `[logger] /fs/microsd/log/sess159/log101.ulg`), which tells you which file to download.
