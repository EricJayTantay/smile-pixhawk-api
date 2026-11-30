# 5. Troubleshooting

Find the symptom, then work through the fixes in order.

## Contents

- [SSH and network](#ssh-and-network)
- [Motion capture](#motion-capture)
- [Pi ↔ Pixhawk link](#pi--pixhawk-link)
- [Python library](#python-library)
- [RC](#rc)
- [In flight](#in-flight)
- [Pixhawk](#pixhawk)

## SSH and network

| Symptom | Fix |
| --- | --- |
| `ssh` times out | The Pi's IP may have changed. On the Pi, run `hostname -I`. Check the laptop is on the same network |
| `Connection refused` | SSH isn't running: `sudo systemctl enable --now ssh` |
| Host key warning after reflashing | `ssh-keygen -R <PI_IP>` on the laptop, then connect again |

## Motion capture

| Symptom | Fix |
| --- | --- |
| Never prints `Created new tracker drone2` | Missing `tcp://` in `server:=`, or the Motive PC's IP changed. Test with `nc -zv -w 3 <MOTIVE_PC_IP> 3883` |
| Tracker created but no messages | `drone2` not enabled or not tracked in Motive, or VRPN streaming is off |
| `ros2 topic hz /fmu/in/vehicle_visual_odometry` shows nothing | Bridge not running, `~/mocap_ws` not sourced, or the Motive rigid body isn't named `drone2` (the bridge listens on `/vrpn_mocap/drone2/pose`) |

## Pi ↔ Pixhawk link

| Symptom | Fix |
| --- | --- |
| Agent starts but no session | Check TX/RX aren't swapped, `UXRCE_DDS_CFG` = TELEM 2, `SER_TEL2_BAUD` = 921600, and the UART steps in [Pi setup § 8](01_pi_setup.md#8-enable-the-uart-for-telem2) |
| `No such file /dev/ttyACM0` | USB not plugged in, or a charge-only cable |
| `Permission denied: /dev/ttyACM0` or `/dev/ttyAMA0` | `sudo usermod -aG dialout $USER`, then log out and SSH back in |

## Python library

| Symptom | Fix |
| --- | --- |
| Stuck at `Connecting` | QGroundControl or another program has the USB port. Close it |
| Preflight: position FAIL / estimator not valid | Terminals 1–3 not all running, or Motive isn't tracking `drone2` |
| Preflight: `[WARN]` on parameters | Set the parameters in [Pixhawk setup § 3](02_pixhawk_setup.md#3-set-px4-parameters) |
| `OutsideBoxError` | A command asked for more than ±0.60 m or outside 0.3–1.5 m height. Change the script |
| `PilotTookOver` right away | The mode switch isn't in Offboard |
| `ModuleNotFoundError: smile_pixhawk` | `PYTHONPATH` not set. `source ~/.bashrc` |

## RC

| Symptom | Fix |
| --- | --- |
| R9 SX LED red | Transmitter off, wrong model selected on the Taranis, or External RF not on R9 ACCESS |
| LED green but QGroundControl channels don't move | In the MAVLink Console, run `listener input_rc`. If frames arrive but all values are stuck (e.g. 874), **re-bind** the receiver and check External RF Ch. Range = CH1–16 |
| `listener input_rc` shows nothing | SBUS not enabled on the receiver (Options → CH5/CH6 = SBUS), wiring to the wrong pin, or `RC_INPUT_PROTO` not auto/SBUS |
| RC loss not detected | Receiver failsafe is Hold; set it to **No Pulse** |

## In flight

| Symptom | Likely cause / fix |
| --- | --- |
| Lands a few seconds after takeoff with battery warnings | Noisy battery voltage-sense line. Check the power-module wiring; set `BAT1_V_EMPTY` 3.5. Look for 0 V readings in the flight log |
| `BoxBreach` with the position jumping 20–30 cm in one log row | Estimator jumping between its own estimate and mocap. Set `EKF2_EVP_NOISE` 0.02; check Motive tracking quality; get the ULog |
| Overshoots corners by 10–20 cm | Slow position control. Fly at `speed=0.2` or a smaller shape; tune the position controller using `15_step_response.py` |
| Drifts sideways on takeoff | Redo the level-horizon calibration on a flat surface |
| Ctrl+C and the drone stops responding to the script | Known issue: Ctrl+C also stops the MAVSDK server. PX4's failsafe lands it. Stop flights with the RC, not Ctrl+C |

## Pixhawk

| Symptom | Fix |
| --- | --- |
| "Crash dumps present on SD" | In QGroundControl's MAVLink Console: `hardfault_log reset`, `rm /fs/microsd/crashdump*`, `rm /fs/microsd/fault*`, `reboot`. Then restart the DDS agent |
| Won't arm, "horizontal position unstable" | Mocap path not running, or the drone was moved during the preflight check |
