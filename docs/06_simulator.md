# Flying smile_pixhawk in the PX4 simulator (SITL)

> 🎥 **Video to add:** a simulation run, e.g. `docs/media/sim_square.mp4`

SITL runs the real PX4 v1.16 firmware on a laptop with a simulated quadcopter.
smile_pixhawk scripts run unchanged with `--sim`.

## What you need

* Ubuntu 22.04 (a native install, WSL2 on Windows, or a Docker container).
* About 15 GB of disk and 1 to 2 hours the first time.

## One-time setup

```bash
git clone --recursive --branch v1.16.1 https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh          # installs the toolchain and Gazebo; reboot afterwards
```

Then install smile_pixhawk on the same machine (`pip install -e ".[plot]"` in the repository root).

## Pick a simulator

| | Gazebo x500 | SIH (no graphics) |
| --- | --- | --- |
| Start | `make px4_sitl gz_x500` | `make px4_sitl sihsim_quadx` |
| Needs | A decent laptop with graphics | Anything, even a Pi or a server |
| You see the drone | Yes, in 3D | No (use `examples/21_live_plot.py`) |
| Hover wobble we measured | (not measured here) | About 15 cm, more than the real drone's 5.6 cm |

Either way the simulated drone is not your Whoop, so SITL checks your script's
logic, paths, the safe box and the failsafes, not tuning.

## Every session

Terminal 1:

```bash
cd PX4-Autopilot
make px4_sitl gz_x500        # or: make px4_sitl sihsim_quadx
```

Terminal 2:

```bash
python3 examples/02_hover.py --sim
```

## Optional: make the simulator use "mocap" like the real drone

By default the simulator positions itself with simulated GPS. The fake-mocap tool
switches it to vision position, like OptiTrack, so you can also practise what
happens when mocap is lost.

```bash
python3 -m smile_pixhawk.tools.sim_mocap --setup    # once: writes EKF2 parameters, then restart SITL
python3 -m smile_pixhawk.tools.sim_mocap            # each session, in its own terminal
```

Stop `sim_mocap` mid-flight to watch the drone land (PX4 lands at once if
`COM_POSCTL_NAVL = 1`; smile_pixhawk reports it and stops commanding).

To go back to GPS: `make px4_sitl ...` after `make distclean`, or set
`EKF2_GPS_CTRL 7`, `EKF2_EV_CTRL 0`, `EKF2_HGT_REF 1` and restart.

## Simulation settings in smile_pixhawk

`--sim` uses `SafetyConfig.for_sim()`: the same ±0.60 m commanded box (so the same
scripts are accepted or refused), but no battery or PX4-parameter checks, a looser
"arrived" tolerance (25 cm), and 0.25 m of extra room before the breach landing
because the simulated drone wobbles more than the real one.

## Emergency stop in SITL

```bash
smile-pixhawk-kill --sim      # connects to SITL's spare MAVLink port (UDP 14030)
```

## Ports used

| Port | Used by |
| --- | --- |
| UDP 14540 | smile_pixhawk scripts (`--sim`) |
| UDP 14550 | QGroundControl, or `sim_mocap` (not both) |
| UDP 14030 | `smile-pixhawk-kill --sim` |
