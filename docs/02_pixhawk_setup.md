# 2. Pixhawk and RC setup

This guide connects the Raspberry Pi to the Pixhawk 6C Mini, sets the PX4 parameters for indoor motion-capture flight, and checks the RC transmitter and kill switch. Do it once per Pixhawk, and again after a firmware update or parameter reset.

> [!WARNING]
> Remove the propellers for everything on this page.

## Contents

1. [Wire TELEM2 to the Pi](#1-wire-telem2-to-the-pi)
2. [Connect USB](#2-connect-usb)
3. [Set PX4 parameters](#3-set-px4-parameters)
4. [Calibrate the level horizon](#4-calibrate-the-level-horizon)
5. [Check the RC and kill switch](#5-check-the-rc-and-kill-switch)

## Connections overview

| Pixhawk port | Pi side | Used for |
| --- | --- | --- |
| **TELEM2** (UART) | GPIO serial, `/dev/ttyAMA0`, 921600 baud | Micro XRCE-DDS: mocap position into PX4 |
| **USB-C** | USB port, `/dev/ttyACM0` | MAVLink for `smile_pixhawk` (MAVSDK) |
| TELEM1 | Telemetry radio | QGroundControl on a laptop |
| RC IN | R9 SX receiver (SBUS) | RC transmitter |

## 1. Wire TELEM2 to the Pi

Connect **three wires only**: TX, RX and ground. TX on one side goes to RX on the other.

| Pixhawk TELEM2 | Raspberry Pi GPIO |
| --- | --- |
| TX (pin 2) | RXD, GPIO15 (physical pin 10) |
| RX (pin 3) | TXD, GPIO14 (physical pin 8) |
| GND (pin 6) | GND (physical pin 6) |

> 📷 **Photo to add:** `docs/media/telem2_wiring.jpg`

> [!CAUTION]
> Do **not** connect the TELEM2 5 V pin to the Pi. Check the pin order against the [Holybro Pixhawk 6C Mini pinout](https://docs.holybro.com/autopilot/pixhawk-6c-mini/pixhawk-6c-mini-ports) before powering up; wire colours vary between cables.

## 2. Connect USB

Connect the Pixhawk's USB-C port to a USB port on the Pi. Use a data cable: charge-only cables are a common cause of "no `/dev/ttyACM0`".

**Check on the Pi:**

```bash
ls /dev/ttyACM0
```

## 3. Set PX4 parameters

Connect QGroundControl (over the telemetry radio or USB), open **Vehicle Setup → Parameters**, and search for each parameter by name. Reboot the Pixhawk after changing them.

### Pi link (uXRCE-DDS on TELEM2)

| Parameter | Value | Why |
| --- | --- | --- |
| `UXRCE_DDS_CFG` | TELEM 2 | Run the DDS client on TELEM2 |
| `SER_TEL2_BAUD` | 921600 | Must match the agent's `-b 921600` |
| `MAV_1_CONFIG` | Disabled (if it was set to TELEM 2) | TELEM2 can't run MAVLink and DDS at once |

### Motion-capture position (EKF2)

| Parameter | Value | Why |
| --- | --- | --- |
| `EKF2_EV_CTRL` | 11 | Fuse vision horizontal position, vertical position and yaw |
| `EKF2_HGT_REF` | Vision (3) | Height comes from mocap, not the barometer |
| `EKF2_GPS_CTRL` | 0 | No GPS indoors |
| `EKF2_MAG_TYPE` | None | Heading comes from mocap, not the compass |
| `EKF2_EVP_NOISE` | 0.02 | OptiTrack is accurate to about 2 cm; higher values make PX4 trust it less. The bridge also reports its own variance (about 3 cm), and PX4 uses the larger of the two, so values below about 0.03 make no further difference |

### Indoor safety

| Parameter | Value | Why |
| --- | --- | --- |
| `MPC_XY_VEL_MAX` | 1.0 | PX4's default of 12 m/s is for outdoors |
| `COM_OF_LOSS_T` | 0.5 | Failsafe 0.5 s after the script stops sending setpoints |
| `COM_OBL_RC_ACT` | Land | What to do when offboard is lost |
| `COM_POSCTL_NAVL` | 1 | Land, rather than drift in Altitude mode, if mocap is lost in Position mode |
| `MPC_LAND_SPEED` | 0.4 | Gentler landings |
| `BAT1_V_EMPTY` | 3.5 | Avoids false low-battery landings |

> The library's preflight check (`python3 examples/01_check_status.py`) reports `[WARN]` for several of these if they're not set.

## 4. Calibrate the level horizon

With mocap, PX4 gets position and yaw from the cameras, but **roll and pitch still come only from the Pixhawk's IMU**. If the IMU thinks "level" is slightly tilted, the drone drifts sideways on takeoff.

1. Put the drone on a flat, level surface.
2. In QGroundControl, open **Vehicle Setup → Sensors → Level Horizon** and follow the prompts.

## 5. Check the RC and kill switch

The radio chain is: FrSky Taranis → external R9 module → R9 SX receiver → SBUS → Pixhawk RC IN. Registering and binding the receiver is a one-time job covered in the separate **FrSky R9 SX setup** guide. Here we only check that it works.

### Power order

- **On:** transmitter first (throttle down), then the drone battery.
- **Off:** drone battery first, then the transmitter.

The R9 SX LED goes solid or flashing green when linked, and red when the transmitter is off.

### Switch assignments

| Channel | Switch role | Positions |
| --- | --- | --- |
| CH5 | Flight mode | Low: Stabilized · Middle: **Position** · High: **Offboard** |
| CH7 | Emergency kill switch | Stops the motors instantly |

To find the physical switches, open QGroundControl **Vehicle Setup → Flight Modes** and flip switches until the CH5 and CH7 bars move. On the Taranis, the **MIXER** page shows which switch drives each channel. Label them with tape.

> The kill switch must be a 2-position latching switch (such as SF), not the spring-loaded momentary SH switch.

### Props-off tests (do these every session)

1. **Sticks:** in **Vehicle Setup → Radio**, roll, pitch and yaw should sit in the middle (about 1500) with the sticks centred, and follow the sticks.
2. **Mode switch:** QGroundControl highlights Stabilized, Position and Offboard in turn.
3. **Kill switch:** arm, flip the kill switch, and the motors stop. It must also refuse to arm while engaged.
4. **RC loss:** turn the transmitter off. QGroundControl must report RC lost (not frozen values). The receiver failsafe must be set to **No Pulse**, not Hold.

If channels don't move in QGroundControl, see [Troubleshooting → RC](05_troubleshooting.md#rc).

Next: [Flying](03_flying.md).
