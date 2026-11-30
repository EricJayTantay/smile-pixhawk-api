# 1. Raspberry Pi setup

This guide takes a Raspberry Pi 4 Model B from a blank SD card to a companion computer that can forward motion-capture data to PX4 and run the SMILE Pixhawk API. It takes about 1–2 hours, most of it waiting for installs.

**You need:** a Raspberry Pi 4 Model B, a microSD card (32 GB or more), a monitor, keyboard and micro-HDMI cable for the first boot, and a laptop on the same network as the Pi.

Throughout this guide, replace:

| Placeholder | Meaning |
| --- | --- |
| `<user>` | The username you create on the Pi |
| `<PI_IP>` | The Pi's IP address (step 3) |

## Contents

1. [Flash Ubuntu](#1-flash-ubuntu)
2. [First boot and network](#2-first-boot-and-network)
3. [Find the Pi's IP address](#3-find-the-pis-ip-address)
4. [Enable SSH](#4-enable-ssh)
5. [Update the system](#5-update-the-system)
6. [Install ROS 2 Humble](#6-install-ros-2-humble)
7. [Install vrpn_mocap](#7-install-vrpn_mocap)
8. [Enable the UART for TELEM2](#8-enable-the-uart-for-telem2)
9. [Build the Micro XRCE-DDS Agent](#9-build-the-micro-xrce-dds-agent)
10. [Build px4_msgs and mocap_px4_bridge](#10-build-px4_msgs-and-mocap_px4_bridge)
11. [Install the SMILE Pixhawk API](#11-install-the-smile-pixhawk-api)
12. [Check everything](#12-check-everything)

---

## 1. Flash Ubuntu

1. Install [Raspberry Pi Imager](https://www.raspberrypi.com/software/) on your laptop.
2. Choose **Raspberry Pi 4** as the device.
3. Under **Other general-purpose OS → Ubuntu**, choose **Ubuntu 22.04.5 LTS Desktop (64-bit)**.

   > ROS 2 Humble targets Ubuntu 22.04. Do not use 24.04.
4. Choose your SD card and write it.

## 2. First boot and network

1. Put the SD card in the Pi, connect the monitor and keyboard, and power it on.
2. Follow the Ubuntu setup screens: language, keyboard, user name and password.
3. Connect to Wi-Fi. Use the **same network as your laptop**, so you can SSH in later.

   > On a guest network such as SDSU_Guest, devices can usually reach out but not accept incoming connections from other devices. This is why the motion-capture connection later uses `tcp://`.

## 3. Find the Pi's IP address

In a terminal on the Pi:

```bash
hostname -I
```

The first address is `<PI_IP>`. Write it down.

> The address can change between sessions (DHCP). If SSH stops connecting, check it again with `hostname -I`.

## 4. Enable SSH

On the Pi:

```bash
sudo apt update
sudo apt install -y openssh-server
sudo systemctl enable --now ssh
sudo systemctl status ssh      # should say "active (running)"; press q to quit
```

From your laptop:

```bash
ssh <user>@<PI_IP>
```

The first time, type `yes` to trust the Pi, then enter its password. **From here on, you can do everything over SSH** and disconnect the monitor.

## 5. Update the system

```bash
sudo apt update
sudo apt upgrade -y
sudo reboot
```

SSH back in after the reboot.

## 6. Install ROS 2 Humble

This adds the ROS 2 package repository and installs the base packages (no GUI tools, which the Pi doesn't need). Run it as one block:

```bash
sudo apt update && \
sudo apt install -y curl gnupg lsb-release software-properties-common && \
sudo add-apt-repository -y universe && \
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
     -o /usr/share/keyrings/ros-archive-keyring.gpg && \
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
     | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null && \
sudo apt update && \
sudo apt install -y ros-humble-ros-base python3-colcon-common-extensions && \
(grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc || echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc) && \
source /opt/ros/humble/setup.bash
```

**Check:**

```bash
echo $ROS_DISTRO     # humble
ros2 --help          # prints the ros2 command list
```

## 7. Install vrpn_mocap

`vrpn_mocap` receives the drone's pose from OptiTrack Motive and publishes it as a ROS 2 topic.

```bash
sudo apt update && \
sudo apt install -y ros-humble-vrpn-mocap && \
source /opt/ros/humble/setup.bash
```

**Check:**

```bash
ros2 pkg list | grep vrpn    # vrpn_mocap
```

## 8. Enable the UART for TELEM2

The Pixhawk's TELEM2 port connects to the Pi's GPIO serial pins (wiring is in [Pixhawk setup](02_pixhawk_setup.md#1-wire-telem2-to-the-pi)). The Pi 4 normally gives its good UART (PL011) to Bluetooth and leaves the GPIO pins on the weaker "mini UART", which can't hold 921600 baud reliably. This step swaps them.

1. Edit the boot config:

   ```bash
   sudo nano /boot/firmware/config.txt
   ```

2. Add these lines at the end, then save (`Ctrl+O`, `Enter`) and exit (`Ctrl+X`):

   ```
   enable_uart=1
   dtoverlay=miniuart-bt
   ```

3. Stop Linux from using that UART as a login console. Open:

   ```bash
   sudo nano /boot/firmware/cmdline.txt
   ```

   If the single line contains `console=serial0,115200` (or `console=ttyAMA0,...`), delete just that part, keeping everything else on one line, and save. On Ubuntu 22.04 it is usually not there (the lab Pi only has `console=tty1`, which is fine), so this is just a check.

4. Let your user open serial ports without `sudo`, then reboot:

   ```bash
   sudo usermod -aG dialout $USER
   sudo reboot
   ```

**Check** (after SSHing back in):

```bash
ls -l /dev/ttyAMA0    # exists
groups                # includes dialout
```

## 9. Build the Micro XRCE-DDS Agent

The agent carries ROS 2 topics over the serial link to PX4's uXRCE-DDS client. It is built from source, following the [PX4 uXRCE-DDS guide](https://docs.px4.io/v1.16/en/middleware/uxrce_dds.html).

```bash
sudo apt install -y git cmake build-essential
cd ~
git clone -b v3.0.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make            # takes 10–20 minutes on a Pi 4
sudo make install
sudo ldconfig /usr/local/lib/
```

> v3.0.2 is the version running on the lab Pi with PX4 v1.16.1.

**Check:**

```bash
which MicroXRCEAgent    # /usr/local/bin/MicroXRCEAgent
```

## 10. Build px4_msgs and mocap_px4_bridge

`mocap_px4_bridge` (our Python node, in [`ros2/mocap_px4_bridge`](../ros2/mocap_px4_bridge/README.md)) converts the OptiTrack pose into PX4's frame and publishes `/fmu/in/vehicle_visual_odometry`. It needs `px4_msgs`, the ROS 2 message definitions, which **must match the PX4 version** on the Pixhawk (v1.16).

```bash
mkdir -p ~/mocap_ws/src
cd ~/mocap_ws/src
git clone -b release/1.16 https://github.com/PX4/px4_msgs.git
cp -r ~/smile-pixhawk-api/ros2/mocap_px4_bridge .   # our bridge (needs the repo from step 11)
cd ~/mocap_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install    # px4_msgs takes a while on a Pi
```

> Our bridge is a custom Python node, kept in this repository under `ros2/mocap_px4_bridge/`. Do step 11 (get the repository onto the Pi) before this step.

> **Lab Pi note:** on the original lab Pi, `px4_msgs` was built in a separate workspace at `~` (installed in `~/install`), so the lab Pi's terminals also run `source ~/install/setup.bash` before `~/mocap_ws`. A new Pi set up with the layout above only needs `~/mocap_ws`.

**Check:**

```bash
source ~/mocap_ws/install/setup.bash
ros2 pkg list | grep -E "px4_msgs|mocap_px4_bridge"
```

## 11. Install the SMILE Pixhawk API

The Pi's system `pip`/`setuptools` is too old to `pip install` the library as a package, and upgrading setuptools can break ROS 2's `colcon`. So it runs straight from the repository folder through `PYTHONPATH`.

1. Get the repository onto the Pi, either by cloning it on the Pi:

   ```bash
   git clone <repository URL> ~/smile-pixhawk-api
   ```

   or by copying it from your laptop:

   ```bash
   rsync -av --exclude .venv --exclude flight_logs ./smile-pixhawk-api <user>@<PI_IP>:~/
   ```

   (On Windows without `rsync`, use `scp -r smile-pixhawk-api <user>@<PI_IP>:~/`.)

2. **On the Pi:**

   ```bash
   sudo apt install -y python3-pip
   python3 -m pip install --user mavsdk-grpc
   echo 'export PYTHONPATH=$HOME/smile-pixhawk-api:$PYTHONPATH' >> ~/.bashrc
   source ~/.bashrc
   ```

**Check:**

```bash
python3 -c "import smile_pixhawk, mavsdk_grpc; print('ok')"
```

> With this setup, the `smile-pixhawk-preflight` and `smile-pixhawk-kill` shortcuts are not installed. Use `python3 -m smile_pixhawk.tools.preflight` and `python3 -m smile_pixhawk.tools.kill` instead.

## 12. Check everything

| Check | Command | Expect |
| --- | --- | --- |
| ROS 2 | `echo $ROS_DISTRO` | `humble` |
| vrpn_mocap | `ros2 pkg list \| grep vrpn` | `vrpn_mocap` |
| UART | `ls /dev/ttyAMA0` | file exists |
| Serial permission | `groups` | includes `dialout` |
| XRCE agent | `which MicroXRCEAgent` | a path |
| Bridge | `ros2 pkg list \| grep mocap_px4_bridge` (after sourcing `~/mocap_ws`) | `mocap_px4_bridge` |
| smile_pixhawk | `python3 -c "import smile_pixhawk"` | no error |

Next: [Pixhawk and RC setup](02_pixhawk_setup.md).
