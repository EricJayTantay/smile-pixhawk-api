# Emergency stop

1. **RC kill switch: always the primary stop.** Keep a pilot on it for every flight.
2. **Ctrl+C in the flight script:** not reliable in this version. It also stops the MAVSDK server, so the script loses the link and only PX4's offboard-loss failsafe lands the drone. Use the RC instead.
3. **`smile-pixhawk-kill` from a second terminal:** stops the motors in the air (the drone falls).

## Why `smile-pixhawk-kill` needs a second link on the real drone

Only one program can open the Pixhawk's USB port, and the flight script already has it.
mavlink-router shares the one USB link between several programs on the Pi.

## Setting up mavlink-router on the Pi (once)

Build it from https://github.com/mavlink-router/mavlink-router (it is not in Ubuntu 22.04's
package list), then create `/etc/mavlink-router/main.conf`:

```ini
[General]
TcpServerPort = 0

[UartEndpoint pixhawk]
Device = /dev/ttyACM0
Baud = 921600

[UdpEndpoint smile_pixhawk]
Mode = Normal
Address = 127.0.0.1
Port = 14540

[UdpEndpoint kill]
Mode = Normal
Address = 127.0.0.1
Port = 14541
```

Start it with `mavlink-routerd` (or enable its systemd service). Then:

```bash
# flight scripts connect through the router instead of the USB port
python3 examples/02_hover.py --port udpin://0.0.0.0:14540

# second terminal
smile-pixhawk-kill            # defaults to udpin://0.0.0.0:14541
```

In `smile-pixhawk-kill`: Enter = kill motors, `L` + Enter = PX4 Land mode, Ctrl+C = quit.

## Why not ROS 2 for the kill command?

On Humble, `ros2 topic pub --once` can send before DDS discovery finishes, so the message
may never arrive. `smile-pixhawk-kill` connects first and waits,
so the command goes out the moment Enter is pressed.
