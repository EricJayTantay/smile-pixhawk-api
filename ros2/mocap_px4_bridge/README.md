# mocap_px4_bridge (ROS 2, Python)

Forwards the drone's OptiTrack pose to PX4 so EKF2 can use it as its position and heading source.

```
/vrpn_mocap/drone2/pose  (geometry_msgs/PoseStamped, ENU)
        │  bridge_node
        ▼
/fmu/in/vehicle_visual_odometry  (px4_msgs/VehicleOdometry, NED)
```

Run it with `ros2 run mocap_px4_bridge bridge_node` (see [Flying](../../docs/03_flying.md)).

## What it does

- **Topics:** subscribes to `/vrpn_mocap/drone2/pose` and publishes `/fmu/in/vehicle_visual_odometry`, both with best-effort, depth-1 QoS to match PX4's uXRCE-DDS client. The mocap topic is set in `bridge_node.py`. If the Motive rigid body is renamed, change it there and rebuild.
- **Frames:** converts ENU to NED: `x_ned = y`, `y_ned = x`, `z_ned = -z`, and the quaternion `[w, y, x, -z]`.
- **Timestamps:** set from the Pi's clock when each pose arrives.
- **Uncertainty:** reports a position and orientation variance of 0.001 (about 3 cm / 1.8°). Velocity fields are NaN (not provided).

## Other nodes in this package

| Node | What it is |
| --- | --- |
| `offboard_hover` | Early ROS 2 offboard hover test, used before `smile_pixhawk` existed |
| `offboard_hover_baseline` | Simpler baseline version of the same test |

Students should use `smile_pixhawk` instead; these are kept for reference.

## Credits

Written by the SysteMs & InteLligEnce (SMILE) Laboratory, San Diego State University.

## Build

From a colcon workspace with `px4_msgs` (see [Pi setup § 10](../../docs/01_pi_setup.md#10-build-px4_msgs-and-mocap_px4_bridge)):

```bash
colcon build --packages-select mocap_px4_bridge
```
