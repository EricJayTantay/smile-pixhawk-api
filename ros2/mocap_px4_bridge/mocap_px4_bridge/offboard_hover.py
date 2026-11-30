#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleLocalPosition


class OffboardHoverNode(Node):
    def __init__(self):
        super().__init__('offboard_hover')

        # Standard PX4 DDS QoS profile
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers to PX4 uORB topics via MicroXRCEAgent
        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            qos_profile
        )
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos_profile
        )
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos_profile
        )

        # Subscriber to read actual position and heading
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.vehicle_local_position_callback,
            qos_profile
        )

        # State tracking variables
        self.takeoff_x = None
        self.takeoff_y = None
        self.takeoff_yaw = None
        self.current_target_z = 0.0
        self.pos_received = False

        # Target altitude (-1.0 m in NED = 1 meter above origin)
        self.target_hover_altitude = -1.0
        self.ascent_rate = 0.02  # 0.02 m per 100 ms tick = 0.2 m/s ascent rate

        # 10 Hz control loop timer (100 ms interval)
        self.timer_period = 0.1
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.heartbeat_counter = 0

        self.get_logger().info("Offboard Hover Node Initialized. Waiting for local position...")

    def vehicle_local_position_callback(self, msg: VehicleLocalPosition):
        self.pos_received = True
        
        # Lock in takeoff coordinates and yaw only once before arming
        if self.takeoff_x is None and not math.isnan(msg.x):
            self.takeoff_x = float(msg.x)
            self.takeoff_y = float(msg.y)
            self.current_target_z = float(msg.z)
            self.takeoff_yaw = float(msg.heading) if not math.isnan(msg.heading) else float('nan')
            self.get_logger().info(
                f"Locked takeoff reference: x={self.takeoff_x:.2f}, "
                f"y={self.takeoff_y:.2f}, z={self.current_target_z:.2f}, yaw={self.takeoff_yaw:.2f}"
            )

    def timer_callback(self):
        # Wait until PX4 sends valid local position data
        if not self.pos_received or self.takeoff_x is None:
            self.get_logger().warn("Waiting for valid local position from PX4...", throttle_duration_sec=2.0)
            return

        # 1. Stream the 10 Hz Offboard heartbeat
        self.publish_offboard_control_mode()

        # 2. Ramp the altitude target smoothly down to target hover height after engagement
        if self.heartbeat_counter > 10:
            if self.current_target_z > self.target_hover_altitude:
                self.current_target_z -= self.ascent_rate

        # 3. Stream the setpoint (holding locked ground x, y, and yaw)
        self.publish_trajectory_setpoint(
            self.takeoff_x,
            self.takeoff_y,
            self.current_target_z,
            self.takeoff_yaw
        )

        # 4. Engage Offboard mode and Arm after streaming 10 heartbeats (1 second)
        if self.heartbeat_counter == 10:
            self.engage_offboard_mode()
            self.arm()

        if self.heartbeat_counter < 100:
            self.heartbeat_counter += 1

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_control_mode_publisher.publish(msg)

    def publish_trajectory_setpoint(self, x: float, y: float, z: float, yaw: float):
        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        # Position and heading targets
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float(yaw) if (yaw is not None and not math.isnan(yaw)) else float('nan')
        
        # Mask unused fields with NaN so PX4 computes feedforward internally
        msg.velocity = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.jerk = [float('nan'), float('nan'), float('nan')]
        msg.yawspeed = float('nan')
        
        self.trajectory_setpoint_publisher.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = int(command)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_publisher.publish(msg)

    def arm(self):
        self.get_logger().info("Arming vehicle...")
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

    def disarm(self):
        self.get_logger().info("Disarming vehicle...")
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)

    def engage_offboard_mode(self):
        self.get_logger().info("Switching to Offboard Mode...")
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)


def main(args=None):
    rclpy.init(args=args)
    node = OffboardHoverNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt detected. Stopping node...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
