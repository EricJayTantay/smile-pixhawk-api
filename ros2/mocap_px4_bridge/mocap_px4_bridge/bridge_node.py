import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleOdometry


class MocapPx4Bridge(Node):
    def __init__(self):
        super().__init__('mocap_px4_bridge')

        # Best effort QoS matching PX4 uXRCE-DDS standards
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publisher to PX4
        self.publisher_ = self.create_publisher(
            VehicleOdometry,
            '/fmu/in/vehicle_visual_odometry',
            qos_profile
        )

        # Subscriber to OptiTrack VRPN stream
        self.subscription = self.create_subscription(
            PoseStamped,
            '/vrpn_mocap/drone2/pose',
            self.mocap_callback,
            qos_profile
        )

        self.get_logger().info('OptiTrack to PX4 Bridge Node initialized.')

    def mocap_callback(self, msg: PoseStamped):
        odom = VehicleOdometry()

        # Timestamps in microseconds
        now_us = int(self.get_clock().now().nanoseconds / 1000)
        odom.timestamp = now_us
        odom.timestamp_sample = now_us

        odom.pose_frame = VehicleOdometry.POSE_FRAME_NED

        # Position ENU -> NED
        odom.position[0] = float(msg.pose.position.y)
        odom.position[1] = float(msg.pose.position.x)
        odom.position[2] = float(-msg.pose.position.z)

        # Quaternion ENU -> NED [w, x, y, z]
        odom.q[0] = float(msg.pose.orientation.w)
        odom.q[1] = float(msg.pose.orientation.y)
        odom.q[2] = float(msg.pose.orientation.x)
        odom.q[3] = float(-msg.pose.orientation.z)

        # Fill unused velocity/angular velocity fields with NaNs
        odom.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        odom.velocity = [float('nan'), float('nan'), float('nan')]
        odom.angular_velocity = [float('nan'), float('nan'), float('nan')]

        # Variances
        odom.position_variance = [0.001, 0.001, 0.001]
        odom.orientation_variance = [0.001, 0.001, 0.001]
        odom.velocity_variance = [float('nan'), float('nan'), float('nan')]

        self.publisher_.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = MocapPx4Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
