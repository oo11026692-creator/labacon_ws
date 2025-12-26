import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import math

def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

class EncoderOdomPublisher(Node):
    def __init__(self):
        super().__init__("encoder_odom_publisher")
        self.declare_parameter("odom_topic", "/odom/encoder")
        self.declare_parameter("imu_topic", "/imu/data_parsed_cov")
        self.declare_parameter("twist_topic", "/erp42/twist/body")
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("child_frame_id", "base_link")
        self.declare_parameter("publish_tf", False)
        self.declare_parameter("wheel_radius", 0.2701)
        self.declare_parameter("track_width", 0.985)
        self.declare_parameter("wheel_base", 1.040)
        self.declare_parameter("pose_std", [0.05, 0.05, 0.10])
        self.declare_parameter("twist_std", [0.05, 0.05, 0.05])
        self.declare_parameter("pose_unobserved_variance", 1.0)
        self.declare_parameter("twist_unobserved_variance", 1.0)
        self.declare_parameter("twist_is_world_frame", False)
        self.declare_parameter("yaw_offset", 0.0)

        self.odom_topic = self.get_parameter("odom_topic").value
        self.imu_topic = self.get_parameter("imu_topic").value
        self.twist_topic = self.get_parameter("twist_topic").value
        self.frame_id = self.get_parameter("frame_id").value
        self.child_frame_id = self.get_parameter("child_frame_id").value
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.track_width = float(self.get_parameter("track_width").value)
        self.wheel_base = float(self.get_parameter("wheel_base").value)
        self.pose_std = [float(v) for v in self.get_parameter("pose_std").value]
        self.twist_std = [float(v) for v in self.get_parameter("twist_std").value]
        self.twist_is_world_frame = bool(self.get_parameter("twist_is_world_frame").value)
        self.yaw_offset = float(self.get_parameter("yaw_offset").value)
        self.pose_unobserved_var = float(self.get_parameter("pose_unobserved_variance").value)
        self.twist_unobserved_var = float(self.get_parameter("twist_unobserved_variance").value)

        self.imu_sub = self.create_subscription(Imu, self.imu_topic, self.imu_callback, qos_profile_sensor_data)
        self.twist_sub = self.create_subscription(
            TwistWithCovarianceStamped,
            self.twist_topic,
            self.twist_callback,
            qos_profile_sensor_data,
        )
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, qos_profile_system_default)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_time = None

    def imu_callback(self, msg: Imu):
        q = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]
        _, _, yaw = euler_from_quaternion(q)
        self.yaw = normalize_angle(float(yaw + self.yaw_offset))

    def twist_callback(self, msg: TwistWithCovarianceStamped):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_time is None:
            self.last_time = t
            return

        dt = max(1e-6, t - self.last_time)
        self.last_time = t
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        wz = float(msg.twist.twist.angular.z)

        if abs(vx) < 0.01: vx = 0.0
        if abs(vy) < 0.01: vy = 0.0
        if abs(wz) < 0.01: wz = 0.0

        if self.twist_is_world_frame:
            vx_w, vy_w = vx, vy
        else:
            c = math.cos(self.yaw)
            s = math.sin(self.yaw)
            vx_w = c * vx - s * vy
            vy_w = s * vx + c * vy

        self.x += vx_w * dt
        self.y += vy_w * dt

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, self.yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        pose_cov = [0.0] * 36
        pose_cov[0] = max(1e-6, self.pose_std[0] ** 2)
        pose_cov[7] = max(1e-6, self.pose_std[1] ** 2)
        pose_cov[14] = max(1e-6, self.pose_unobserved_var)
        pose_cov[21] = max(1e-6, self.pose_unobserved_var)
        pose_cov[28] = max(1e-6, self.pose_unobserved_var)
        pose_cov[35] = max(1e-6, self.pose_std[2] ** 2)
        odom.pose.covariance = pose_cov

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz

        twist_cov = [0.0] * 36
        twist_cov[0] = max(1e-6, self.twist_std[0] ** 2)
        twist_cov[7] = max(1e-6, self.twist_std[1] ** 2)
        twist_cov[14] = max(1e-6, self.twist_unobserved_var)
        twist_cov[21] = max(1e-6, self.twist_unobserved_var)
        twist_cov[28] = max(1e-6, self.twist_unobserved_var)
        twist_cov[35] = max(1e-6, self.twist_std[2] ** 2)
        odom.twist.covariance = twist_cov

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdomPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
