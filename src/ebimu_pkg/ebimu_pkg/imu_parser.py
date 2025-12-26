
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Imu
import math
import numpy as np

# 데이터 필드의 인덱스 (첫 필드를 무시한 후의 인덱스)
IDX_ACCEL_X = 0
IDX_ACCEL_Y = 1
IDX_ACCEL_Z = 2
IDX_GYRO_X = 3
IDX_GYRO_Y = 4
IDX_GYRO_Z = 5
# Re-enabling sensor's quaternion for stability
IDX_QUAT_X = 6
IDX_QUAT_Y = 7
IDX_QUAT_Z = 8
IDX_QUAT_W = 9

class ImuParser(Node):

    def __init__(self):
        super().__init__('imu_parser')
        
        # --- State Variables ---
        # self.current_orientation = np.array([0.0, 0.0, 0.0, 1.0]) # No longer needed
        self.last_time = None

        # --- ROS2 Subscriptions & Publishers ---
        self.subscription = self.create_subscription(
            String,
            'ebimu_data',
            self.listener_callback,
            10)
        self.publisher = self.create_publisher(Imu, 'imu/data_parsed', 10)
        self.get_logger().info("IMU Parser (Quaternion) started.")

    def listener_callback(self, msg):
        try:
            _, data_part = msg.data.split(',', 1)
            parts = data_part.split(',')

            # We now need at least 10 values for the quaternion
            if len(parts) < 10:
                self.get_logger().warn(f"Incomplete data packet for quaternion: {msg.data}")
                return

            # --- Construct Imu Message ---
            imu_msg = Imu()
            imu_msg.header.stamp = self.get_clock().now().to_msg()
            imu_msg.header.frame_id = 'imu_link'

            # --- Use pre-calculated Quaternion from sensor ---
            # EBIMU Device Frame: X-Fwd, Y-Right, Z-Up
            # ROS ENU Frame: X-East, Y-North, Z-Up
            # Mapping: (X_dev, Y_dev, Z_dev) -> (Y_enu, X_enu, Z_enu)
            q_x_dev = float(parts[IDX_QUAT_X])
            q_y_dev = float(parts[IDX_QUAT_Y])
            q_z_dev = float(parts[IDX_QUAT_Z])
            q_w_dev = float(parts[IDX_QUAT_W])

            imu_msg.orientation.x = q_y_dev # EBIMU Y (Right) -> ROS ENU X (East)
            imu_msg.orientation.y = q_x_dev # EBIMU X (Forward) -> ROS ENU Y (North)
            imu_msg.orientation.z = q_z_dev # EBIMU Z (Up) -> ROS ENU Z (Up)
            imu_msg.orientation.w = q_w_dev # W component remains

            # Normalize the quaternion as a safety measure
            norm = np.sqrt(imu_msg.orientation.x**2 + imu_msg.orientation.y**2 + imu_msg.orientation.z**2 + imu_msg.orientation.w**2)
            if norm > 1e-6:
                imu_msg.orientation.x /= norm
                imu_msg.orientation.y /= norm
                imu_msg.orientation.z /= norm
                imu_msg.orientation.w /= norm
            else:
                imu_msg.orientation.x = 0.0
                imu_msg.orientation.y = 0.0
                imu_msg.orientation.z = 0.0
                imu_msg.orientation.w = 1.0

            # --- Gyroscope Data (in radians/sec) ---
            # Mapping: (gx_dev, gy_dev, gz_dev) -> (gy_enu, gx_enu, gz_enu)
            gyro_x_dev = np.deg2rad(float(parts[IDX_GYRO_X]))
            gyro_y_dev = np.deg2rad(float(parts[IDX_GYRO_Y]))
            gyro_z_dev = np.deg2rad(float(parts[IDX_GYRO_Z]))
            imu_msg.angular_velocity.x = gyro_y_dev # EBIMU Y (Right) -> ROS ENU X (East)
            imu_msg.angular_velocity.y = gyro_x_dev # EBIMU X (Forward) -> ROS ENU Y (North)
            imu_msg.angular_velocity.z = gyro_z_dev # EBIMU Z (Up) -> ROS ENU Z (Up)

            # --- Accelerometer Data (in m/s^2) ---
            # Mapping: (ax_dev, ay_dev, az_dev) -> (ay_enu, ax_enu, az_enu)
            accel_scale = 0.1
            accel_x_dev = float(parts[IDX_ACCEL_X]) * accel_scale
            accel_y_dev = float(parts[IDX_ACCEL_Y]) * accel_scale
            accel_z_dev = float(parts[IDX_ACCEL_Z]) * accel_scale
            imu_msg.linear_acceleration.x = accel_y_dev # EBIMU Y (Right) -> ROS ENU X (East)
            imu_msg.linear_acceleration.y = accel_x_dev # EBIMU X (Forward) -> ROS ENU Y (North)
            imu_msg.linear_acceleration.z = accel_z_dev # EBIMU Z (Up) -> ROS ENU Z (Up)
            
            # --- Covariances (Using provided values) ---
            imu_msg.orientation_covariance = [
                1.2e-5, 0.0, 0.0,
                0.0, 1.2e-5, 0.0,
                0.0, 0.0, 7.6e-5
            ]
            imu_msg.angular_velocity_covariance = [
                3e-6, 0.0, 0.0,
                0.0, 3e-6, 0.0,
                0.0, 0.0, 3e-6
            ]
            imu_msg.linear_acceleration_covariance = [
                0.01, 0.0, 0.0,
                0.0, 0.01, 0.0,
                0.0, 0.0, 0.01
            ]

            self.publisher.publish(imu_msg)

        except (ValueError, IndexError) as e:
            self.get_logger().error(f'Failed to parse IMU data: "{msg.data}". Error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = ImuParser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
