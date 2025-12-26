import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import String
import serial
import sys

class EbimuPublisher(Node):

    def __init__(self):
        super().__init__('ebimu_publisher')
        
        # Declare parameters with default values
        self.declare_parameter(
            'serial_port',
            '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0001-if00-port0'
        )
        self.declare_parameter('baud_rate', 921600)

        # Get parameters
        comport_num = self.get_parameter('serial_port').get_parameter_value().string_value
        comport_baudrate = self.get_parameter('baud_rate').get_parameter_value().integer_value
        
        # --- Serial Port Initialization ---
        try:
            self.ser = serial.Serial(port=comport_num, baudrate=comport_baudrate, timeout=1.0)
            self.get_logger().info(f"Successfully opened serial port: {comport_num} at {comport_baudrate} bps")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open serial port {comport_num}. Error: {e}")
            self.get_logger().error("Please check port name, permissions (sudo chmod 666 ...), and hardware connection.")
            sys.exit(1)

        # --- ROS2 Publisher and Timer ---
        qos_profile = QoSProfile(depth=10)
        self.publisher = self.create_publisher(String, 'ebimu_data', qos_profile)
        # Using a slightly longer timer period for stability
        timer_period = 0.001  # seconds (1000 Hz)
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info(f"Publisher started. Publishing raw data to /ebimu_data")

    def timer_callback(self):
        try:
            ser_data = self.ser.readline()
            if ser_data:
                msg = String()
                # Strip whitespace and decode
                msg.data = ser_data.decode('utf-8').strip()
                self.publisher.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Error while reading from serial port: {e}")

    def on_shutdown(self):
        self.get_logger().info("Shutting down node and closing serial port.")
        if hasattr(self, 'ser') and self.ser.is_open:
            self.ser.close()

def main(args=None):
    rclpy.init(args=args)
    node = EbimuPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.on_shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
