import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64
import json

class EncoderDataExtractor(Node):
    def __init__(self):
        super().__init__('encoder_data_extractor')
        self.subscription = self.create_subscription(
            String,
            '/erp42_status',
            self.status_callback,
            10
        )
        self.publisher = self.create_publisher(Float64, '/fl_encoder_ticks', 10)
        self.get_logger().info('Encoder Data Extractor Node started.')

    def status_callback(self, msg: String):
        try:
            status_data = json.loads(msg.data)
            if 'encoder' in status_data:
                encoder_value = float(status_data['encoder'])
                float_msg = Float64()
                float_msg.data = encoder_value
                self.publisher.publish(float_msg)
        except json.JSONDecodeError as e:
            self.get_logger().error(f'Failed to decode JSON from /erp42_status: {e}')
        except ValueError as e:
            self.get_logger().error(f'Failed to convert encoder value to float: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = EncoderDataExtractor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()