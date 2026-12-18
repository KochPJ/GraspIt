import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

class CameraInfoPublisher(Node):
    def __init__(self):
        super().__init__('camera_info_publisher')

        resolution_x = 1280
        resolution_y = 720

        fx = 651.265475
        fy = 651.265475
        cx = 627.629144
        cy = 360.407377

        dist_coeffs = [-0.053961, 0.041633, 0.001317, -0.000145, 0.0]

        self.pub = self.create_publisher(CameraInfo, 'camera_info', 10)
        timer_period = 1.0  # 10 Hz
        self.timer = self.create_timer(timer_period, lambda: self.publish_info(resolution_x, resolution_y, fx, fy, cx, cy, dist_coeffs))

    def publish_info(self, width, height, fx, fy, cx, cy, dist_coeffs):
        msg = CameraInfo()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_frame'

        msg.width = width
        msg.height = height

        msg.k = [fx, 0.0, cx,
                 0.0, fy, cy,
                 0.0, 0.0, 1.0]

        msg.d = dist_coeffs
        msg.distortion_model = 'plumb_bob'
        msg.r = [1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0,
                 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0,
                 0.0, fy, cy, 0.0,
                 0.0, 0.0, 1.0, 0.0]

        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CameraInfoPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
