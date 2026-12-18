"""Open/close the gripper with the SpaceMouse buttons.

Replaces gurken_moveit/spacemouse_schnappi_listener.py. Listens to sensor_msgs/Joy on
joy_topic and calls <gripper_node>/open or /close when open_button or close_button goes
down. A press is ignored while the previous request is still running.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger


class SpacenavGripperNode(Node):

    def __init__(self):
        super().__init__('spacenav_gripper')
        self.declare_parameter('joy_topic', '/spacenav/joy')
        self.declare_parameter('gripper_node', '/robotiq_gripper')
        self.declare_parameter('open_button', 0)
        self.declare_parameter('close_button', 1)

        ns = self.get_parameter('gripper_node').value.rstrip('/')
        self.cli_open = self.create_client(Trigger, f'{ns}/open')
        self.cli_close = self.create_client(Trigger, f'{ns}/close')
        self.open_button = self.get_parameter('open_button').value
        self.close_button = self.get_parameter('close_button').value

        self.prev_buttons = []
        self.busy = False
        joy_topic = self.get_parameter('joy_topic').value
        self.create_subscription(Joy, joy_topic, self.joy_callback, 10)
        self.get_logger().info(
            f'Listening on {joy_topic}: button {self.open_button} = open, '
            f'button {self.close_button} = close -> {ns}')

    def pressed(self, buttons, index):
        """True only on the message where the button goes from up to down."""
        if index >= len(buttons):
            return False
        was_down = index < len(self.prev_buttons) and self.prev_buttons[index]
        return bool(buttons[index]) and not was_down

    def joy_callback(self, msg: Joy):
        buttons = list(msg.buttons)
        if self.pressed(buttons, self.open_button):
            self.request(self.cli_open, 'open')
        elif self.pressed(buttons, self.close_button):
            self.request(self.cli_close, 'close')
        self.prev_buttons = buttons

    def request(self, client, name):
        if self.busy:
            self.get_logger().info(f'{name} ignored: previous gripper command still running')
            return
        if not client.service_is_ready():
            self.get_logger().warn(f'{name} ignored: {client.srv_name} not available')
            return
        self.busy = True
        self.get_logger().info(f'button -> {name}')
        client.call_async(Trigger.Request()).add_done_callback(lambda f: self.done(f, name))

    def done(self, future, name):
        self.busy = False
        try:
            res = future.result()
            log = self.get_logger().info if res.success else self.get_logger().error
            log(f'{name}: {res.message}')
        except Exception as e:
            self.get_logger().error(f'{name} call failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SpacenavGripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
