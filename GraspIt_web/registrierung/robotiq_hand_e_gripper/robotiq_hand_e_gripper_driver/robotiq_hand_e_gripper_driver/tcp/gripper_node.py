"""ROS 2 driver for a Robotiq Hand-E reached through the URCap socket on the UR controller.

Services (std_srvs/Trigger), under the node name (default /robotiq_gripper):
  ~/open      move to open_position
  ~/close     move to close_position (stops early on an object)
  ~/activate  (re-)activate, clears faults

Topics:
  ~/position_cmd   std_msgs/Float32 in   0.0 = open_position, 1.0 = close_position
  ~/position       std_msgs/Float32 out  raw gripper position, 0 = fully open, 255 = fully closed
  ~/is_active, ~/is_open, ~/is_closed, ~/object_detected   std_msgs/Bool out

Compatibility with the RS485 driver (what the data_acquisition GUI talks to):
  /Robotiq2FGripperRobotOutputSrv   robotiq_hand_e_gripper_interfaces/srv, r_* registers in
  /Robotiq2FGripperRobotInputSrv    g_* registers out
  /Robotiq2FGripperRobotInputMsg    g_* registers, published at status_rate
Positions there are on a 0..255 scale where 0 = open_position and 255 = close_position,
so clients written for "0 = fully open, 255 = fully closed" respect the configured range.
Speed and force are passed through as sent. r_gto=0 freezes the fingers.

open_position, close_position, speed and force are read on every command, so
`ros2 param set /robotiq_gripper close_position 200` takes effect on the next close.
"""

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger

from robotiq_hand_e_gripper_interfaces.msg import Robotiq2FGripperRobotInput as InputMsg
from robotiq_hand_e_gripper_interfaces.srv import (
    Robotiq2FGripperRobotInput as InputSrv,
    Robotiq2FGripperRobotOutput as OutputSrv,
)

from robotiq_hand_e_gripper_driver.tcp.robotiq_socket import ObjectStatus, RobotiqSocketGripper

# How close (raw units) the gripper must be to a target to count as open/closed.
POSITION_TOLERANCE = 3


class GripperNode(Node):

    def __init__(self):
        super().__init__('robotiq_gripper')

        self.declare_parameter('host', '192.168.12.180')
        self.declare_parameter('port', 63352)
        self.declare_parameter('open_position', 155)   # 0 = fully open
        self.declare_parameter('close_position', 255)  # 255 = fully closed
        self.declare_parameter('speed', 255)
        self.declare_parameter('force', 100)
        self.declare_parameter('status_rate', 10.0)
        self.declare_parameter('reconnect_period', 2.0)

        self.gripper = RobotiqSocketGripper()

        # Commands (and connecting) run one at a time; status polling runs alongside them.
        # The socket client serialises the actual requests.
        self.cmd_group = MutuallyExclusiveCallbackGroup()
        self.status_group = MutuallyExclusiveCallbackGroup()
        # RS485-compatible services: never blocked by a running open/close.
        self.compat_group = ReentrantCallbackGroup()

        self.pub_position = self.create_publisher(Float32, '~/position', 10)
        self.pub_active = self.create_publisher(Bool, '~/is_active', 10)
        self.pub_open = self.create_publisher(Bool, '~/is_open', 10)
        self.pub_closed = self.create_publisher(Bool, '~/is_closed', 10)
        self.pub_object = self.create_publisher(Bool, '~/object_detected', 10)

        self.create_service(Trigger, '~/open', self.handle_open, callback_group=self.cmd_group)
        self.create_service(Trigger, '~/close', self.handle_close, callback_group=self.cmd_group)
        self.create_service(Trigger, '~/activate', self.handle_activate, callback_group=self.cmd_group)
        self.create_subscription(Float32, '~/position_cmd', self.handle_position_cmd, 10,
                                 callback_group=self.cmd_group)

        self.create_service(OutputSrv, '/Robotiq2FGripperRobotOutputSrv', self.handle_compat_output,
                            callback_group=self.compat_group)
        self.create_service(InputSrv, '/Robotiq2FGripperRobotInputSrv', self.handle_compat_input,
                            callback_group=self.compat_group)
        self.pub_compat = self.create_publisher(InputMsg, '/Robotiq2FGripperRobotInputMsg', 10)

        self.create_timer(self.param('reconnect_period'), self.ensure_connected,
                          callback_group=self.cmd_group)
        self.create_timer(1.0 / self.param('status_rate'), self.publish_status,
                          callback_group=self.status_group)

        self.get_logger().info(
            f"Gripper at {self.param('host')}:{self.param('port')} | "
            f"open_position={self.param('open_position')} close_position={self.param('close_position')} "
            f"speed={self.param('speed')} force={self.param('force')}")
        if self.param('open_position') >= self.param('close_position'):
            self.get_logger().warn('open_position >= close_position: open and close are swapped or equal')

    def param(self, name):
        return self.get_parameter(name).value

    # --- connection ----------------------------------------------------------

    def ensure_connected(self):
        if self.gripper.connected:
            return
        host, port = self.param('host'), self.param('port')
        try:
            self.gripper.connect(host, port)
            self.gripper.activate()
            self.get_logger().info(f'Connected to gripper at {host}:{port}, active')
        except Exception as e:  # robot off, URCap not running, network down...
            self.gripper.disconnect()
            self.get_logger().warn(f'Gripper not reachable at {host}:{port} ({e}), retrying',
                                   throttle_duration_sec=30.0)

    # --- commands ------------------------------------------------------------

    def _move(self, target, response, name):
        if not self.gripper.connected:
            response.success, response.message = False, 'not connected to gripper'
            return response
        try:
            pos, obj = self.gripper.move_and_wait(target, self.param('speed'), self.param('force'))
            response.success = True
            response.message = f'{name}: position {pos} ({obj.name})'
            self.get_logger().info(response.message)
        except Exception as e:
            response.success, response.message = False, f'{name} failed: {e}'
            self.get_logger().error(response.message)
        return response

    def handle_open(self, request, response):
        return self._move(self.param('open_position'), response, 'open')

    def handle_close(self, request, response):
        return self._move(self.param('close_position'), response, 'close')

    def handle_activate(self, request, response):
        try:
            if not self.gripper.connected:
                self.gripper.connect(self.param('host'), self.param('port'))
            self.gripper.activate()
            response.success, response.message = True, 'gripper active'
        except Exception as e:
            response.success, response.message = False, f'activation failed: {e}'
        self.get_logger().info(response.message)
        return response

    def handle_position_cmd(self, msg):
        if not self.gripper.connected:
            return
        lo, hi = self.param('open_position'), self.param('close_position')
        frac = max(0.0, min(1.0, msg.data))
        try:
            self.gripper.move(round(lo + frac * (hi - lo)), self.param('speed'), self.param('force'))
        except Exception as e:
            self.get_logger().error(f'position command failed: {e}')

    # --- RS485-compatible interface -------------------------------------------

    def to_raw(self, value):
        """0..255 compat scale -> raw position within [open_position, close_position]."""
        lo, hi = self.param('open_position'), self.param('close_position')
        return round(lo + max(0, min(255, value)) / 255.0 * (hi - lo))

    def to_compat(self, raw):
        """Raw position -> 0..255 compat scale (0 = open_position, 255 = close_position)."""
        lo, hi = self.param('open_position'), self.param('close_position')
        if hi == lo:
            return 0
        return max(0, min(255, round((raw - lo) / (hi - lo) * 255)))

    def handle_compat_output(self, request, response):
        if not self.gripper.connected:
            self.get_logger().warn('Robotiq2FGripperRobotOutputSrv: not connected to gripper')
            return response
        try:
            if request.r_act == 0:
                self.get_logger().warn('Robotiq2FGripperRobotOutputSrv: r_act=0 (reset) ignored')
            elif request.r_gto == 0:
                self.gripper.stop()
                self.get_logger().info('compat: stop')
            else:
                target = self.gripper.move(self.to_raw(request.r_pr), request.r_sp, request.r_fr)
                self.get_logger().info(f'compat: r_pr={request.r_pr} -> position {target} '
                                       f'(speed {request.r_sp}, force {request.r_fr})')
        except Exception as e:
            self.get_logger().error(f'Robotiq2FGripperRobotOutputSrv failed: {e}')
        return response

    def fill_compat(self, msg, regs):
        msg.g_act, msg.g_gto, msg.g_sta = regs['ACT'], regs['GTO'], regs['STA']
        msg.g_obj, msg.g_flt = regs['OBJ'], regs['FLT']
        msg.g_pr, msg.g_po = self.to_compat(regs['PRE']), self.to_compat(regs['POS'])
        msg.g_cu = 0  # motor current is not available over the URCap socket
        return msg

    def handle_compat_input(self, request, response):
        if not self.gripper.connected:
            return response
        try:
            return self.fill_compat(response, self.gripper.registers())
        except Exception as e:
            self.get_logger().error(f'Robotiq2FGripperRobotInputSrv failed: {e}', throttle_duration_sec=5.0)
            return response

    # --- status --------------------------------------------------------------

    def publish_status(self):
        if not self.gripper.connected:
            self.pub_active.publish(Bool(data=False))
            return
        try:
            regs = self.gripper.registers()
        except Exception as e:
            self.get_logger().error(f'status read failed: {e}', throttle_duration_sec=5.0)
            return
        pos, obj = regs['POS'], ObjectStatus(regs['OBJ'])
        active = regs['STA'] == 3
        self.pub_compat.publish(self.fill_compat(InputMsg(), regs))
        self.pub_position.publish(Float32(data=float(pos)))
        self.pub_active.publish(Bool(data=active))
        self.pub_open.publish(Bool(data=pos <= self.param('open_position') + POSITION_TOLERANCE))
        self.pub_closed.publish(Bool(data=pos >= self.param('close_position') - POSITION_TOLERANCE))
        self.pub_object.publish(Bool(data=obj in (ObjectStatus.STOPPED_OUTER_OBJECT,
                                                  ObjectStatus.STOPPED_INNER_OBJECT)))


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.gripper.disconnect()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
