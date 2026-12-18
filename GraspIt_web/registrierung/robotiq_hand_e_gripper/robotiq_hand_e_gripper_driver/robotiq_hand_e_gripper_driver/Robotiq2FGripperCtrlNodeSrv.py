#!/usr/bin/env python

import rclpy
from rclpy.node import Node
import numpy as np
import time

from robotiq_hand_e_gripper_interfaces.srv import Robotiq2FGripperRobotInput as inputSrv
from robotiq_hand_e_gripper_interfaces.srv import Robotiq2FGripperRobotOutput as outputSrv


class RobotiqCGripperSrv(Node):
    def __init__(self):
        super().__init__('Robotiq2FGripperCtrlNodeSrv')
        self.cur_status = None

        self.cli_status = self.create_client(
            inputSrv, 'Robotiq2FGripperRobotInputSrv')
        while not self.cli_status.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('status service not available, waiting again...')
        self.req_status = inputSrv.Request()

        self.cli_command = self.create_client(
            outputSrv, 'Robotiq2FGripperRobotOutputSrv')
        while not self.cli_command.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req_command = outputSrv.Request()

    def update_status(self):
        self.future = self.cli_status.call_async(self.req_status)
        rclpy.spin_until_future_complete(self, self.future)
        self.cur_status = self.future.result()

    def send_command(self):
        self.future = self.cli_command.call_async(self.req_command)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()

    def wait_for_connection(self, timeout=-1):
        time.sleep(0.1)
        start_time = rclpy.time.Time()
        while rclpy.ok():
            if (timeout >= 0. and rclpy.time.Time() - start_time > timeout):
                return False
            self.update_status()
            if self.cur_status is not None:
                return True
            time.sleep(0.1)
        return False

    def is_ready(self):
        self.update_status()
        return self.cur_status.g_sta == 3 and self.cur_status.g_act == 1

    def is_reset(self):
        self.update_status()
        return self.cur_status.g_sta == 0 or self.cur_status.g_act == 0

    def is_moving(self):
        self.update_status()
        return self.cur_status.g_gto == 1 and self.cur_status.g_obj == 0

    def is_stopped(self):
        self.update_status()
        return self.cur_status.g_obj != 0

    def object_detected(self):
        self.update_status()
        return self.cur_status.g_obj == 1 or self.cur_status.g_obj == 2

    def get_fault_status(self):
        self.update_status()
        return self.cur_status.g_flt

    def get_pos(self):
        self.update_status()
        po = self.cur_status.g_po
        return np.clip(0.087/(13.-230.)*(po-230.), 0, 0.087)

    def get_req_pos(self):
        self.update_status()
        pr = self.cur_status.g_pr
        return np.clip(0.087/(13.-230.)*(pr-230.), 0, 0.087)

    def is_closed(self):
        self.update_status()
        return self.cur_status.g_po >= 230

    def is_opened(self):
        self.update_status()
        return self.cur_status.g_po <= 13

    # In mA
    def get_current(self):
        self.update_status()
        return self.cur_status.g_cu * 0.1

    # If timeout is negative, wait forever
    def wait_until_stopped(self, timeout=-1):
        start_time = rclpy.time.Time()
        while rclpy.ok():
            if (timeout >= 0. and rclpy.time.Time() - start_time > timeout) or self.is_reset():
                return False
            if self.is_stopped():
                return True
            time.sleep(0.03)
        return False

    def wait_until_moving(self, timeout=-1):
        start_time = rclpy.time.Time()
        while rclpy.ok():
            if (timeout >= 0. and rclpy.time.Time() - start_time > timeout) or self.is_reset():
                return False
            if not self.is_stopped():
                return True
            time.sleep(0.03)
        return False

    def reset(self):
        self.req_command.r_act = 0
        self.send_command()

    def activate(self, timeout=-1):
        self.req_command.r_act = 1
        self.req_command.r_gto = 1
        self.req_command.r_pr = 0
        self.req_command.r_sp = 255
        self.req_command.r_fr = 150
        self.send_command()
        start_time = rclpy.time.Time()
        while rclpy.ok():
            if timeout >= 0. and rclpy.time.Time() - start_time > timeout:
                return False
            if self.is_ready():
                return True
            time.sleep(0.1)
            print("requesting if activation is finished")
        return False

    def auto_release(self):
        self.req_command.r_act = 1
        self.req_command.r_atr = 1
        self.send_command()

    ##
    # Goto position with desired force and velocity
    # @param pos Gripper width in meters. [0, 0.087]
    # @param vel Gripper speed in m/s. [0.013, 0.100]
    # @param force Gripper force in N. [30, 100] (not precise)
    def goto(self, pos, vel, force, block=False, timeout=-1):
        self.req_command.r_act = 1
        self.req_command.r_gto = 1
        self.req_command.r_pr = int(
            np.clip((13.-230.)/0.087 * pos + 230., 0, 255))
        self.req_command.r_sp = int(
            np.clip(255./(0.1-0.013) * (vel-0.013), 0, 255))
        self.req_command.r_fr = int(
            np.clip(255./(100.-30.) * (force-30.), 0, 255))
        self.send_command()
        time.sleep(0.1)
        if block:
            if not self.wait_until_moving(timeout):
                return False
            return self.wait_until_stopped(timeout)
        return True

    def stop(self, block=False, timeout=-1):
        self.req_command.r_act = 1
        self.req_command.r_gto = 0
        self.send_command()
        time.sleep(0.1)
        if block:
            return self.wait_until_stopped(timeout)
        return True

    def open(self, vel=0.1, force=100, block=False, timeout=-1):
        if self.is_opened():
            return True
        return self.goto(1.0, vel, force, block=block, timeout=timeout)

    def close(self, vel=0.1, force=100, block=False, timeout=-1):
        if self.is_closed():
            return True
        return self.goto(-1.0, vel, force, block=block, timeout=timeout)


def main():
    rclpy.init()
    gripper = RobotiqCGripperSrv()

    gripper.wait_for_connection()
    if gripper.is_reset():
        gripper.reset()
        time.sleep(1)
        gripper.activate()
    print(gripper.close(block=True))
    while rclpy.ok():
        print(gripper.open(block=False))
        time.sleep(1)
        gripper.stop()
        print(gripper.close(block=False))
        time.sleep(1)
        gripper.stop()

    gripper.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
