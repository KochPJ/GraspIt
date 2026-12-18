#!/usr/bin/env python

# Software License Agreement (BSD License)
#
# Copyright (c) 2012, Robotiq, Inc.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Robotiq, Inc. nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Copyright (c) 2012, Robotiq, Inc.
# Revision $Id$
#
# Modifed from the original Robotiq2FGripperRtuNode
# at Fraunhofer-Institut für Produktionsanlagen und
# Konstruktionstechnik 23.05.2024.

"""@package docstring
ROS node for controling a Robotiq 2F gripper using the Modbus RTU protocol.

The script takes as an argument the IP address of the gripper. It initializes a baseRobotiq2FGripper object and adds a comModbusRtu client to it. It then loops forever, reading the gripper status and updating its command. The gripper status is published on the 'Robotiq2FGripperRobotInputMsg' topic using the 'Robotiq2FGripper_robot_input' msg type. The node subscribes to the 'Robotiq2FGripperRobotOutputMsg' topic for new commands using the 'Robotiq2FGripper_robot_output' msg type. Examples are provided to control the gripper (Robotiq2FGripperSimpleControllerNode.py) and interpreting its status (Robotiq2FGripperStatusListenerNode.py).
"""
import rclpy
from rclpy.node import Node
from . import baseRobotiq2FGripper
from . import serialComm
import sys
from robotiq_hand_e_gripper_interfaces.msg import Robotiq2FGripperRobotInput as inputMsg
from robotiq_hand_e_gripper_interfaces.msg import Robotiq2FGripperRobotOutput as outputMsg
from robotiq_hand_e_gripper_interfaces.srv import Robotiq2FGripperRobotInput as inputSrv
from robotiq_hand_e_gripper_interfaces.srv import Robotiq2FGripperRobotOutput as outputSrv


class RtuNodeSrv(Node):

    def __init__(self, device):
        super().__init__('Robotiq2FGripperRtuNodeSrv')

        # Gripper is a 2F with a Rtu connection
        self.gripper = baseRobotiq2FGripper.robotiqbaseRobotiq2FGripper()
        self.gripper.client = serialComm.communication()

        # We connect to the address received as an argument
        self.gripper.client.connectToDevice(device)

        # The Gripper status is published on the topic named 'Robotiq2FGripperRobotInputMsg'
        self.pub = self.create_publisher(
            inputMsg, 'Robotiq2FGripperRobotInputMsg', 10)
        # Each tick does TWO blocking Modbus round trips (status, then command),
        # and each one sleeps read_delay=0.04 s in serialComm, so a tick costs
        # ~95 ms and the hardware ceiling is ~10.5 Hz. Asking for more than that
        # does not go faster - the timer overruns and the callbacks just free-run
        # back to back. 10 Hz is the rate the training bags were recorded at; see
        # the measured-rate note in convert_ur12_rosbag_to_lerobot.py.
        self.declare_parameter('publish_rate', 10.0)
        timer_period = 1.0 / self.get_parameter('publish_rate').value
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.srv_status = self.create_service(
            inputSrv, 'Robotiq2FGripperRobotInputSrv', self.status_callback)

        # The Gripper command is received from the topic named 'Robotiq2FGripperRobotOutputMsg'
        self.create_subscription(
            outputMsg, 'Robotiq2FGripperRobotOutputMsg', self.gripper.refreshCommand, 10)

        self.srv_command = self.create_service(
            outputSrv, 'Robotiq2FGripperRobotOutputSrv', self.command_callback)

    def timer_callback(self):
        # Get and publish the Gripper status
        status = self.gripper.getStatus(True)
        #print("\npublishing status topic")
        self.pub.publish(status)

        # Send the most recent command
        self.gripper.sendCommand()

    def status_callback(self, request, response):
        # Get and serve the Gripper status
        response = self.gripper.getStatus(False)
        print("\nserving status request:")
        print(response)
        return response

    def command_callback(self, request, response):
        # Serve the command
        self.gripper.refreshCommand(request)
        print("\nserving command request:")
        print(request)
        return response


def main(args=None):
    rclpy.init(args=args)
    rtu_node = RtuNodeSrv(sys.argv[1])
    rclpy.spin(rtu_node)
    rtu_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
