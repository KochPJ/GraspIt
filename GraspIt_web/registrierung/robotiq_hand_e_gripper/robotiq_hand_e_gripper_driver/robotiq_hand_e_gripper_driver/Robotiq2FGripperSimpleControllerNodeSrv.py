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
# Modifed from the original Robotiq2FGripperSimpleController
# at Fraunhofer-Institut für Produktionsanlagen und
# Konstruktionstechnik 23.05.2024.

"""@package docstring
Command-line interface for sending simple commands to a ROS node controlling a 2F gripper.

This serves as an example for sending a request to the 'Robotiq2FGripperRobotOutputSrv' service using the 'Robotiq2FGripper_robot_output' srv type for sending commands to a 2F gripper.
"""
import rclpy
from rclpy.node import Node
from robotiq_hand_e_gripper_interfaces.srv import Robotiq2FGripperRobotOutput as outputSrv


class SimpleControlerSrv(Node):

    def __init__(self):
        super().__init__('SimpleControllerSrv')
        self.cli = self.create_client(
            outputSrv, 'Robotiq2FGripperRobotOutputSrv')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service to handle command not available, waiting again...')
        self.req = outputSrv.Request()

        self.user_input = 0

    def loop(self):
        self.askForCommand()
        self.genCommand()
        self.future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, self.future)

    def genCommand(self):
        """Update the request according to the character entered by the user."""

        if self.user_input == 'a':
            self.req = outputSrv.Request()
            self.req.r_act = 1
            self.req.r_gto = 1
            self.req.r_sp = 255
            self.req.r_fr = 150

        if self.user_input == 'r':
            self.req = outputSrv.Request()
            self.req.r_act = 0

        if self.user_input == 'c':
            self.req.r_pr = 255

        if self.user_input == 'o':
            self.req.r_pr = 0

        # If the request entered is a int, assign this value to r_prA
        try:
            self.req.r_pr = int(self.user_input)
            if self.req.r_pr > 255:
                self.req.r_pr = 255
            if self.req.r_pr < 0:
                self.req.r_pr = 0
        except ValueError:
            pass

        if self.user_input == 'f':
            self.req.r_sp += 25
            if self.req.r_sp > 255:
                self.req.r_sp = 255

        if self.user_input == 'l':
            self.req.r_sp -= 25
            if self.req.r_sp < 0:
                self.req.r_sp = 0

        if self.user_input == 'i':
            self.req.r_fr += 25
            if self.req.r_fr > 255:
                self.req.r_fr = 255

        if self.user_input == 'd':
            self.req.r_fr -= 25
            if self.req.r_fr < 0:
                self.req.r_fr = 0

    def askForCommand(self):
        """Ask the user for a request to send to the gripper."""

        currentCommand = 'Simple 2F Gripper Controller\n-----\nCurrent command/request:'
        currentCommand += '  r_act = ' + str(self.req.r_act)
        currentCommand += ', r_gto = ' + str(self.req.r_gto)
        currentCommand += ', r_atr = ' + str(self.req.r_atr)
        currentCommand += ', r_pr = ' + str(self.req.r_pr)
        currentCommand += ', r_sp = ' + str(self.req.r_sp)
        currentCommand += ', r_fr = ' + str(self.req.r_fr)

        print(currentCommand)

        strAskForCommand = '-----\nAvailable commands/requests\n\n'
        strAskForCommand += 'r: Reset\n'
        strAskForCommand += 'a: Activate\n'
        strAskForCommand += 'c: Close\n'
        strAskForCommand += 'o: Open\n'
        strAskForCommand += '(0-255): Go to that position\n'
        strAskForCommand += 'f: Faster\n'
        strAskForCommand += 'l: Slower\n'
        strAskForCommand += 'i: Increase force\n'
        strAskForCommand += 'd: Decrease force\n'

        strAskForCommand += '-->'

        self.user_input = input(strAskForCommand)


def main(args=None):
    rclpy.init(args=args)
    simple_controller = SimpleControlerSrv()

    while rclpy.ok:
        simple_controller.loop()

    simple_controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
