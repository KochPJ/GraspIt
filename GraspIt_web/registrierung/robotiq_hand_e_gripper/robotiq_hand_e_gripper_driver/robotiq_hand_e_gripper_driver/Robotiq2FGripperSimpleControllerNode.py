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

This serves as an example for publishing messages on the 'Robotiq2FGripperRobotOutputMsg' topic using the 'Robotiq2FGripper_robot_output' msg type for sending commands to a 2F gripper.
"""
import rclpy
from rclpy.node import Node
from robotiq_hand_e_gripper_interfaces.msg import Robotiq2FGripperRobotOutput as outputMsg


class SimpleControler(Node):

    def __init__(self):
        super().__init__('SimpleController')
        self.publisher_ = self.create_publisher(
            outputMsg, 'Robotiq2FGripperRobotOutputMsg', 10)
        timer_period = 0.5
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.command = outputMsg()
        self.user_input = 0

    def timer_callback(self):
        self.askForCommand()
        self.genCommand()
        self.publisher_.publish(self.command)

    def genCommand(self):
        """Update the command according to the character entered by the user."""

        if self.user_input == 'a':
            self.command = outputMsg()
            self.command.r_act = 1
            self.command.r_gto = 1
            self.command.r_sp = 255
            self.command.r_fr = 150

        if self.user_input == 'r':
            self.command = outputMsg()
            self.command.r_act = 0

        if self.user_input == 'c':
            self.command.r_pr = 255

        if self.user_input == 'o':
            self.command.r_pr = 0

        # If the command entered is a int, assign this value to r_prA
        try:
            self.command.r_pr = int(self.user_input)
            if self.command.r_pr > 255:
                self.command.r_pr = 255
            if self.command.r_pr < 0:
                self.command.r_pr = 0
        except ValueError:
            pass

        if self.user_input == 'f':
            self.command.r_sp += 25
            if self.command.r_sp > 255:
                self.command.r_sp = 255

        if self.user_input == 'l':
            self.command.r_sp -= 25
            if self.command.r_sp < 0:
                self.command.r_sp = 0

        if self.user_input == 'i':
            self.command.r_fr += 25
            if self.command.r_fr > 255:
                self.command.r_fr = 255

        if self.user_input == 'd':
            self.command.r_fr -= 25
            if self.command.r_fr < 0:
                self.command.r_fr = 0

    def askForCommand(self):
        """Ask the user for a command to send to the gripper."""

        currentCommand = 'Simple 2F Gripper Controller\n-----\nCurrent command:'
        currentCommand += '  r_act = ' + str(self.command.r_act)
        currentCommand += ', r_gto = ' + str(self.command.r_gto)
        currentCommand += ', r_atr = ' + str(self.command.r_atr)
        currentCommand += ', r_pr = ' + str(self.command.r_pr)
        currentCommand += ', r_sp = ' + str(self.command.r_sp)
        currentCommand += ', r_fr = ' + str(self.command.r_fr)

        print(currentCommand)

        strAskForCommand = '-----\nAvailable commands\n\n'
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

    simple_controller = SimpleControler()

    rclpy.spin(simple_controller)
    simple_controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
