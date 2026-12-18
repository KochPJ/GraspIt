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
# Modifed from the orginal comModbusTcp by Kelsey Hawkins @ Georgia Tech
#
# Modifed from the comModbusTcp version of Kelsey Hawkins (see above)
# at Fraunhofer-Institut für Produktionsanlagen und
# Konstruktionstechnik 23.05.2024.

"""@package docstring
Module serialComm: defines a class which communicates with Robotiq Grippers using the Modbus RTU protocol. 
"""
import serial
import time
from modbus_crc import add_crc
# Serial communication needs 0.03-0.07s between send and receive
read_delay = 0.04


class communication:

    def __init__(self):
        self.client = None

    def connectToDevice(self, device):
        self.client = serial.Serial(
            device, 115200, timeout=0.2)
        if not self.client.is_open:
            print("Unable to connect to %s" % device)
            return False
        return True

    def disconnectFromDevice(self):
        """Close connection"""
        self.client.close()

    def sendCommand(self, data):
        """Send a command to the Gripper - the method takes a list of uint8 as an argument. The meaning of each variable depends on the Gripper model (see support.robotiq.com for more details)"""
        # Make sure data has an even number of elements
        if (len(data) % 2 == 1):
            data.append(0)

        # Prepare data in right format
        pre_data_list = [0x09, 0x10, 0x03, 0xe8, 0x00, 0x03, 0x06]
        concat_data = pre_data_list + data
        data_bytes = bytes(concat_data)
        signed_package = add_crc(data_bytes)

        # Send data
        self.client.write(signed_package)
        time.sleep(read_delay)

        # Wait until incoming data is complete
        wait = 0
        while (wait < 100 and self.client.in_waiting != 8):
            time.sleep(0.001)
            wait += 1

        # Read (unused) response so that buffer is empty
        response = self.client.read(self.client.in_waiting)
        return response

    def getStatus(self):
        """Sends a request to read, wait for the response and returns the Gripper status."""

        # Prepare data in right format
        request = [0x09, 0x04, 0x07, 0xd0, 0x00, 0x03]
        signed_package = add_crc(bytes(request))

        # Send data
        self.client.write(signed_package)
        time.sleep(read_delay)

        # Wait until incoming data is complete
        wait = 0
        while (wait < 100 and self.client.in_waiting != 11):
            time.sleep(0.001)
            wait += 1

        # Read response from buffer
        response = self.client.read(self.client.in_waiting)
        response_list = list(response)
        subset = response_list[3:9]

        return subset
