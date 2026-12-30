# Copyright 2020 Evan Flynn
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
"""
Functions to command the GRBL device.

The grbl device command functions
"""

import re
import time

from geometry_msgs.msg import Pose
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Vector3

from grbl_msgs.msg import State

import serial

from std_msgs.msg import String


class command(object):
    """Command class to hold all command functions for the grbl device class."""

    def startup(self, machine_id, port, baud, acc, maxx, maxy, maxz,
                spdf, spdx, spdy, spdz, stepsx, stepsy, stepsz):
        """
        Startup the GRBL machine with the specified parameters.

        Args:
        ----
            self (obj): the grbl object
            machine_id (str): the name of the machine
            port (str): the serial port that connects to the grbl device
            baud (int): the baud rate to use for serial communication with the grbl device
            acc (int): the grbl device axis acceleration (mm/s^2)
            maxx (int): workable travel of the grbl device for its x axis (mm)
            maxy (int): workable travel of the grbl device for its y axis (mm)
            maxz (int): workable travel of the grbl device for tts z axis (mm)
            spdf (int): default speed of the grbl device (mm/min)
            spdx (int): maximum speed for x axis (mm/min)
            spdy (int): maximum speed for y axis (mm/min)
            spdz (int): maximum speed for z axis (mm/min)
            stepsx (int): number of steps per mm for x axis (steps)
            stepsy (int): number of steps per mm for y axis (steps)
            stepsz (int): number of steps per mm for z axis (steps)

        """
        # initiate all CNC parameters read from .launch file
        self.machine_id = machine_id
        self.baudrate = baud
        self.port = port
        self.acceleration = acc
        self.x_max = maxx
        self.y_max = maxy
        self.z_max = maxz
        self.defaultSpeed = spdf
        self.x_max_speed = spdx
        self.y_max_speed = spdy
        self.z_max_speed = spdz
        self.x_steps_mm = stepsx
        self.y_steps_mm = stepsy
        self.z_steps_mm = stepsz
        self.limits = [self.x_max, self.y_max, self.z_max]
        # initiates the serial port
        try:
            self.s = serial.Serial(port=self.port, baudrate=self.baudrate)
            # set movement to Absolute coordinates
            self.ensureMovementMode(True)
            # try to get current position
            self.send('?')
            if self.state == self.STATE.HOLD:
                # Left over from an earlier run. GRBL answers no line in a hold, so the next
                # send() would wait forever.
                self.node.get_logger().warn('GRBL is in a hold from before: resetting it')
                self.s.write(b'\x18')
                while not self.read_line().startswith('Grbl'):
                    pass
        except serial.serialutil.SerialException:
            # Could not detect GRBL device on serial port ' + self.port
            # Are you sure the GRBL device is connected and powered on?
            return

    def shutdown(self):
        """Shutdown the GRBL machine."""
        self.s.close()

    def send(self, gcode, streamed=False):
        """
        Send some specified GCODE to the GRBL machine.

        Args:
        ----
            gcode (str): GCODE string to send
            streamed (bool): the line belongs to a program that is streamed (see poll_status())

        Return:
        ------
            str: response of GRBL device to GCODE

        """
        if(len(gcode) > 0):
            responses = []
            if(self.mode == self.MODE.NORMAL):
                answer = None
                with self.exchange_lock:
                    self.streamed = streamed
                    try:
                        # Lines still waiting belong to earlier exchanges. Handle them now, or
                        # they would be taken as the answer to this line.
                        while self.s.inWaiting() > 0:
                            r = self.read_line()
                            if r and r != 'ok':
                                responses.append(r)
                        # '?' is a realtime command: no line end and no 'ok', so it also works
                        # in a feed hold, when GRBL parses no lines.
                        if gcode == '?':
                            data, ends = b'?', ('<', 'Grbl')
                        else:
                            data, ends = str.encode(gcode + '\n'), ('ok', 'error', 'ALARM', 'Grbl')
                        with self.write_lock:
                            self.s.write(data)
                        # Also for '?': a single lost answer would block this port for good.
                        # poll_while_waiting() asks again, and any status ends the wait.
                        self.waiting_since = time.monotonic()
                        # The reset banner ('Grbl 1.1h ...') also ends the wait: no answer
                        # follows a reset.
                        while answer is None:
                            r = self.read_line()
                            if not r:
                                if not self.node.context.ok():
                                    return 'SHUTDOWN'   # main() has cancelled the read
                                continue  # a reset sends empty lines before its banner
                            if r.startswith('<') and gcode != '?':
                                # Answer to poll_while_waiting(): publish it now, the 'ok' can
                                # take minutes (M0 waits for the operator).
                                self.parse_status(r)
                                continue
                            responses.append(r)
                            if r.startswith(ends):
                                answer = r
                    except serial.SerialException as error:
                        self.state = self.STATE.ALARM  # ends the wait loop in gcodeCallback
                        self.node.port_lost(error)
                        return 'PORT_LOST'
                    finally:
                        # Still under the lock, or it could clear the time of the next line.
                        self.waiting_since = None
                    # Under the lock too: otherwise two threads could publish their status in the
                    # wrong order, and an old 'Idle' would end a move that has just started.
                    self.handle_responses(responses, gcode)
                # Report a reset even if its banner came before this line.
                return next((r for r in responses if r.startswith('Grbl')), answer)
            elif(self.mode == self.MODE.DEBUG):
                # in debug mode just return the GCODE that was input
                return 'Sent: ' + gcode
        else:
            return 'MISSING_GCODE'

    def poll_while_waiting(self, after_s):
        """
        Ask for a status if a line has been waiting for its 'ok' for longer than after_s.

        GRBL holds the 'ok' back during M0, a dwell (G4) or homing but still answers '?'. Not at
        once: a '?' that overtakes '$H' would report the ALARM that the homing is about to clear.
        """
        since = self.waiting_since
        if since is not None and time.monotonic() - since > after_s:
            self.realtime(ord('?'))

    def poll_status(self, period_s):
        """
        Ask for a status and publish it, unless one is not needed or not possible now.

        Not needed: a waiting goal has just polled as well. Not possible: a line is waiting for
        its answer; it is usually there within milliseconds, and poll_while_waiting() takes care
        of the long ones. Except for a streamed program: with a full planner there is nearly
        always a line waiting, so the '?' goes out as a realtime byte and send() reads the answer.
        """
        if time.monotonic() - self.last_status < period_s / 2:
            return
        if not self.exchange_lock.locked():
            self.send('?')
        elif self.streamed:
            self.realtime(ord('?'))

    def read_line(self):
        """Read one line from GRBL without line end ('' for an empty line)."""
        return self.s.readline().decode('utf-8', 'replace').strip()

    def realtime(self, byte):
        """
        Send one GRBL realtime command byte, e.g. '!' (0x21), '~' (0x7E), 0x18 or 0x85.

        GRBL handles these at once and sends no answer, so this must not wait for send().

        Args:
        ----
            byte (int): the realtime command (0-255)

        """
        if(self.mode == self.MODE.DEBUG):
            return
        try:
            with self.write_lock:
                self.s.write(bytes([byte]))
        except serial.SerialException as error:
            self.node.port_lost(error)

    def handle_responses(self, responses, cmd):
        # iterate over each response line
        for line in responses:
            if line.startswith('Grbl'):
                self.resets += 1
            # Status reports and '$G' answers are polled: publish them, but do not log them.
            if(line[0] == '<'):
                self.parse_status(line)
            elif(line.startswith('[GC:')):
                wcs = re.search(r'\bG5[4-9](\.\d)?\b', line)
                if wcs:
                    self.node.pub_wcs_.publish(String(data=wcs.group()))
            elif(line.startswith(('error', 'ALARM'))):
                self.node.get_logger().warn('[ ' + str(cmd) + ' ] ' + self.decodeStatus(line))
            elif(line != 'ok'):
                self.node.get_logger().info('[ ' + str(cmd) + ' ] ' + str(line))

    def parse_status(self, status):
        try:
            # seperate fields using pipe delimeter |
            fields = status.split('|')
            # clean first and last field of '<>'
            fields[0] = fields[0][1:]
            last_field = len(fields) - 1
            fields[last_field] = fields[last_field][:-1]
            # followed grbl message construction docs
            # https://github.com/gnea/grbl/wiki/Grbl-v1.1-Interface#grbl-response-messages
            # The first (Machine State) and second (Current Position) data fields
            # are always included in every report.
            # handle machine state
            state_msg = self.handle_state(fields[0])
            # parse current position
            self.handle_current_pose(fields[1])
            # The work offset is only in some reports.
            for field in fields[2:]:
                if field.startswith('WCO:'):
                    self.handle_work_offset(field)
            # publish status
            self.node.pub_state_.publish(state_msg)
            self.last_status = time.monotonic()
        except (IndexError, ValueError):
            self.node.get_logger().warn(
                'Received status from machine is incomplete or corrupt')
            self.node.get_logger().warn(
                'Status should always include machine state and current position')
            self.node.get_logger().warn('Received: ' + status)

    def handle_current_pose(self, pose):
        transforms = []
        machine_tf = TransformStamped()
        machine_tf.header.frame_id = 'base_link'
        machine_tf.header.stamp = self.node.get_clock().now().to_msg()
        machine_tf.child_frame_id = self.machine_id + '_machine'
        machine_pose = Pose()

        # parse coordinates from current position
        coords = pose.split(':')[1].split(',')
        x = float(coords[0]) / 1000.0
        y = float(coords[1]) / 1000.0
        z = float(coords[2]) / 1000.0

        machine_tf.transform.translation.x = x
        machine_tf.transform.translation.y = y
        machine_tf.transform.translation.z = z

        machine_pose.position.x = x
        machine_pose.position.y = y
        machine_pose.position.z = z

        transforms.append(machine_tf)
        self.node.pub_mpos_.publish(machine_pose)
        self.node.pub_tf_.sendTransform(transforms)
        return

    def handle_work_offset(self, field):
        """Publish 'WCO:x,y,z' (mm): the active G54-G59 plus G92 and tool length offset."""
        x, y, z = (float(v) / 1000.0 for v in field.split(':')[1].split(',')[:3])
        self.node.pub_wco_.publish(Vector3(x=x, y=y, z=z))

    def handle_state(self, state):
        state_msg = State()
        state_msg.header.stamp = self.node.get_clock().now().to_msg()
        state_msg.header.frame_id = self.machine_id
        # The state can have a substate, e.g. 'Hold:0' or 'Door:1': only state_name keeps it.
        name = state.split(':')[0].upper()
        if(name in self.STATE.__members__):
            self.state = self.STATE[name]
            state_msg.state = self.state
            state_msg.state_name = state.upper()
        return state_msg
