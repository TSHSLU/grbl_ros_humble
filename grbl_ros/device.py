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
from threading import Event
import time

from geometry_msgs.msg import Pose, Vector3

from grbl_msgs.action import SendGcodeCmd, SendGcodeFile
from grbl_msgs.msg import State
from grbl_ros import grbl

import rclpy
from rclpy.action import ActionClient, ActionServer

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from std_msgs.msg import String, UInt8
from tf2_ros.transform_broadcaster import TransformBroadcaster


# Status poll while a goal waits for a move (20 Hz).
POLL_PERIOD_S = 0.05
# Status poll while a line waits for its 'ok' (4 Hz), e.g. during M0.
WAIT_POLL_PERIOD_S = 0.25
# Fixed, because the default is one per CPU core: with few cores, a goal and the status timer that
# both wait for the port would leave no thread for the realtime commands and for asking again.
NUM_THREADS = 8


class grbl_node(Node):
    """
    A ROS2 node representing a single GRBL device.

    This nodes main function is to publish the real-time pose of the GRBL device as
    a ROS2 transform (tf).  Additionally it enables the ROS2 user to send GCODE commands
    and files to the GRBL device and monitor its status.

    """

    def __init__(self):
        super().__init__('grbl_device')

        self.get_logger().info('Declaring ROS parameters')
        self.declare_parameters(
            namespace='',
            parameters=[
                ('machine_id', 'cnc_001'),
                ('port', '/dev/ttyUSB0'),
                ('baudrate', 115200),
                ('acceleration', 50),  # mm / min^2
                ('x_max', 300),  # mm
                ('y_max', 200),  # mm
                ('z_max', 150),  # mm
                ('default_v', 100),  # mm / min
                ('x_max_v', 150),  # mm / min
                ('y_max_v', 150),  # mm / min
                ('z_max_v', 150),  # mm / min
                ('x_steps', 100),  # mm
                ('y_steps', 100),  # mm
                ('z_steps', 100),  # mm
                ('status_rate_hz', 0.0),  # own status polling, 0 = off
            ])
        # Get parameter values
        self.machine_id = self.get_parameter('machine_id').get_parameter_value().string_value
        self.get_logger().info('Initializing Publishers & Subscribers')

        # Initialize Publishers
        self.pub_tf_ = TransformBroadcaster(self)
        self.pub_mpos_ = self.create_publisher(Pose, self.machine_id + '/machine_position', 5)
        # Active work offset (m): work position = machine position - offset. Latched, because
        # GRBL only reports it now and then.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_wco_ = self.create_publisher(
            Vector3, self.machine_id + '/work_offset', latched)
        # Active coordinate system ('G54'..'G59'), taken from the answer to '$G'.
        self.pub_wcs_ = self.create_publisher(String, self.machine_id + '/active_wcs', latched)
        self.pub_state_ = self.create_publisher(State, self.machine_id + '/state', 5)
        # Own callback group: pause or stop must get through while a move blocks the others.
        self.sub_realtime_ = self.create_subscription(
            UInt8,
            self.machine_id + '/realtime_cmd', self.realtimeCallback,
            10,
            callback_group=MutuallyExclusiveCallbackGroup())

        # Initialize Actions
        self.action_done_event = Event()
        self.line_success = False  # result of the last line of a file
        self.callback_group = ReentrantCallbackGroup()
        self.action_send_gcode_ = ActionServer(
                self,
                SendGcodeCmd,
                self.machine_id + '/send_gcode_cmd',
                self.gcodeCallback,
                # Every new goal publishes the status of all kept goals. With the default of
                # 900 s these are thousands (each '?' is a goal) and every goal gets slower.
                result_timeout=10)
        self.action_send_gcode_file_ = ActionServer(
                self,
                SendGcodeFile,
                self.machine_id + '/send_gcode_file',
                self.streamCallback)
        self.action_client_send_gcode_ = ActionClient(
                self,
                SendGcodeCmd,
                self.machine_id + '/send_gcode_cmd', callback_group=self.callback_group)

        self.get_logger().info('Getting ROS parameters')
        port = self.get_parameter('port')
        baud = self.get_parameter('baudrate')
        acc = self.get_parameter('acceleration')    # axis acceleration (mm/s^2)
        max_x = self.get_parameter('x_max')           # workable travel (mm)
        max_y = self.get_parameter('y_max')           # workable travel (mm)
        max_z = self.get_parameter('z_max')           # workable travel (mm)
        default_speed = self.get_parameter('default_v')   # mm/min
        speed_x = self.get_parameter('x_max_v')     # mm/min
        speed_y = self.get_parameter('y_max_v')     # mm/min
        speed_z = self.get_parameter('z_max_v')     # mm/min
        steps_x = self.get_parameter('x_steps')      # axis steps per mm
        steps_y = self.get_parameter('y_steps')      # axis steps per mm
        steps_z = self.get_parameter('z_steps')      # axis steps per mm

        self.get_logger().warn('  machine_id: ' + str(self.machine_id))
        self.get_logger().warn('  port:       ' + str(port.get_parameter_value().string_value))
        self.get_logger().warn('  baudrate:   ' + str(baud.get_parameter_value().integer_value))

        self.port_ok = True  # False once the serial port is missing or lost
        self.get_logger().info('Initializing GRBL Device')
        self.machine = grbl(self)
        self.get_logger().info('Starting up GRBL Device...')
        self.machine.startup(self.machine_id,
                             port.get_parameter_value().string_value,
                             baud.get_parameter_value().integer_value,
                             acc.get_parameter_value().integer_value,
                             max_x.get_parameter_value().integer_value,
                             max_y.get_parameter_value().integer_value,
                             max_z.get_parameter_value().integer_value,
                             default_speed.get_parameter_value().integer_value,
                             speed_x.get_parameter_value().integer_value,
                             speed_y.get_parameter_value().integer_value,
                             speed_z.get_parameter_value().integer_value,
                             steps_x.get_parameter_value().integer_value,
                             steps_y.get_parameter_value().integer_value,
                             steps_z.get_parameter_value().integer_value)
        if(self.machine.s):
            self.machine.getStatus()
            self.machine.getSettings()
            # Own callback group: the action callback blocks until the 'ok' arrives.
            self.create_timer(WAIT_POLL_PERIOD_S, self.waitPollCallback,
                              callback_group=MutuallyExclusiveCallbackGroup())
            self.start_status_timer(self.get_parameter('status_rate_hz').value)
        else:
            # main() exits, so a launch file with respawn can try again.
            self.port_ok = False
            self.get_logger().error('Could not open GRBL device on serial port '
                                    + self.machine.port)
            self.get_logger().error('Is the controller connected and powered on '
                                    '(emergency stop released)?')

    def gcodeCallback(self, goal_handle):
        """
        Send GCODE ROS2 action callback.

        This is the callback called each time the ROS2 send_gcode_cmd action is called.

        """
        result = SendGcodeCmd.Result()
        command = str(goal_handle.request.command)
        resets = self.machine.resets
        no_wait = goal_handle.request.no_wait
        status = self.machine.send(command, no_wait)
        if(command == '?'):
            result.success = status.startswith('<')
        elif(status == 'ok' and no_wait):
            # Streaming: GRBL has planned the line, the client may send the next one right away.
            result.success = True
        elif(status == 'ok'):
            # The goal ends when the move is done or stopped, also through a feed hold. '$J' (state
            # JOG) is not waited for, so jog steps can queue up in GRBL.
            moved = False
            self.machine.send('?')
            feedback = SendGcodeCmd.Feedback(status='Running ' + command)
            while not self.was_stopped(command, resets) and self.machine.state in (
                    self.machine.STATE.RUN, self.machine.STATE.HOLD):
                moved = True
                time.sleep(POLL_PERIOD_S)
                self.machine.send('?')
                goal_handle.publish_feedback(feedback)
            result.success = not self.was_stopped(command, resets) and (
                not moved or self.machine.state == self.machine.STATE.IDLE)
        else:
            # 'error:N' (logged with its name), or a reset/alarm instead of an answer
            self.get_logger().warn('[ ' + command + ' ] not done: ' + status)
            result.success = False
        if not self.context.ok():
            return result  # port lost or Ctrl+C: rclpy can no longer publish the state
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def was_stopped(self, command, resets_before):
        """
        Tell whether a reset or a lost port has ended the command.

        The resets are counted because the status timer may be the one that reads the reset
        banner. Some '$' commands reset GRBL themselves, for all others a reset is a stop.
        """
        was_reset = self.machine.resets != resets_before and not command.startswith('$')
        return was_reset or not self.port_ok

    def streamCallback(self, goal_handle):
        """
        Send GCODE file ROS2 action callback.

        This is the callback called each time the ROS2 send_gcode_file action is called
        and calls the send_gcode_cmd action for each line in the given file. It aborts at the
        first line that fails.

        """
        result = SendGcodeFile.Result()
        with open(goal_handle.request.file_path, 'r') as f:
            lines = f.read().split('\n')

        self.action_client_send_gcode_.wait_for_server()
        gcode_msg = SendGcodeCmd.Goal()

        for line_num, raw_line in enumerate(lines):
            line = raw_line.strip()  # strip all EOL characters for consistency
            if line in ('', '%'):  # '%' only marks the start and end of a program
                continue
            self.action_done_event.clear()
            gcode_msg.command = line
            # send gcode line to action server
            send_goal_future = self.action_client_send_gcode_.send_goal_async(gcode_msg)
            send_goal_future.add_done_callback(self.line_response_callback)
            # dont send another line until its done running
            while not self.action_done_event.wait(0.5):
                if not self.context.ok():
                    return result  # port lost or Ctrl+C: the line never gets a result

            if not self.line_success:
                self.get_logger().error('File aborted at line %d: %s' % (line_num + 1, line))
                if self.context.ok():
                    goal_handle.abort()
                return result

            status_msg = SendGcodeFile.Feedback()
            status_msg.status = '[ ' + str(line_num) + ' / ' + str(len(lines)) + \
                ' ] Running ' + str(line)
            goal_handle.publish_feedback(status_msg)

        goal_handle.succeed()
        result.success = True
        return result

    def line_response_callback(self, future):
        goal_handle = future.result()
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.line_success = future.result().result.success
        self.action_done_event.set()

    def port_lost(self, error):
        """
        Shut down when the serial port fails, e.g. USB unplugged or emergency stop cut the power.

        main() then exits with 1, so a launch file with respawn can open the port again.
        """
        if not self.port_ok:
            return
        self.port_ok = False
        self.get_logger().error('Serial port lost: ' + str(error))
        rclpy.try_shutdown()

    def realtimeCallback(self, msg):
        """Pass one realtime byte (pause '!', resume '~', reset 0x18, jog cancel 0x85) to GRBL."""
        self.get_logger().info('[ realtime ] 0x%02X' % msg.data)
        self.machine.realtime(msg.data)

    def waitPollCallback(self):
        """Keep the status coming while GRBL holds back the 'ok' of a line."""
        self.machine.poll_while_waiting(WAIT_POLL_PERIOD_S)

    def start_status_timer(self, rate_hz):
        """
        Publish state and position rate_hz times per second, also when no goal is running.

        Without it a client has to send '?' as an action goal for every single status, which is
        slow and keeps the client's own commands waiting. Off by default (rate 0), so existing
        clients see no change. A status report takes about 10 ms at 115200 baud: more than
        20-30 Hz leaves little room for commands.
        """
        if rate_hz <= 0.0:
            return
        period = 1.0 / rate_hz
        # Own callback group: a goal that waits for its move must not hold back the status.
        self.create_timer(period, lambda: self.machine.poll_status(period),
                          callback_group=MutuallyExclusiveCallbackGroup())


def main(args=None):
    rclpy.init(args=args)
    node = grbl_node()
    if node.port_ok:
        try:
            rclpy.spin(node, MultiThreadedExecutor(num_threads=NUM_THREADS))
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    # try_shutdown: Ctrl+C or port_lost() may have shut the context down already.
    rclpy.try_shutdown()
    if node.machine.s:
        # A line may still wait for its 'ok' (M0); without this its thread keeps the process alive.
        node.machine.s.cancel_read()
    node.destroy_node()
    return 0 if node.port_ok else 1


if __name__ == '__main__':
    main()
