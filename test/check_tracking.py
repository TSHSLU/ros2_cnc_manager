"""
End-to-end check of the running stack without the machine: tracking and the older commands.

    ros2 launch cnc_manager cnc.launch.py       # the simulator, in one terminal
    python3 test/check_tracking.py              # in another one, takes about a minute

It refuses to run when the driver is not a simulated one, because it moves the axes. To test the
serial protocol of grbl_ros as well, start test/grbl_emulator.py and then grbl_node on its port
under the name 'grbl_emulated' (--ros-args -r __node:=grbl_emulated).
"""

import json
import math
import sys
import tempfile
import threading
import time

from cnc_interfaces.action import MoveTo
from cnc_interfaces.srv import StringCommand
from geometry_msgs.msg import PoseStamped, Vector3
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

SIMULATED = {'fake_grbl', 'grbl_emulated'}
TARGET_PERIOD_S = 0.02      # targets at 50 Hz


class Check(Node):
    """Plays the node of a user: streams targets, calls the services and watches the result."""

    def __init__(self):
        super().__init__('check_tracking')
        self.status, self.position, self.positions = {}, None, 0
        self.target = None      # target being streamed (mm), None = silent
        self.failed = 0
        self.create_subscription(String, '/cnc/status', self.on_status, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.target_pub = self.create_publisher(PoseStamped, '/cnc/target_pose', 1)
        self.jog_pub = self.create_publisher(Vector3, '/cnc/jog_step', 10)
        self.move_client = ActionClient(self, MoveTo, '/cnc/move_to')
        self.commands = {name: self.create_client(kind, '/cnc/' + name) for name, kind in (
            ('home', Trigger), ('probe', Trigger), ('pause', Trigger), ('resume', Trigger),
            ('stop', Trigger), ('unlock', Trigger), ('tracking', SetBool),
            ('send_gcode', StringCommand), ('start_program', StringCommand))}
        self.create_timer(TARGET_PERIOD_S, self.stream)

    # ---------------------------------------------------------------- helpers

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_joints(self, msg):
        self.position = tuple(v * 1000.0 for v in msg.position)
        self.positions += 1

    def stream(self):
        """Publish the current target, like a camera node would do with every image."""
        if self.target is not None:
            self.target_pub.publish(self.pose(self.target))

    def pose(self, point_mm):
        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (
            v / 1000.0 for v in point_mm)
        return msg

    def call(self, name, data=None):
        """Call a /cnc service and return its answer."""
        client = self.commands[name]
        request = client.srv_type.Request()
        if data is not None:
            request.data = data
        return self.result(client.call_async(request))

    def move_to(self, point_mm):
        goal = MoveTo.Goal(target=self.pose(point_mm), feed=0.02)
        handle = self.result(self.move_client.send_goal_async(goal))
        return self.result(handle.get_result_async()).result

    def result(self, future, timeout=60.0):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise TimeoutError('no answer')
        return future.result()

    def until(self, condition, timeout=10.0):
        """Wait for a condition; return the time it took (s), or None after the timeout."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if condition():
                return time.monotonic() - start
            time.sleep(0.005)
        return None

    def state(self, *names):
        return lambda: self.status.get('state') in names

    def at(self, point_mm):
        return lambda: math.dist(self.position, point_mm) < 0.02

    def still(self):
        """Tell whether the machine stands still for half a second."""
        time.sleep(0.4)     # let a running deceleration and old messages pass
        before = self.position
        time.sleep(0.5)
        return math.dist(before, self.position) < 0.005

    def expect(self, text, ok, detail=''):
        self.failed += not ok
        print(f'{"ok  " if ok else "FAIL"}  {text}  {detail}', flush=True)

    # ---------------------------------------------------------------- the check

    def start_tracking(self, target):
        """Stream first, then switch on: the watchdog runs from the start."""
        self.target = target
        time.sleep(0.1)
        return self.call('tracking', True)

    def run(self):
        self.until(lambda: self.status and self.position)
        self.expect('refused before homing', not self.call('tracking', True).success)
        if self.status['state'] == 'ALARM':
            answer = self.call('unlock')
            time.sleep(0.5)
            self.expect('unlock', answer.success and self.state('IDLE')(), answer.message)
        self.call('home')
        self.until(self.state('HOMING'), 1.0)
        self.expect('home', self.until(self.state('IDLE'), 30.0) and self.status['homed'])
        self.expect('move_to', self.move_to((50.0, 50.0, -10.0)).success)

        count = self.positions
        time.sleep(2.0)
        rate = (self.positions - count) / 2.0
        self.expect('status without polls', rate > 15.0, f'{rate:.1f} Hz')

        self.check_motion()
        self.check_blocked()
        self.check_ends()
        self.check_old_commands()
        print('all ok' if not self.failed else f'{self.failed} failed')

    def check_motion(self):
        """Follow a target, change it on the way, ignore an impossible one."""
        self.expect('tracking on', self.start_tracking((60.0, 50.0, -10.0)).success)
        took = self.until(self.at((60.0, 50.0, -10.0)))
        self.expect('target reached', took is not None, f'10 mm in {took or 0:.2f} s')
        self.expect('waits there', self.still() and self.state('TRACKING')())

        self.target = (90.0, 50.0, -10.0)
        self.until(lambda: self.position[0] > 65.0)
        times, overshoots = [], []
        for turn in range(6):
            forward = turn % 2 == 1
            sign = 1 if forward else -1
            start = self.position[0]
            self.target = (90.0 if forward else 40.0, 50.0, -10.0)
            peak = start

            def turned():
                nonlocal peak
                if sign * (self.position[0] - peak) < 0:
                    peak = self.position[0]
                return sign * (self.position[0] - peak) > 0.1

            times.append(self.until(turned, 3.0) or 9.9)
            overshoots.append(abs(peak - start))
            time.sleep(0.7)
        self.expect('turns back on the way', max(times) < 0.5,
                    f'max {max(times) * 1000:.0f} ms, {max(overshoots):.1f} mm further')

        self.target = (70.0, 60.0, -12.0)
        self.expect('new target reached', self.until(self.at(self.target)) is not None)
        self.target = (70.0, 60.0, 5.0)
        self.expect('target outside the limits ignored',
                    self.still() and self.state('TRACKING')(), self.status['message'])

    def check_blocked(self):
        """Refuse everything but pause and stop while tracking."""
        self.target = (120.0, 60.0, -12.0)
        with tempfile.NamedTemporaryFile('w', suffix='.nc') as file:
            file.write('G0 X0\n')
            file.flush()
            for name, data in (('home', None), ('probe', None), ('unlock', None),
                               ('resume', None), ('send_gcode', 'G0 X0'),
                               ('start_program', file.name), ('tracking', True)):
                answer = self.call(name, data)
                self.expect(f'{name} refused', not answer.success, answer.message)
        self.expect('move_to refused', not self.move_to((0.0, 0.0, -1.0)).success)
        self.jog_pub.publish(Vector3(y=0.01))
        time.sleep(0.5)
        self.expect('jog_step refused', abs(self.position[1] - 60.0) < 0.02)

        self.expect('pause', self.call('pause').success)
        self.expect('stands still in HOLD', self.still() and self.state('HOLD')())
        self.target = (70.0, 60.0, -12.0)
        self.expect('new target does not end the pause', self.still())
        self.expect('resume', self.call('resume').success)
        self.expect('goes on to the newest target', self.until(self.at(self.target)) is not None)

    def check_ends(self):
        """End the mode in each possible way."""
        self.target = (120.0, 60.0, -12.0)
        time.sleep(0.5)
        self.expect('stop', self.call('stop').success)
        self.expect('stays stopped while targets still come', self.still() and self.until(
            self.state('IDLE'), 1.0) is not None)

        self.start_tracking((20.0, 60.0, -12.0))
        time.sleep(0.5)
        self.target = None
        took = self.until(self.state('IDLE'), 2.0)
        self.expect('watchdog', took is not None and self.still(),
                    f'{took or 0:.2f} s: {self.status["message"]}')

        self.start_tracking((120.0, 60.0, -12.0))
        time.sleep(0.5)
        self.call('pause')
        self.expect('stop from the pause', self.call('stop').success and self.still())
        self.start_tracking((20.0, 60.0, -12.0))
        time.sleep(0.5)
        self.expect('tracking off', self.call('tracking', False).success and self.still())
        self.expect('off again refused', not self.call('tracking', False).success)
        self.target = None

    def check_old_commands(self):
        """Everything that worked before still works after tracking."""
        answers = [self.move_to(point) for point in 10 * [(50, 50, -10), (50.3, 50, -10)]]
        self.expect('20 short move_to', all(a.success for a in answers), answers[-1].message)
        for _ in range(5):
            self.jog_pub.publish(Vector3(x=0.001))
        self.expect('5 jog steps', self.until(self.at((55.3, 50.0, -10.0)), 3.0) is not None)
        self.until(self.state('IDLE'), 2.0)
        answer = self.call('send_gcode', 'G90 G53 G0 X50 Y50')
        self.expect('send_gcode', answer.success, answer.message)
        with tempfile.NamedTemporaryFile('w', suffix='.nc') as file:
            file.write('G21 G91\n' + 'G1 X1 F600\nG1 X-1\n' * 5 + 'G1 X30\nG90\n')
            file.flush()
            self.expect('start_program', self.call('start_program', file.name).success)
            self.until(lambda: self.status['line'] >= 12)
            self.expect('pause in the program', self.call('pause').success and self.still()
                        and self.state('HOLD')())
            self.call('resume')
            self.expect('program finished', self.until(self.state('IDLE')) is not None
                        and self.at((80.0, 50.0, -10.0))(), self.status['message'])
        self.call('probe')
        self.until(self.state('PROBING'), 1.0)
        self.until(self.state('IDLE', 'ALARM'), 40.0)
        time.sleep(0.3)
        self.expect('probe', self.state('IDLE')(), self.status['message'])


def main():
    rclpy.init()
    node = Check()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    node.until(lambda: node.get_publishers_info_by_topic('/cnc_001/state'))
    time.sleep(2.0)     # a second driver could be found later
    drivers = {info.node_name for info in node.get_publishers_info_by_topic('/cnc_001/state')}
    if len(drivers) != 1 or not drivers <= SIMULATED:
        print(f'Needs exactly one simulated driver ({", ".join(sorted(SIMULATED))}), '
              f'found: {", ".join(sorted(drivers)) or "none"}')
        return 2
    node.run()
    executor.shutdown()
    return 1 if node.failed else 0


if __name__ == '__main__':
    sys.exit(main())
