"""
Fake GRBL device: stands in for grbl_ros so cnc_manager can be tested without hardware.

It offers the same /<machine_id>/* interfaces as grbl_ros plus realtime_cmd (patch P3), and it
copies grbl_ros behaviour on purpose, so the manager is tested against what the real driver does:
- state and position are only published when a '?' is processed, or by the status timer when
  status_rate_hz is set,
- a send_gcode_cmd goal that moves the machine waits through RUN and HOLD and succeeds only
  when the move ends in IDLE; error:N, alarm and a reset (stop) end it with success=false
  (grbl_ros patch P4),
- '$J=' and goals with no_wait return as soon as GRBL accepts the line: at once, or, with a full
  planner, only when a queued move is done (like GRBL's late 'ok'); '$H' blocks without status
  until homing is done, '?' never waits.
Hold is published as HOLD:1 / HOLD:0, like grbl_ros with the P3 handle_state fix.
"""

import math
import re
import threading
import time

from geometry_msgs.msg import Pose, TransformStamped, Vector3
from grbl_msgs.action import SendGcodeCmd
from grbl_msgs.msg import State
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String, UInt8
from tf2_ros import TransformBroadcaster

# Numeric states as grbl_ros uses them (grbl_ros/_logging.py STATE).
STATE_CODES = {'IDLE': 0, 'RUN': 1, 'HOLD': 2, 'JOG': 3, 'ALARM': 4, 'HOME': 7}

RAPID_MM_MIN = 1500.0     # G0 speed
HOME_TIME_S = 2.0         # duration of a simulated homing cycle
HOLD_DECEL_S = 0.2        # time from HOLD:1 (decelerating) to HOLD:0 (stopped)
SIM_PERIOD_S = 0.02       # motion simulation step
PLANNER_BLOCKS = 15       # GRBL planner size: with this many moves, the next 'ok' waits
FEEDBACK_PERIOD_S = 0.05  # status rate while a goal waits for a move (grbl_ros polls at 20 Hz)

WORD = re.compile(r'([A-Z])([-+]?\d*\.?\d+)')


class FakeGrbl(Node):
    """Simulated GRBL 1.1 machine behind the grbl_ros interface. Positions are kept in mm."""

    def __init__(self):
        super().__init__('fake_grbl')
        self.machine_id = self.declare_parameter('machine_id', 'cnc_001').value
        status_rate = self.declare_parameter('status_rate_hz', 0.0).value  # 0 = off, as grbl_ros
        # Travel of G38.2 until the probe touches; a shorter probe move fails with ALARM.
        self.declare_parameter('probe_contact_mm', 5.0)

        # The simulation timer, the realtime callback and the action thread all touch this state.
        self.lock = threading.Lock()
        self.state = 'ALARM'          # like the TTC with homing enabled after power-up
        self.pos = [0.0, 0.0, 0.0]    # machine position (mm)
        self.offsets = [[0.0, 0.0, 0.0] for _ in range(6)]    # G54..G59, set by G10 L2 / L20
        self.wcs = 0                  # active one: 0 = G54 .. 5 = G59
        self.absolute = True          # G90 / G91 modal state
        self.motion = 0               # G0 / G1 modal state
        self.feed = 0.0               # F modal state (mm/min)
        self.target = None            # end point of the current move (mm)
        self.rate = 0.0               # speed of the current move (mm/min)
        self.queue = []                # queued moves after the current one: (target, rate)
        self.probe_left = None        # remaining travel until probe contact, None = no probing
        self.hold_time = 0.0
        self.resets = 0               # counts 0x18, so a goal sees a stop during its move

        prefix = self.machine_id + '/'
        self.pub_state = self.create_publisher(State, prefix + 'state', 5)
        self.pub_mpos = self.create_publisher(Pose, prefix + 'machine_position', 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_wco = self.create_publisher(Vector3, prefix + 'work_offset', latched)
        self.pub_wcs = self.create_publisher(String, prefix + 'active_wcs', latched)
        self.pub_tf = TransformBroadcaster(self)

        # The manager sends one goal at a time; realtime bytes and the simulation must keep
        # running during a goal, so they live in a separate reentrant group (patch P4 idea).
        self.action_server = ActionServer(
            self, SendGcodeCmd, prefix + 'send_gcode_cmd', self.on_goal,
            callback_group=MutuallyExclusiveCallbackGroup(),
            result_timeout=10)  # like grbl_ros: kept goals slow down every new one
        realtime_group = ReentrantCallbackGroup()
        self.create_subscription(UInt8, prefix + 'realtime_cmd', self.on_realtime, 10,
                                 callback_group=realtime_group)
        self.create_timer(SIM_PERIOD_S, self.on_sim, callback_group=realtime_group)
        if status_rate > 0.0:
            self.create_timer(1.0 / status_rate, self.publish_status,
                              callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f'Fake GRBL for "{self.machine_id}" ready, state ALARM.')

    # ------------------------------------------------------------ send_gcode_cmd (like grbl_ros)
    def on_goal(self, goal_handle):
        """Run one line the way grbl_ros gcodeCallback does (with patch P4)."""
        command = goal_handle.request.command.strip().upper()
        result = SendGcodeCmd.Result()
        if command == '?':      # a poll never waits
            self.publish_status()
            goal_handle.succeed()
            result.success = True
            return result
        resets = self.resets
        reply = self.execute(command)
        if reply != 'ok':
            self.get_logger().warn(f'[ {command} ] not done: {reply}')
            result.success = False
        elif goal_handle.request.no_wait:
            result.success = True
        else:
            self.publish_status()
            moved = False
            feedback = SendGcodeCmd.Feedback(status='Running ' + command)
            # str reads are atomic, no lock needed
            while self.state == 'RUN' or self.state.startswith('HOLD'):
                moved = True
                time.sleep(FEEDBACK_PERIOD_S)
                self.publish_status()
                goal_handle.publish_feedback(feedback)
            # A move only counts as done when it ended in Idle and no stop (reset) came between.
            result.success = not moved or (self.state == 'IDLE' and self.resets == resets)
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def execute(self, line):
        """Return the GRBL reply to one line ('ok', 'error:N' or alarm text)."""
        if line == '$H':
            return self.home()
        if line.startswith('$J='):
            self.wait_for_planner()
        elif not line.startswith('$') and not self.wait_for_parser(line):
            return 'Grbl'   # a reset came first: the line is gone
        with self.lock:
            if line == '$X':
                if self.state == 'ALARM':
                    self.state = 'IDLE'
                return 'ok'
            if line.startswith('$J='):
                return self.jog(line[3:])
            if line == '$G':
                self.pub_wcs.publish(String(data=f'G{54 + self.wcs}'))
                return 'ok'
            if line.startswith('$'):
                return 'ok'  # $$, $# ... are only answered, they change nothing here
            if self.state == 'ALARM':
                return 'error:9'
            if self.state not in ('IDLE', 'RUN'):
                return 'error:8'
            return self.gcode(line)

    def wait_for_planner(self):
        """Delay a '$J' while the planner is full, like GRBL holding back its 'ok'."""
        while len(self.queue) >= PLANNER_BLOCKS - 1:     # the current jog takes a block too
            time.sleep(SIM_PERIOD_S)

    def wait_for_parser(self, line):
        """
        Delay a G-code line as GRBL does; return False when a reset drops it meanwhile.

        In a hold nothing is parsed. A plain move needs room in the planner. All other lines wait
        here until the moves before them are done, which GRBL does for M, G4 and G10 only.
        """
        resets = self.resets
        plain = not re.search(r'M|G(4|10|28|30|38\.2|5[4-9]|9[0-2])(?![\d.])', line)
        while self.resets == resets and (
                self.state.startswith('HOLD')
                or self.state == 'RUN' and (not plain or len(self.queue) >= PLANNER_BLOCKS - 1)):
            time.sleep(SIM_PERIOD_S)
        return self.resets == resets

    def home(self):
        """Block like '$H' on the real machine; a reset during homing ends in ALARM."""
        with self.lock:
            if self.state not in ('IDLE', 'ALARM'):
                return 'error:8'
            self.state = 'HOME'
        end = time.monotonic() + HOME_TIME_S
        while time.monotonic() < end and self.state == 'HOME':
            time.sleep(SIM_PERIOD_S)
        with self.lock:
            if self.state != 'HOME':
                return 'ALARM:3'
            self.pos = [0.0, 0.0, 0.0]
            self.state = 'IDLE'
        return 'ok'

    def jog(self, text):
        """Start a jog, or queue it behind the running ones. Called with the lock held."""
        if self.state not in ('IDLE', 'JOG'):
            return 'error:9' if self.state == 'ALARM' else 'error:8'
        words = WORD.findall(text.replace(' ', ''))
        g = [float(v) for k, v in words if k == 'G']
        feed = [float(v) for k, v in words if k == 'F']
        if not feed:
            return 'error:22'
        # A relative jog starts where the last queued one ends.
        jogging = self.state == 'JOG'
        start = self.queue[-1][0] if self.queue else self.target if jogging else self.pos
        absolute = 90.0 in g or (self.absolute and 91.0 not in g)
        target = self.move_target(words, start, absolute, 53.0 in g)
        if jogging:
            self.queue.append((target, feed[-1]))
        else:
            self.start_move(target, feed[-1], 'JOG')
        return 'ok'

    def gcode(self, line):
        """Handle one G-code line in IDLE or RUN. Called with the lock held."""
        if WORD.sub('', line.replace(' ', '')):
            return 'error:20'   # something that is not a word
        words = WORD.findall(line.replace(' ', ''))
        g = [float(v) for k, v in words if k == 'G']
        for k, v in words:
            if k == 'F':
                self.feed = float(v)
        if 90.0 in g:
            self.absolute = True
        if 91.0 in g:
            self.absolute = False
        if any(k == 'M' and float(v) in (0.0, 1.0) for k, v in words):
            self.state = 'HOLD:0'   # program pause until '~'; on_goal waits through HOLD
            return 'ok'
        for code in g:
            if 54.0 <= code <= 59.0:
                self.wcs = int(code) - 54
        if 10.0 in g:
            # P0 = active system, P1 = G54 ... L2: the offset itself; L20: the offset that makes
            # the current position the given work coordinate.
            word = {k: float(v) for k, v in words}
            offset = self.offsets[int(word['P']) - 1 if word['P'] else self.wcs]
            for i, axis in enumerate('XYZ'):
                if axis in word:
                    offset[i] = word[axis] if word['L'] == 2 else self.pos[i] - word[axis]
            return 'ok'
        probing = 38.2 in g
        for code in (0.0, 1.0):
            if code in g:
                self.motion = int(code)
        if not any(k in 'XYZ' for k, _ in words):
            return 'ok'
        if (self.motion == 1 or probing) and self.feed <= 0.0:
            return 'error:22'
        # A line sent ahead starts where the last queued move ends.
        running = self.state == 'RUN'
        start = self.queue[-1][0] if self.queue else self.target if running else self.pos
        target = self.move_target(words, start, self.absolute, 53.0 in g)
        rate = RAPID_MM_MIN if self.motion == 0 and not probing else self.feed
        if probing:
            self.probe_left = self.get_parameter('probe_contact_mm').value
        if running:
            self.queue.append((target, rate))
        else:
            self.start_move(target, rate, 'RUN')
        return 'ok'

    def move_target(self, words, start, absolute, machine_coords):
        """Compute the end point in machine coordinates (mm)."""
        target = list(start)
        for i, axis in enumerate('XYZ'):
            for k, v in words:
                if k != axis:
                    continue
                if machine_coords:
                    target[i] = float(v)
                elif absolute:
                    target[i] = float(v) + self.offsets[self.wcs][i]
                else:
                    target[i] = start[i] + float(v)
        return target

    def start_move(self, target, rate, state):
        """Begin a move; zero-length moves finish at once. Called with the lock held."""
        if math.dist(target, self.pos) == 0.0:
            self.probe_left = None
            return
        self.target, self.rate, self.state = target, rate, state

    # ------------------------------------------------------------ realtime_cmd (patch P3)
    def on_realtime(self, msg):
        """Handle one realtime byte like GRBL does: no reply, effect at once."""
        byte = msg.data
        with self.lock:
            if byte == ord('!'):
                if self.state == 'RUN':
                    self.state, self.hold_time = 'HOLD:1', time.monotonic()
                elif self.state == 'JOG':
                    self.stop('IDLE')  # GRBL: feed hold during a jog cancels the jog
            elif byte == ord('~'):
                if self.state == 'HOLD:0':
                    self.state = 'RUN' if self.target else 'IDLE'   # no target: M0
            elif byte == 0x85:
                if self.state == 'JOG':
                    self.stop('IDLE')
            elif byte == 0x18:
                self.resets += 1
                self.wcs = 0    # a reset selects G54 again
                # Reset while steps are generated loses the position -> ALARM (GRBL alarm 3);
                # an existing alarm stays, a reset from IDLE or HOLD:0 keeps the position.
                alarm = self.state in ('RUN', 'JOG', 'HOME', 'HOLD:1', 'ALARM')
                self.stop('ALARM' if alarm else 'IDLE')
            state = self.state
        self.get_logger().info(f'realtime 0x{byte:02X} -> {state}')

    def stop(self, state):
        """Drop the current move and all queued ones. Called with the lock held."""
        self.target, self.probe_left, self.state = None, None, state
        self.queue = []

    # ------------------------------------------------------------ simulation
    def on_sim(self):
        """Move the simulated axes one step along a straight line at the current rate."""
        with self.lock:
            if self.state == 'HOLD:1' and time.monotonic() - self.hold_time >= HOLD_DECEL_S:
                self.state = 'HOLD:0'
            if self.state not in ('RUN', 'JOG') or self.target is None:
                return
            dist = math.dist(self.target, self.pos)
            step = min(self.rate / 60.0 * SIM_PERIOD_S, dist)
            if self.probe_left is not None and step >= self.probe_left:
                self.advance(self.probe_left, dist)
                self.get_logger().info('[PRB:%.3f,%.3f,%.3f:1]' % tuple(self.pos))
                self.stop('IDLE')
                return
            self.advance(step, dist)
            if self.probe_left is not None:
                self.probe_left -= step
            if step == dist and self.queue:
                self.target, self.rate = self.queue.pop(0)
            elif step == dist:
                if self.probe_left is not None:
                    self.get_logger().warn('ALARM:5 (probe fail, no contact)')
                self.stop('ALARM' if self.probe_left is not None else 'IDLE')

    def advance(self, step, dist):
        """Move `step` mm towards the target. Called with the lock held."""
        if dist == 0.0:
            return      # a queued move to the point where the one before it has ended
        self.pos = [p + (t - p) * step / dist for p, t in zip(self.pos, self.target)]

    # ------------------------------------------------------------ status output (like grbl_ros)
    def publish_status(self):
        """Publish state, position, work offset (m) and tf, as grbl_ros parse_status does."""
        with self.lock:
            name, pos = self.state, [p / 1000.0 for p in self.pos]
            x, y, z = (v / 1000.0 for v in self.offsets[self.wcs])
        stamp = self.get_clock().now().to_msg()
        state = State(state_name=name, state=STATE_CODES[name.split(':')[0]])
        state.header.stamp, state.header.frame_id = stamp, self.machine_id
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = pos
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id = stamp, 'base_link'
        tf.child_frame_id = self.machine_id + '_machine'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = pos
        self.pub_state.publish(state)
        self.pub_mpos.publish(pose)
        self.pub_wco.publish(Vector3(x=x, y=y, z=z))
        self.pub_tf.sendTransform(tf)


def main():
    rclpy.init()
    node = FakeGrbl()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
