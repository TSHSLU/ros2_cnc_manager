#!/usr/bin/env python3
"""
CNC manager: the only node that talks to grbl_ros (ARCHITECTURE.md §3 and §5).

It offers /cnc/* in SI units, checks every command against the state machine, builds GRBL lines
with core/gcode.py and sends them one at a time to /<id>/send_gcode_cmd (dispatcher).

What grbl_ros taught us (docs/PLAN.md log) and how this node copes with it:
- A goal result does not mean "motion done": a goal returns early on hold, '$J' returns at once,
  and grbl_ros can mix up replies. So an activity only ends when a status that arrived after the
  line was sent reports Idle (settle()).
- State and position are only published when someone sends '?', so the manager polls whenever no
  goal is running.
- Realtime bytes (pause, resume, stop) go to /<id>/realtime_cmd (patch P3) and never wait for the
  dispatcher, so they also work while a goal is running.
"""

import json
import math
import threading
import time

from cnc_interfaces.action import MoveTo
from cnc_interfaces.srv import StringCommand
from geometry_msgs.msg import Pose, Vector3
from grbl_msgs.action import SendGcodeCmd
from grbl_msgs.msg import State
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped with tf2)
from tf2_ros import Buffer, TransformException, TransformListener

from .core import gcode, limits
from .core.state_machine import (
    ALARM, DISCONNECTED, HOLD, HOMING, IDLE, JOG, MDI, MOVING, PROBING, REALTIME_MISSING, RUNNING,
    StateMachine)

FEED_HOLD, RESUME, RESET, JOG_CANCEL = ord('!'), ord('~'), 0x18, 0x85
POLL_PERIOD_S = 0.25    # '?' while no goal runs (4 Hz)
WCS_POLLS = 4           # '$G' with every 4th poll (1 Hz)
STATUS_PERIOD_S = 0.2   # /cnc/status (5 Hz)
TICK_PERIOD_S = 0.1     # status timeout check
HOLD_WAIT_S = 3.0       # stop waits this long for Hold:0 before it resets anyway
STATUS_WAIT_S = 1.0     # unlock waits this long for a status that confirms Idle
AT_TARGET_MM = 0.01     # move_to counts as reached within this distance
BASE_FRAME = 'base_link'  # grbl_ros publishes base_link -> <id>_machine with MPos


class CncManager(Node):
    """Serves /cnc/* and drives grbl_ros (or fake_grbl_node) through /<id>/*."""

    def __init__(self):
        super().__init__('cnc_manager')
        # The defaults are the values of config/ttc450.yaml; keep both the same.
        p = self.declare_parameter
        self.machine_id = p('machine_id', 'cnc_001').value
        self.jog_feed = p('jog_feed_mm_min', 600.0).value
        self.move_feed = p('move_feed_mm_min', 500.0).value
        self.probe_max = p('probe_max_mm', 30.0).value
        self.probe_feed = p('probe_feed_mm_min', 50.0).value
        self.probe_plate = p('probe_plate_mm', 12.0).value
        self.limits = (tuple(p('x_limits_mm', [0.0, 455.0]).value),
                       tuple(p('y_limits_mm', [0.0, 462.0]).value),
                       tuple(p('z_limits_mm', [-78.0, 0.0]).value))

        # self.lock guards the state machine and all fields below; it is notified on every
        # status so that waiting commands wake up. dispatch_lock = one goal at a time.
        self.lock = threading.Condition()
        self.dispatch_lock = threading.Lock()
        self.sm = StateMachine()
        self.grbl = ''            # last GRBL state_name, e.g. 'IDLE', 'HOLD:0'
        self.status_seq = 0       # counts GRBL status messages
        self.mpos = (0.0, 0.0, 0.0)   # machine position (mm)
        self.wco = None           # active work offset (mm), None until GRBL has reported it
        self.wcs = None           # active coordinate system, 'G54'..'G59', None = unknown
        self.polls = 0            # counts status polls
        self.jog_target = None    # end point of the queued jog steps (mm)
        self.jog_seq = 0          # status count when the last '$J' goal returned
        # Jog steps go to one sender thread through this slot (mm). Steps that arrive while
        # GRBL is busy add up here instead of each blocking an executor thread: with a full
        # GRBL planner the 'ok' for '$J' is late, and 20 steps/s from the handwheel ring used to
        # take all executor threads, so nothing (not even stop) could run any more.
        self.jog_pending = None
        self.jog_sending = False  # the sender thread has a '$J' on its way to GRBL
        self.stopping = False     # a stop sequence is running; nothing else may start
        self.abort_program = False
        self.program, self.line, self.line_count = '', 0, 0
        self.message = ''

        # A: commands (one at a time). B: pause/resume/stop and everything that must keep
        # running while a command waits: GRBL status, timers, jog, move_to, the action client.
        # Serialize command services, while keeping state updates and control
        # callbacks responsive during long-running commands.
        group_a = MutuallyExclusiveCallbackGroup()
        group_b = ReentrantCallbackGroup()
        grbl = f'/{self.machine_id}/'

        # Track the controller's state and reported machine position.
        self.create_subscription(State, 
                                 grbl + 'state',
                                 self.on_grbl_state,
                                 10,
                                 callback_group=group_b)

        self.create_subscription(
            Pose,
            grbl + 'machine_position',
            self.on_position,
            10,
            callback_group=group_b,
        )

        # Latched like the publishers: GRBL reports the offset only now and then.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Vector3,
            grbl + 'work_offset',
            self.on_work_offset,
            latched,
            callback_group=group_b,
        )

        self.create_subscription(
            String,
            grbl + 'active_wcs',
            self.on_active_wcs,
            latched,
            callback_group=group_b,
        )

        # Send G-code actions and real-time controller commands.
        self.gcode_client = ActionClient(self, SendGcodeCmd, grbl + 'send_gcode_cmd',
                                         callback_group=group_b)
        self.realtime_pub = self.create_publisher(UInt8, grbl + 'realtime_cmd', 10)

        # Publish manager status and joint state for other ROS nodes.
        self.status_pub = self.create_publisher(String, '/cnc/status', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Commands, group A: one at a time.
        self.create_service(Trigger, '/cnc/home', self.on_home, callback_group=group_a)
        self.create_service(Trigger, '/cnc/unlock', self.on_unlock, callback_group=group_a)
        self.create_service(Trigger, '/cnc/probe', self.on_probe, callback_group=group_a)
        self.create_service(StringCommand, '/cnc/send_gcode', self.on_send_gcode, callback_group=group_a)
        self.create_service(StringCommand, '/cnc/start_program', self.on_start_program, callback_group=group_a)

        # Pause, resume and stop, group B: they must get through while a command runs.
        self.create_service(Trigger, '/cnc/pause', self.on_pause, callback_group=group_b)
        self.create_service(Trigger, '/cnc/resume', self.on_resume, callback_group=group_b)
        self.create_service(Trigger, '/cnc/stop', self.on_stop, callback_group=group_b)

        # Handle jog requests in the responsive group so they are not queued
        # behind a long-running command.
        self.create_subscription(
            Vector3,
            '/cnc/jog_step',
            self.on_jog_step,
            10,
            callback_group=group_b,
        )

        # Accept move-to goals and route cancellation requests to the handler.
        self.move_server = ActionServer(
            self,
            MoveTo,
            '/cnc/move_to',
            self.on_move_to,
            cancel_callback=self.on_move_cancel,
            callback_group=group_b,
        )

        # Set up transform lookup and periodic controller/status processing.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(POLL_PERIOD_S, self.on_poll, callback_group=group_b)
        self.create_timer(STATUS_PERIOD_S, self.publish_status, callback_group=group_b)
        self.create_timer(TICK_PERIOD_S, self.on_tick, callback_group=group_b)

        # Send accumulated jog steps from a dedicated background thread.
        threading.Thread(target=self.jog_sender, daemon=True).start()
        self.get_logger().info(f'CNC manager for "{self.machine_id}" started.')

    # ================================================================ helpers

    def realtime_available(self):
        """Patch P3 is active when someone subscribes to realtime_cmd."""
        return self.realtime_pub.get_subscription_count() > 0

    def say(self, text, error=False):
        """Show text in /cnc/status and in the log."""
        self.message = text
        # Two call sites on purpose: rclpy refuses to change the severity of one call site.
        if error:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def answer(self, response, success, message):
        """Fill a Trigger/StringCommand response and report it."""
        response.success, response.message = success, message
        self.say(message, error=not success)
        return response

    def begin(self, command, extra=None):
        """
        Check and apply a command atomically; return '' or the reason for refusing it.

        extra() is an additional check (soft limits) that runs under the lock after the state
        machine allowed the command, so that position and state belong together.
        """
        with self.lock:
            if self.stopping:
                return 'Stopp läuft'
            reason = self.sm.check(command, self.realtime_available())
            if not reason and extra:
                reason = extra()
            if not reason:
                self.sm.apply(command)
            return reason

    def interrupted(self, active):
        """Tell whether stop, alarm or disconnect has ended the activity (they report it)."""
        with self.lock:
            return self.sm.state != active or self.stopping

    def finish(self, active, ok):
        """End an activity unless stop, alarm or disconnect has ended it already."""
        with self.lock:
            if self.sm.state == active and not self.stopping:
                self.sm.finished(ok)

    def realtime(self, byte):
        """Send one realtime byte; it bypasses the dispatcher."""
        self.realtime_pub.publish(UInt8(data=byte))

    def start_thread(self, target, *args):
        """Run a long activity outside the executor so group A stays free for refusals."""
        threading.Thread(target=target, args=args, daemon=True).start()

    # ================================================================ dispatcher

    def send(self, line, on_wait=None, blocking=True):
        """
        Send one line to grbl_ros and wait for the goal result; True means 'ok'.

        Only one goal runs at a time. With blocking=False (status poll) it returns None at
        once when another goal is running. on_wait() is called every 0.2 s while waiting.
        """
        if not self.dispatch_lock.acquire(blocking=blocking):
            return None
        try:
            if not self.gcode_client.server_is_ready():
                return False
            handle = self.wait(self.gcode_client.send_goal_async(
                SendGcodeCmd.Goal(command=line)), on_wait)
            if handle is None or not handle.accepted:
                return False
            result = self.wait(handle.get_result_async(), on_wait)
            return result is not None and result.result.success
        finally:
            self.dispatch_lock.release()

    def wait(self, future, on_wait):
        """
        Block until an rclpy future is done; its callbacks run on other executor threads.

        Returns None when grbl_ros disappeared, was replaced by a new one or ROS shuts down: the
        future would never finish and the dispatcher would stay blocked for good.
        """
        drivers = self.drivers()
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        while not done.wait(0.2):
            if not rclpy.ok() or not self.gcode_client.server_is_ready():
                return None
            if self.drivers() - drivers:
                return None     # restarted; a crashed node stays 'ready' for some seconds
            if on_wait:
                on_wait()
        return future.result()

    def drivers(self):
        """Return the ids of the running grbl_ros nodes (their state publishers)."""
        return {bytes(info.endpoint_gid) for info in
                self.get_publishers_info_by_topic(f'/{self.machine_id}/state')}

    def settle(self, active, since_seq, on_wait=None):
        """
        Wait until a status newer than since_seq reports Idle; waiting continues through HOLD.

        Returns False when stop, an alarm or a disconnect ended the activity.
        """
        while True:
            with self.lock:
                if self.stopping or self.sm.state not in (active, HOLD):
                    return False
                # Not in HOLD: after a pause between two lines GRBL may still report Idle.
                if (self.sm.state == active and self.status_seq > since_seq
                        and self.grbl == 'IDLE'):
                    return True
                self.lock.wait(0.2)
            if on_wait:
                on_wait()

    # ================================================================ data from grbl_ros

    def on_grbl_state(self, msg):
        """Feed the status into the state machine and wake up waiting commands."""
        with self.lock:
            before = self.sm.state
            self.sm.grbl_state(msg.state_name, time.monotonic())
            self.grbl = msg.state_name.upper()
            self.status_seq += 1
            # A jog is over when GRBL is Idle again after the last '$J' was accepted.
            if self.sm.state == JOG and self.grbl == 'IDLE' and self.status_seq > self.jog_seq:
                self.sm.finished()
                self.jog_target = None
            after = self.sm.state
            self.lock.notify_all()
        if after != before and after == ALARM:
            self.say('GRBL meldet ALARM: unlock oder home', error=True)

    def on_position(self, msg):
        """Store MPos (mm) and publish it as /joint_states (m)."""
        p = msg.position
        with self.lock:
            self.mpos = (gcode.m_to_mm(p.x), gcode.m_to_mm(p.y), gcode.m_to_mm(p.z))
        joints = JointState(name=['x', 'y', 'z'], position=[p.x, p.y, p.z])
        joints.header.stamp = self.get_clock().now().to_msg()
        self.joint_pub.publish(joints)

    def on_work_offset(self, msg):
        """Store the active work offset (mm); work position = mpos - wco."""
        with self.lock:
            self.wco = (gcode.m_to_mm(msg.x), gcode.m_to_mm(msg.y), gcode.m_to_mm(msg.z))

    def on_active_wcs(self, msg):
        """Store the active coordinate system ('G54'..'G59')."""
        with self.lock:
            self.wcs = msg.data

    def on_poll(self):
        """Ask GRBL for a status unless a goal is running (grbl_ros polls during goals)."""
        self.send('?', blocking=False)
        # The status does not name the coordinate system. Asking again and again also catches
        # changes nobody announces: a program with G55, or a stop (the reset goes back to G54).
        self.polls += 1
        if self.polls % WCS_POLLS == 0 and self.sm.state in (IDLE, ALARM):
            self.send('$G', blocking=False)

    def on_tick(self):
        """Apply the status timeout of the state machine."""
        with self.lock:
            before = self.sm.state
            self.sm.tick(time.monotonic())
            changed = self.sm.state != before
            if changed:
                # Both may change while GRBL is away: a reset clears G92 and selects G54.
                self.wco = self.wcs = None
                self.lock.notify_all()
        if changed:
            self.say('keine Statusmeldung von grbl_ros: DISCONNECTED', error=True)

    def publish_status(self):
        """Publish /cnc/status as JSON (fields: ARCHITECTURE.md §4)."""
        with self.lock:
            status = {
                'state': self.sm.state,
                'grbl_state': self.grbl,
                'homed': self.sm.homed,
                'mpos': [round(gcode.mm_to_m(v), 6) for v in self.mpos],
                'wco': self.wco and [round(gcode.mm_to_m(v), 6) for v in self.wco],
                'wcs': self.wcs,
                'program': self.program,
                'line': self.line,
                'line_count': self.line_count,
                'message': self.message,
                'realtime_available': self.realtime_available(),
            }
        self.status_pub.publish(String(data=json.dumps(status)))

    # ================================================================ home, unlock, MDI

    def on_home(self, request, response):
        """Start homing ($H); it runs in a thread because it can take long."""
        reason = self.begin('home')
        if reason:
            return self.answer(response, False, reason)
        self.start_thread(self.run_home)
        return self.answer(response, True, 'Homing gestartet')

    def run_home(self):
        with self.lock:
            seq = self.status_seq
        ok = self.send('$H') and self.settle(HOMING, seq)
        self.finish(HOMING, ok)
        if ok:
            self.send('G90')  # a failed probe can leave G91 active; homing does not reset it
        self.say('Homing fertig' if ok else 'Homing fehlgeschlagen oder abgebrochen', not ok)

    def on_unlock(self, request, response):
        """Send $X; the next status decides, because grbl_ros may mis-read the $X reply."""
        reason = self.begin('unlock')
        if reason:
            return self.answer(response, False, reason)
        self.send('$X')
        self.send('G90')  # see run_home
        with self.lock:
            seq = self.status_seq
            self.lock.wait_for(lambda: self.status_seq > seq, STATUS_WAIT_S)
            grbl = self.grbl
        if grbl != 'IDLE':
            return self.answer(response, False, f'unlock: GRBL meldet {grbl or "nichts"}')
        return self.answer(response, True, 'entsperrt (nicht referenziert)')

    def on_send_gcode(self, request, response):
        """MDI: one filtered line, only in IDLE; answers when the line is done."""
        line, reason = gcode.filter_mdi(request.data)
        reason = reason or self.begin('send_gcode')
        if reason:
            return self.answer(response, False, reason)
        with self.lock:
            seq = self.status_seq
        ok = self.send(line)
        settled = ok and self.settle(MDI, seq)
        if settled and 'G5' in line.upper():
            self.send('$G')     # may have selected G54-G59: know it before the answer
        # A stopped line ends as a failed goal too (reset); it was not refused.
        stopped = not ok and self.interrupted(MDI)
        self.finish(MDI, ok)
        if not ok and not stopped:
            return self.answer(response, False,
                               f'error: GRBL hat "{line}" abgelehnt (Details im grbl_ros-Log)')
        if not settled:
            return self.answer(response, False, f'"{line}" unterbrochen ({self.sm.state})')
        return self.answer(response, True, f'ok: {line}')

    # ================================================================ jog

    def on_jog_step(self, msg):
        """One jog step (m): check it and hand it to the sender thread; never waits for GRBL."""
        step = (gcode.m_to_mm(msg.x), gcode.m_to_mm(msg.y), gcode.m_to_mm(msg.z))
        try:
            gcode.jog_line(step, self.jog_feed)
        except ValueError as error:
            return self.say(f'jog_step abgelehnt: {error}', error=True)

        def within_limits():
            base = self.jog_target if self.sm.state == JOG and self.jog_target else self.mpos
            target = limits.step_target(base, step)
            # Without homing MPos means nothing, so limits only apply when homed.
            reason = limits.outside(target, self.limits) if self.sm.homed else ''
            if not reason:
                # Until the last '$J' is accepted, no Idle status may end the jog.
                self.jog_target, self.jog_seq = target, math.inf
                pending = self.jog_pending or (0.0, 0.0, 0.0)
                self.jog_pending = tuple(a + b for a, b in zip(pending, step))
                self.lock.notify_all()
            return reason

        reason = self.begin('jog_step', within_limits)
        if reason:
            self.say(f'jog_step abgelehnt: {reason}', error=True)

    def jog_sender(self):
        """Send the pending jog steps one '$J' at a time (thread, runs for the node's life)."""
        while rclpy.ok():
            with self.lock:
                if not self.lock.wait_for(lambda: self.jog_pending is not None, 1.0):
                    continue
                step, self.jog_pending = self.jog_pending, None
                self.jog_sending = True
            try:
                line = gcode.jog_line(step, self.jog_feed)
            except ValueError:
                line = None  # steps that arrived together cancelled out (+1 and -1)
            ok = line is None or self.send(line)
            with self.lock:
                self.jog_sending = False
                if self.jog_pending is None:
                    self.jog_seq = self.status_seq
                self.lock.notify_all()
            if not ok:
                self.say(f'Jog von GRBL abgelehnt: {line}', error=True)

    # ================================================================ program

    def on_start_program(self, request, response):
        """Check the file on the Jetson, then send it line by line in a thread."""
        path = request.data.strip()
        reason = ''
        try:
            with open(path, encoding='utf-8') as file:
                lines = gcode.program_lines(file.read())
        except OSError as error:
            reason = f'Datei nicht lesbar: {error.strerror}: {path}'
        except ValueError as error:  # includes UnicodeDecodeError
            reason = f'{path}: {error}'
        reason = reason or self.begin('start_program')
        if reason:
            return self.answer(response, False, reason)
        with self.lock:
            self.program, self.line, self.line_count = path, 0, len(lines)
            self.abort_program = False
        self.start_thread(self.run_program, lines)
        return self.answer(response, True, f'Programm gestartet: {len(lines)} Zeilen')

    def run_program(self, lines):
        """Send one line, wait until GRBL is Idle again (through HOLD), then the next."""
        ok, text = True, 'Programm fertig'
        for number, line in enumerate(lines, 1):
            with self.lock:
                if self.abort_program:
                    ok, text = False, f'Programm nach Zeile {number - 1} abgebrochen'
                    break
                # A pause can fall exactly between two lines: go on after the resume.
                self.lock.wait_for(lambda: self.sm.state != HOLD or self.stopping)
                if self.sm.state != RUNNING or self.stopping:
                    return  # stop or alarm report themselves
                self.line, seq = number, self.status_seq
            if not self.send(line):
                if self.interrupted(RUNNING):
                    return  # stopped, not refused: the stop reports itself
                ok, text = False, f'Zeile {number} von GRBL abgelehnt: {line}'
                break
            if not self.settle(RUNNING, seq):
                return
        self.finish(RUNNING, ok)
        self.say(text, error=not ok)

    # ================================================================ pause, resume, stop

    def on_pause(self, request, response):
        """Feed hold; the running line or move_to waits in HOLD."""
        reason = self.begin('pause')
        if reason:
            return self.answer(response, False, reason)
        self.realtime(FEED_HOLD)
        return self.answer(response, True, 'Pause (Feed-Hold)')

    def on_resume(self, request, response):
        """Cycle start; back to the state before the pause."""
        reason = self.begin('resume')
        if reason:
            return self.answer(response, False, reason)
        self.realtime(RESUME)
        return self.answer(response, True, 'weiter')

    def on_stop(self, request, response):
        """Stop as in ARCHITECTURE.md §3; without realtime_cmd only the program runner stops."""
        success, message = self.stop()
        return self.answer(response, success, message)

    def stop(self):
        """Run the stop sequence for the current state; return (success, message)."""
        with self.lock:
            reason = 'Stopp läuft bereits' if self.stopping else self.sm.check(
                'stop', self.realtime_available())
            if reason == REALTIME_MISSING and self.sm.state == RUNNING:
                # The machine cannot be stopped, but at least no further line is sent.
                self.abort_program = True
                reason += '; Programm sendet keine weiteren Zeilen'
            state = self.sm.state
            self.stopping = not reason
            if not reason:
                self.jog_pending = None  # steps not yet sent are dropped, not sent after stop
        if reason:
            return False, reason
        note = ''
        if state == JOG:
            self.realtime(JOG_CANCEL)
            # A '$J' already on its way could reach GRBL after the cancel and start a new jog:
            # wait for it, then cancel once more.
            with self.lock:
                in_flight = self.jog_sending
                self.lock.wait_for(lambda: not self.jog_sending, HOLD_WAIT_S)
            if in_flight:
                self.realtime(JOG_CANCEL)
        elif state in (MDI, MOVING, RUNNING, HOLD, DISCONNECTED):
            # Hold first so that the reset happens at standstill and GRBL keeps its position.
            self.realtime(FEED_HOLD)
            with self.lock:
                if not self.lock.wait_for(lambda: self.grbl == 'HOLD:0', HOLD_WAIT_S):
                    note = ' (Hold:0 nicht erreicht, Reset trotzdem)'
            self.realtime(RESET)
        elif state in (HOMING, PROBING):
            self.realtime(RESET)
        with self.lock:
            self.stopping = False
            if not self.sm.check('stop', True):
                self.sm.apply('stop')
            self.jog_target = None
            self.lock.notify_all()
            state = self.sm.state
        return True, f'gestoppt, Zustand {state}{note}'

    # ================================================================ move_to

    def on_move_cancel(self, goal_handle):
        """Cancel means stop; refuse it when the machine cannot be stopped (no realtime_cmd)."""
        if not self.realtime_available():
            return CancelResponse.REJECT
        self.start_thread(self.stop)
        return CancelResponse.ACCEPT

    def on_move_to(self, goal_handle):
        """Move to a pose (any tf frame) in machine coordinates, with soft limits and feedback."""
        goal = goal_handle.request
        result = MoveTo.Result()
        reason, target = '', None
        try:
            target = self.to_base_mm(goal.target)
        except TransformException as error:
            reason = f'tf: {error}'
        feed = gcode.mps_to_mm_min(goal.feed) if goal.feed > 0.0 else self.move_feed
        reason = reason or self.begin('move_to', lambda: limits.outside(target, self.limits))
        if reason:
            self.say(f'move_to abgelehnt: {reason}', error=True)
            goal_handle.abort()
            result.message = reason
            return result

        def feedback():
            with self.lock:
                mpos = self.mpos
            fb = MoveTo.Feedback(distance_remaining=gcode.mm_to_m(math.dist(target, mpos)))
            fb.current.header.frame_id = BASE_FRAME
            fb.current.header.stamp = self.get_clock().now().to_msg()
            fb.current.pose.position.x, fb.current.pose.position.y, fb.current.pose.position.z = (
                gcode.mm_to_m(v) for v in mpos)
            goal_handle.publish_feedback(fb)

        with self.lock:
            seq = self.status_seq
        ok = self.send(gcode.move_line(target, feed, goal.rapid), feedback)
        settled = ok and self.settle(MOVING, seq, feedback)
        self.finish(MOVING, ok)
        with self.lock:
            missing = math.dist(target, self.mpos)
            state = self.sm.state
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.message = 'abgebrochen (stop)'
        elif settled and missing <= AT_TARGET_MM:
            goal_handle.succeed()
            result.success, result.message = True, 'Ziel erreicht'
        else:
            goal_handle.abort()
            result.message = ('GRBL hat die Bewegung abgelehnt' if not ok else
                              f'nicht am Ziel ({missing:.3f} mm), Zustand {state}')
        self.say(f'move_to: {result.message}', error=not result.success)
        return result

    def to_base_mm(self, target):
        """Transform a PoseStamped to base_link and return (x, y, z) in mm; orientation ignored."""
        if target.header.frame_id not in ('', BASE_FRAME):
            target = self.tf_buffer.transform(target, BASE_FRAME, timeout=Duration(seconds=0.5))
        p = target.pose.position
        return (gcode.m_to_mm(p.x), gcode.m_to_mm(p.y), gcode.m_to_mm(p.z))

    # ================================================================ probe

    def on_probe(self, request, response):
        """Probe Z with G38.2 and set the work Z zero to the plate thickness."""

        def within_limits():
            x, y, z = self.mpos
            return limits.outside((x, y, z - self.probe_max), self.limits)

        reason = self.begin('probe', within_limits)
        if reason:
            return self.answer(response, False, reason)
        self.start_thread(self.run_probe)
        return self.answer(response, True, 'Probe gestartet')

    def run_probe(self):
        probe, restore, set_zero = gcode.probe_lines(
            self.probe_max, self.probe_feed, self.probe_plate)
        with self.lock:
            seq, start_z = self.status_seq, self.mpos[2]
        # Contact = the goal succeeded, GRBL is Idle and Z went down; no contact = GRBL alarm.
        ok = self.send(probe)
        if not ok and not self.gcode_client.server_is_ready():
            # No status will come, so settle() would wait for good. The timeout check turns the
            # state into DISCONNECTED, which clears `homed`.
            self.finish(PROBING, False)
            return self.say('Probe: Verbindung zu grbl_ros verloren', error=True)
        settled = self.settle(PROBING, seq)
        self.send(restore)  # refused in ALARM; unlock and home send G90 again
        with self.lock:
            moved = self.mpos[2] < start_z - 0.001
            state = self.sm.state
        if ok and settled and moved:
            ok = self.send(set_zero)
            self.finish(PROBING, ok)
            if ok:
                return self.say(f'Probe: Kontakt bei Z={self.mpos[2]:.3f} mm, '
                                f'Werkstück-Z0 gesetzt ({set_zero})')
            return self.say(f'Probe: {set_zero} von GRBL abgelehnt', error=True)
        if settled:
            self.finish(PROBING, False)
            return self.say('Probe: GRBL hat die Probe nicht ausgeführt', error=True)
        if state == ALARM:
            self.say(f'Probe: kein Kontakt innerhalb {self.probe_max:.1f} mm, ALARM '
                     '(unlock oder home nötig)', error=True)


def main():
    rclpy.init()
    node = CncManager()
    executor = MultiThreadedExecutor(num_threads=8)  # several commands may wait at once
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
