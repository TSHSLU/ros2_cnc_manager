"""
CNC manager: the only node that talks to grbl_ros (ARCHITECTURE.md §3 and §5).

It offers /cnc/* in SI units, checks every command against the state machine, builds GRBL lines
with core/gcode.py and sends them one at a time to /<id>/send_gcode_cmd (dispatcher).

How grbl_ros behaves and how this node copes with it:
- A goal result alone does not end an activity ('$J' returns at once, for example). It ends when a
  status that arrived after the line was sent reports Idle (settle()).
- State and position come from its own status timer (status_rate_hz). When they do not, because
  the timer is off or the driver is an older one, the manager polls with '?' whenever no goal is
  running.
- Realtime bytes (pause, resume, stop) go to /<id>/realtime_cmd (patch P3) and never wait for the
  dispatcher, so they also work while a goal is running.

Tracking (/cnc/tracking on, targets on /cnc/target_pose): the machine follows the newest target
until the mode is switched off, stopped, or the targets stop coming. See core/tracking.py for how.
"""

import json
import math
import threading
import time

from cnc_interfaces.action import MoveTo
from cnc_interfaces.srv import StringCommand
from geometry_msgs.msg import Pose, PoseStamped, Vector3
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
from std_srvs.srv import SetBool, Trigger
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped with tf2)
from tf2_ros import Buffer, TransformException, TransformListener

from .core import gcode, limits
from .core.state_machine import (
    ALARM, DISCONNECTED, HOLD, HOMING, IDLE, JOG, MDI, MOVING, PROBING, REALTIME_MISSING, RUNNING,
    StateMachine)
from .core.tracking import Tracker

FEED_HOLD, RESUME, RESET, JOG_CANCEL = ord('!'), ord('~'), 0x18, 0x85
POLL_PERIOD_S = 0.25    # '?' while no goal runs and no status comes by itself (4 Hz)
WCS_POLLS = 4           # '$G' with every 4th poll (1 Hz)
STATUS_PERIOD_S = 0.2   # /cnc/status (5 Hz)
TICK_PERIOD_S = 0.1     # status timeout check
HOLD_WAIT_S = 3.0       # stop waits this long for Hold:0 before it resets anyway
STATUS_WAIT_S = 1.0     # unlock waits this long for a status that confirms Idle
AT_TARGET_MM = 0.01     # move_to counts as reached within this distance
TF_WAIT_S = 0.5         # move_to waits this long for the transform of its target
TRACK_TF_WAIT_S = 0.1   # shorter for tracking: the next target is already on its way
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
        p('stream_program', True)       # read at every program start, see run_program()
        self.track_feed = p('track_feed_mm_min', 600.0).value
        self.track_period = p('track_period_s', 0.05).value
        self.track_queue = p('track_queue_s', 0.2).value
        self.track_timeout = p('track_timeout_s', 0.5).value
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
        self.jog_sending = False  # a '$J' (jog step or tracking) is on its way to GRBL
        self.tracker = None       # core/tracking.py while the tracking mode is on
        self.target_reason = ''   # why the last tracking target was ignored, '' = it was not
        self.stopping = False     # a stop sequence is running; nothing else may start
        self.abort_program = False
        self.program, self.line, self.line_count = '', 0, 0
        self.message = ''

        # Group A: commands, one at a time. Group B: everything that must keep running while a
        # command waits (GRBL status, timers, jog, move_to, pause/resume/stop). Tracking targets
        # have their own group: one that waits for tf must not take more than one thread.
        group_a = MutuallyExclusiveCallbackGroup()
        group_b = ReentrantCallbackGroup()
        group_targets = MutuallyExclusiveCallbackGroup()
        # Latched like the publishers: GRBL reports the work offset only now and then.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grbl = f'/{self.machine_id}/'

        # /<id>/*: the driver (grbl_ros or fake_grbl_node)
        for msg_type, topic, callback, qos in (
                (State, grbl + 'state', self.on_grbl_state, 10),
                (Pose, grbl + 'machine_position', self.on_position, 10),
                (Vector3, grbl + 'work_offset', self.on_work_offset, latched),
                (String, grbl + 'active_wcs', self.on_active_wcs, latched),
                (Vector3, '/cnc/jog_step', self.on_jog_step, 10)):
            self.create_subscription(msg_type, topic, callback, qos, callback_group=group_b)
        # Depth 1: only the newest target counts, older ones must not queue up.
        self.create_subscription(PoseStamped, '/cnc/target_pose', self.on_target_pose, 1,
                                 callback_group=group_targets)
        self.gcode_client = ActionClient(self, SendGcodeCmd, grbl + 'send_gcode_cmd',
                                         callback_group=group_b)
        self.realtime_pub = self.create_publisher(UInt8, grbl + 'realtime_cmd', 10)

        # /cnc/*: the interface for GUI, handwheel and other nodes
        self.status_pub = self.create_publisher(String, '/cnc/status', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        for srv_type, name, callback, group in (
                (Trigger, 'home', self.on_home, group_a),
                (Trigger, 'unlock', self.on_unlock, group_a),
                (Trigger, 'probe', self.on_probe, group_a),
                (StringCommand, 'send_gcode', self.on_send_gcode, group_a),
                (StringCommand, 'start_program', self.on_start_program, group_a),
                (SetBool, 'tracking', self.on_tracking, group_b),
                (Trigger, 'pause', self.on_pause, group_b),
                (Trigger, 'resume', self.on_resume, group_b),
                (Trigger, 'stop', self.on_stop, group_b)):
            self.create_service(srv_type, '/cnc/' + name, callback, callback_group=group)
        self.move_server = ActionServer(self, MoveTo, '/cnc/move_to', self.on_move_to,
                                        cancel_callback=self.on_move_cancel,
                                        callback_group=group_b)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(POLL_PERIOD_S, self.on_poll, callback_group=group_b)
        self.create_timer(STATUS_PERIOD_S, self.publish_status, callback_group=group_b)
        self.create_timer(TICK_PERIOD_S, self.on_tick, callback_group=group_b)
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
        """Fill a Trigger/SetBool/StringCommand response and report it."""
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

    def send(self, line, on_wait=None, blocking=True, no_wait=False):
        """
        Send one line to grbl_ros and wait for the goal result; True means 'ok'.

        Only one goal runs at a time. With blocking=False (status poll) it returns None at
        once when another goal is running. on_wait() is called every 0.2 s while waiting.
        With no_wait=True the goal ends when GRBL has accepted the line, not when the move is done.
        """
        if not self.dispatch_lock.acquire(blocking=blocking):
            return None
        try:
            if not self.gcode_client.server_is_ready():
                return False
            handle = self.wait(self.gcode_client.send_goal_async(
                SendGcodeCmd.Goal(command=line, no_wait=no_wait)), on_wait)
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

    def run_line(self, active, line, on_wait=None):
        """Send a line and wait until its motion is over; return (accepted, completed)."""
        with self.lock:
            seq = self.status_seq
        accepted = self.send(line, on_wait)
        return accepted, accepted and self.settle(active, seq, on_wait)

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
            self.mpos = gcode.point_mm(p)
        joints = JointState(name=['x', 'y', 'z'], position=[p.x, p.y, p.z])
        joints.header.stamp = self.get_clock().now().to_msg()
        self.joint_pub.publish(joints)

    def on_work_offset(self, msg):
        """Store the active work offset (mm); work position = mpos - wco."""
        with self.lock:
            self.wco = gcode.point_mm(msg)

    def on_active_wcs(self, msg):
        """Store the active coordinate system ('G54'..'G59')."""
        with self.lock:
            self.wcs = msg.data

    def on_poll(self):
        """Ask GRBL for a status, unless grbl_ros sends it by itself or a goal is running."""
        last = self.sm.last_status
        # Half a period: with the driver's timer off, the last status is our own previous poll.
        if last is None or time.monotonic() - last > POLL_PERIOD_S / 2:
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
        """Home and wait until GRBL is Idle (thread)."""
        _, ok = self.run_line(HOMING, '$H')
        self.finish(HOMING, ok)
        if ok:
            self.send('G90')  # a failed probe can leave G91 active; homing does not reset it
        self.say('Homing fertig' if ok else 'Homing fehlgeschlagen oder abgebrochen', not ok)

    def on_unlock(self, request, response):
        """Send $X; the next status decides, not the reply to $X."""
        reason = self.begin('unlock')
        if reason:
            return self.answer(response, False, reason)
        self.send('$X')
        self.send('G90')  # see run_home
        with self.lock:
            self.sm.old_alarm = False   # '$X' is through: an ALARM reported from now on is real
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
        ok, settled = self.run_line(MDI, line)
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
        step = gcode.point_mm(msg)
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
                self.jog_pending = limits.step_target(self.jog_pending or (0.0, 0.0, 0.0), step)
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

    # ================================================================ tracking

    def on_tracking(self, request, response):
        """Switch the tracking mode on (homed and idle only) or off (stops the motion)."""
        if not request.data:
            success, message = self.stop(only_tracking=True)
            return self.answer(response, success, message)

        def start():
            self.target_reason = ''
            self.tracker = Tracker(self.mpos, time.monotonic(), self.track_feed,
                                   self.track_queue, self.track_timeout)
            return ''

        reason = self.begin('tracking', start)
        if reason:
            return self.answer(response, False, reason)
        self.start_thread(self.run_tracking, self.tracker)
        return self.answer(response, True, 'Tracking ein, warte auf Ziele auf /cnc/target_pose')

    def on_target_pose(self, msg):
        """
        Take the newest target (any tf frame) while the tracking mode is on, else ignore it.

        A target that cannot be used is reported once, not with every message: targets arrive
        many times per second. The machine then stays with the last valid target.
        """
        if not self.sm.tracking():
            return
        target = None
        try:
            target = self.to_base_mm(msg, TRACK_TF_WAIT_S)
            reason = limits.outside(target, self.limits)
        except TransformException as error:
            reason = f'tf: {error}'
        with self.lock:
            if self.tracker is None:
                return      # stopped in the meantime
            self.tracker.new_target(None if reason else target, time.monotonic())
            changed = bool(reason) != bool(self.target_reason)
            self.target_reason = reason
        if changed:
            self.say(f'Tracking: Ziel ignoriert: {reason}' if reason else
                     'Tracking: Ziel wieder gültig', error=bool(reason))

    def run_tracking(self, tracker):
        """
        Send one piece per period towards the newest target until the mode ends (thread).

        A fixed period instead of one piece per target message, so that the motion does not
        depend on how fast or how evenly the targets arrive.
        """
        sent_seq = self.status_seq      # status count when the last piece was accepted
        while rclpy.ok():
            started = time.monotonic()
            with self.lock:
                # Another tracker: switched off and on again, the new one has its own thread.
                if self.stopping or self.tracker is not tracker or not self.sm.tracking():
                    return
                paused = self.sm.state == HOLD
                idle = self.grbl == 'IDLE' and self.status_seq > sent_seq
                tracker.measured(self.mpos, stopped=paused or idle)
                silent = not paused and tracker.timed_out(started)
                point = None if paused or silent else tracker.next_piece()
                self.jog_sending = point is not None
            if silent:
                return self.end_tracking(f'kein Ziel seit {self.track_timeout} s')
            if point:
                accepted = self.send(gcode.track_line(point, self.track_feed))
                with self.lock:
                    self.jog_sending = False
                    sent_seq = self.status_seq
                    self.lock.notify_all()
                if not accepted:
                    return self.end_tracking('Bewegung von GRBL abgelehnt')
            time.sleep(max(0.0, started + self.track_period - time.monotonic()))

    def end_tracking(self, reason):
        """Stop the motion and leave the tracking mode, unless something else has ended it."""
        if self.stop(only_tracking=True)[0]:
            self.say(f'Tracking beendet: {reason}', error=True)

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
        """
        Stream the lines: each one follows as soon as GRBL has accepted the one before.

        So GRBL always knows the next moves and does not stop between two lines. When its planner
        is full (about 15 moves), it holds the 'ok' back; that slows the sending down by itself.
        self.line is therefore the line sent, the machine is up to a full planner behind.
        Only the last line waits until GRBL is Idle again (through HOLD). With the parameter
        stream_program off, every line does.
        """
        stream = self.get_parameter('stream_program').value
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
                self.line = number
            if stream and number < len(lines):
                ok = settled = self.send(line, no_wait=True)
            else:
                ok, settled = self.run_line(RUNNING, line)
            if not ok:
                if self.interrupted(RUNNING):
                    return  # stopped, not refused: the stop reports itself
                text = f'Zeile {number} von GRBL abgelehnt: {line}'
                break
            if not settled:
                return
        if not ok and stream:
            # The lines before the bad one are still being driven: not finished before they are.
            self.run_line(RUNNING, gcode.WAIT_LINE)
            if self.interrupted(RUNNING):
                return
        self.finish(RUNNING, ok)
        self.say(text, error=not ok)

    # ================================================================ pause, resume, stop

    def on_pause(self, request, response):
        """
        Feed hold; the running line or move_to waits in HOLD.

        Tracking moves with jogs, which GRBL cannot hold, only cancel. That is enough: after the
        resume, new pieces lead on to the newest target.
        """
        tracking = self.sm.tracking()
        reason = self.begin('pause')
        if reason:
            return self.answer(response, False, reason)
        if tracking:
            self.cancel_jog()
        else:
            self.realtime(FEED_HOLD)
        return self.answer(response, True, 'Pause (Feed-Hold)')

    def on_resume(self, request, response):
        """Cycle start; back to the state before the pause."""
        tracking = self.sm.tracking()
        reason = self.begin('resume')
        if reason:
            return self.answer(response, False, reason)
        if not tracking:    # there GRBL is idle and has nothing to resume
            self.realtime(RESUME)
        return self.answer(response, True, 'weiter')

    def on_stop(self, request, response):
        """Stop as in ARCHITECTURE.md §3; without realtime_cmd only the program runner stops."""
        success, message = self.stop()
        return self.answer(response, success, message)

    def cancel_jog(self):
        """
        Stop a jog and drop the queued ones (0x85); GRBL keeps its position and needs no reset.

        A '$J' already on its way could reach GRBL after the cancel and start a new jog: wait for
        it, then cancel once more.
        """
        self.realtime(JOG_CANCEL)
        with self.lock:
            in_flight = self.jog_sending
            self.lock.wait_for(lambda: not self.jog_sending, HOLD_WAIT_S)
        if in_flight:
            self.realtime(JOG_CANCEL)

    def stop(self, only_tracking=False):
        """
        Run the stop sequence for the current state; return (success, message).

        only_tracking=True stops nothing but the tracking mode, so that switching it off late
        cannot stop a move that has been started since.
        """
        with self.lock:
            reason = 'Stopp läuft bereits' if self.stopping else self.sm.check(
                'stop', self.realtime_available())
            tracking = self.sm.tracking()
            if only_tracking and not tracking:
                reason = 'Tracking ist nicht eingeschaltet'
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
        if state == JOG or tracking:
            self.cancel_jog()
        elif state in (MDI, MOVING, RUNNING, HOLD, DISCONNECTED):
            # Hold first so that the reset happens at standstill and GRBL keeps its position.
            # Only a status from after the hold counts: right after a resume, the last one can
            # still be the 'HOLD:0' of the pause, and a reset while moving loses the position.
            with self.lock:
                seq = self.status_seq
            self.realtime(FEED_HOLD)
            with self.lock:
                if not self.lock.wait_for(lambda: self.grbl == 'HOLD:0'
                                          and self.status_seq > seq + 1, HOLD_WAIT_S):
                    note = ' (Hold:0 nicht erreicht, Reset trotzdem)'
            self.realtime(RESET)
        elif state in (HOMING, PROBING):
            self.realtime(RESET)
        with self.lock:
            self.stopping = False
            if not self.sm.check('stop', True):
                self.sm.apply('stop')
            self.jog_target = self.tracker = None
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
            target = self.to_base_mm(goal.target, TF_WAIT_S)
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

        ok, settled = self.run_line(MOVING, gcode.move_line(target, feed, goal.rapid), feedback)
        self.finish(MOVING, ok)
        with self.lock:
            if settled:     # the last position message may still be on its way
                self.lock.wait_for(lambda: math.dist(target, self.mpos) <= AT_TARGET_MM,
                                   STATUS_WAIT_S)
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

    def to_base_mm(self, target, wait_s):
        """
        Transform a PoseStamped to base_link and return (x, y, z) in mm; orientation ignored.

        Waits up to wait_s for the transform and raises TransformException without one.
        """
        if target.header.frame_id not in ('', BASE_FRAME):
            target = self.tf_buffer.transform(target, BASE_FRAME,
                                              timeout=Duration(seconds=wait_s))
        return gcode.point_mm(target.pose.position)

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
        """Probe down and set the work Z zero after contact (thread)."""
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
