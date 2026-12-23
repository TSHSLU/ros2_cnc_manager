"""
Handwheel node: Contour ShuttleXpress → /cnc/jog_step and /cnc/stop (ARCHITECTURE.md §7).

Dial: one click = one step of the selected size. Shuttle ring: continuous jog while turned,
stop on release. Buttons: axis X/Y/Z, step size, stop. State for display on /cnc/handwheel.
"""
import glob
import json
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from evdev import InputDevice, ecodes


class HandwheelNode(Node):
    """Reads the Xpress in its own thread and publishes jog steps to the manager."""

    def __init__(self):
        super().__init__('handwheel_node')

        # Create publisher for jog step commands
        self.pub = self.create_publisher(Vector3, '/cnc/jog_step', 10)
        self.state_pub = self.create_publisher(String, '/cnc/handwheel', 10)

        # service client
        self.stop_client = self.create_client(Trigger, '/cnc/stop')

        # Create service server for toggling the handwheel state
        self.handwheel_toggle_srv = self.create_service(
            SetBool, '/cnc/handwheel_toggle', self.handwheel_toggle)

        p = self.declare_parameter
        self.device_glob = p('device_glob', '/dev/input/by-id/*ShuttleXpress*-event-*').value
        self.STEPS = [mm / 1000.0 for mm in p('steps_mm', [1.0, 0.1, 0.01]).value]  # mm -> m
        self.shuttle_step = p('shuttle_step_mm', 0.5).value / 1000.0
        self.Buttons = {
            p('button_x', 260).value: ('axis', 'x'),
            p('button_y', 261).value: ('axis', 'y'),
            p('button_z', 262).value: ('axis', 'z'),
            p('button_step', 263).value: ('step', None),    # cycle the step size
            p('button_stop', 264).value: ('stop', None),    # call /cnc/stop
        }

        # class variables
        self.broadcast_period = 0.05  # shuttle timer -> 20 Hz, see shuttle_step_mm in the yaml
        self.axis = 'x'
        self.step_index = 0
        self.last_dial = None   # last dial counter, None = not known yet
        self.report = {}        # REL events of the current device report, by event code
        self.shuttle = 0        # direction of the shuttle ring: -1, 0, +1
        self.ring_blocked = False   # stop was pressed with the ring held: wait for its release
        self.handwheel_enabled = True   # toggle whether dial and ring are active
        self.dev = None         # device handler

        # The shuttle needs a steady stream of pieces; a timer gives it, the device does not
        # (the ring only sends an event when its position changes).
        self.timer = self.create_timer(self.broadcast_period, self.shuttle_tick)
        # Once per second, so that a GUI that connects later gets the state within 1 s.
        self.create_timer(1.0, self.publish_state)

        # read_loop() blocks until the next event, so it runs in its own thread. Inside a
        # callback it would never return and spin() would stop serving timers and the stop reply.
        # Daemon: the thread must not keep the process alive after Ctrl+C.
        threading.Thread(target=self.read_device, daemon=True).start()

    def read_device(self):
        """Find the device, read it until it is unplugged, then search again (thread)."""
        warned = False
        while rclpy.ok():
            paths = sorted(glob.glob(self.device_glob))
            if not paths:
                if not warned:
                    self.get_logger().warn(f'Handwheel not found ({self.device_glob}), retrying')
                    warned = True
                time.sleep(1.0)
                continue
            try:
                self.dev = InputDevice(paths[0])
                # Exclusive: otherwise the desktop also receives the buttons and the wheel.
                self.dev.grab()
                self.get_logger().info(f'Handwheel connected: {paths[0]}')
                self.last_dial = None   # the dial counter is absolute; a new device starts anew
                self.report = {}
                self.ring_blocked = False
                self.publish_state()
                for ev in self.dev.read_loop():
                    self.on_event(ev)
            except OSError as e:
                self.get_logger().warn(f'Handwheel lost: {e}')
            self.dev = None
            warned = False
            if self.shuttle != 0:
                # Unplugged while jogging continuously: stop now instead of running out the queue.
                self.shuttle = 0
                self.call_stop()
            self.publish_state()
            time.sleep(1.0)

    def on_event(self, ev):
        """Collect the events of one device report; act when the report ends (SYN_REPORT)."""
        # The kernel drops relative events with value 0, so the ring never reports 'back at 0'.
        # The release only shows as a report that holds nothing but the unchanged dial counter,
        # which is why reports are evaluated as a whole (see wheel_report()).
        if ev.type == ecodes.EV_KEY and ev.value == 1:           # button pressed
            print('button', ev.code)
            self.button(code=ev.code)
        elif ev.type == ecodes.EV_REL and ev.code in (ecodes.REL_WHEEL, ecodes.REL_DIAL):
            self.report[ev.code] = ev.value
        elif ev.type == ecodes.EV_SYN and ev.code == ecodes.SYN_REPORT and self.report:
            print('report', self.report)
            if self.handwheel_enabled:
                self.wheel_report(self.report.get(ecodes.REL_WHEEL),
                                  self.report.get(ecodes.REL_DIAL))
            self.report = {}

    def wheel_report(self, ring, counter):
        """
        Evaluate one report of ring position and dial counter (None = not in the report).

        - ring turned: report with the ring position (and the unchanged counter)
        - ring released: report with only the unchanged counter
        - dial turned: report with a changed counter
        A counter of 0 is dropped by the kernel as well; then a release would be invisible.
        """
        if ring is not None:
            if counter is None:
                # Without the counter in the report we could not see the release: refuse, and
                # stop a running jog (the dial was turned to 0 while the ring was held).
                self.get_logger().warn('Dauer-Jog gesperrt (Zählerstand 0): Rad eine Raste drehen')
                ring = 0
            self.wheel(ring)
        elif counter is not None and counter == self.last_dial:
            self.wheel(0)
        elif counter is not None:
            self.ring_blocked = False   # no ring position in the report: the ring is released
            self.dial(counter)
        if counter is not None:
            self.last_dial = counter

    def button(self, code):
        """Handle button press events."""
        action, value = self.Buttons.get(code, (None, None))
        if action == 'axis':
            # change axis
            self.axis = value
            self.get_logger().info(f'Axis changed to {self.axis}')
        elif action == 'step':
            # cycle the step size
            self.step_index = (self.step_index + 1) % len(self.STEPS)
            self.get_logger().info(f'Step size changed to {self.STEPS[self.step_index]}')
        elif action == 'stop':
            self.get_logger().info('Stop button pressed')
            # Otherwise shuttle_tick() would start a new jog as soon as the stop is done.
            self.ring_blocked = self.shuttle != 0 or self.ring_blocked
            self.shuttle = 0
            self.call_stop()
        self.publish_state()

    def dial(self, counter):
        """Handle a turn of the dial: one click = one step."""
        print('dial raw', counter)
        if self.last_dial is not None and self.shuttle == 0:  # ignored while the ring is held
            # Counter 0..255 with wrap-around → step of -1 / +1
            step = (counter - self.last_dial + 128) % 256 - 128
            print('  jog step', step)
            if step != 0:
                self.send_jog(step * self.STEPS[self.step_index])

    def wheel(self, position):
        """Handle the shuttle ring: -7..+7, 0 = released; only the direction is used (v1)."""
        direction = (position > 0) - (position < 0)
        if self.ring_blocked and direction != 0:
            return
        self.ring_blocked = False
        if direction == self.shuttle:
            return
        released = direction == 0
        self.shuttle = direction
        if released:
            # GRBL has no 'jog until released': the queued pieces are discarded with a jog
            # cancel (0x85), which the manager sends for /cnc/stop in JOG.
            self.call_stop()
        self.publish_state()

    def shuttle_tick(self):
        """While the ring is turned, send one piece per tick (timer, 20 Hz)."""
        if self.handwheel_enabled and self.shuttle != 0:
            self.send_jog(self.shuttle * self.shuttle_step)

    def send_jog(self, distance):
        """Send a jog step of distance (m, with sign) on the selected axis."""
        msg = Vector3()
        msg.x = distance if self.axis == 'x' else 0.0
        msg.y = distance if self.axis == 'y' else 0.0
        msg.z = distance if self.axis == 'z' else 0.0
        self.pub.publish(msg)
        self.get_logger().debug(f'Jog {self.axis} {distance:+.5f} m')

    def call_stop(self):
        """Call /cnc/stop without waiting: a blocking call would hold up this thread or spin."""
        if not self.stop_client.service_is_ready():
            self.get_logger().warn('/cnc/stop not available (cnc_manager running?)')
            return
        future = self.stop_client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f: self.get_logger().info(f'/cnc/stop: {f.result().message}'))

    def handwheel_toggle(self, request, response):
        """Switch dial and ring on or off; the stop button always works."""
        self.handwheel_enabled = request.data
        self.ring_blocked = False   # a release is not seen while switched off
        self.last_dial = None   # else the first click jumps by everything turned while off
        if not self.handwheel_enabled and self.shuttle != 0:
            self.shuttle = 0
            self.call_stop()    # switched off while the ring is held
        self.publish_state()

        response.success = True
        response.message = 'Handwheel enabled' if self.handwheel_enabled else 'Handwheel disabled'
        self.get_logger().info(response.message)
        return response

    def publish_state(self):
        """Publish the handwheel state for display (JSON like /cnc/status)."""
        state = {'connected': self.dev is not None, 'enabled': self.handwheel_enabled,
                 'axis': self.axis,
                 'step_mm': self.STEPS[self.step_index] * 1000.0, 'shuttle': self.shuttle}
        self.state_pub.publish(String(data=json.dumps(state)))

    def destroy_node(self):
        """Ungrab the input device before destroying the node, so the desktop gets it back."""
        if self.dev:
            try:
                self.dev.ungrab()
            except OSError:
                pass    # already unplugged
            print('Input device released and node destroyed')
        super().destroy_node()


def main(args=None):
    print('Handwheel node starting...')

    rclpy.init(args=args)

    handwheel_node = HandwheelNode()
    try:
        rclpy.spin(handwheel_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass    # Ctrl+C or launch shutdown: a normal end, no traceback

    # Destroy the node and shutdown ROS
    handwheel_node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
