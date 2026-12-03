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
from std_srvs.srv import Trigger
from evdev import InputDevice, ecodes


class HandwheelNode(Node):
    """Reads the Xpress in its own thread and publishes jog steps to the manager."""

    def __init__(self):
        super().__init__('handwheel_node')
        # Create publisher for jog step commands
        self.pub = self.create_publisher(Vector3, '/cnc/jog_step', 10)
        self.state_pub = self.create_publisher(String, '/cnc/handwheel', 10)
        self.stop_client = self.create_client(Trigger, '/cnc/stop')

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
        self.last_dial = None
        self.shuttle = 0        # direction of the shuttle ring: -1, 0, +1
        self.dev = None

        # The shuttle needs a steady stream of pieces; a timer gives it, the device does not
        # (the ring only sends an event when its position changes).
        self.timer = self.create_timer(self.broadcast_period, self.shuttle_tick)
        # Once per second, so that a web page that connects later gets the state within 1 s.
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
        """Dispatch one input event."""
        if ev.type == ecodes.EV_KEY and ev.value == 1:           # button pressed
            print('button', ev.code)
            self.button(code=ev.code)
        elif ev.type == ecodes.EV_REL and ev.code == ecodes.REL_DIAL:
            print('dial', ev.value)
            self.dial(ev)
        elif ev.type == ecodes.EV_REL and ev.code == ecodes.REL_WHEEL:
            print('wheel', ev.value)
            self.wheel(ev)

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
            self.call_stop()
        self.publish_state()

    def dial(self, ev):
        """Handle dial rotation events: one click = one step."""
        print('dial raw', ev.value)
        if self.last_dial is not None and self.shuttle == 0:  # ignored while the ring is held
            # Counter 0..255 with wrap-around → step of -1 / +1
            step = (ev.value - self.last_dial + 128) % 256 - 128
            print('  jog step', step)
            if step != 0:
                self.send_jog(step * self.STEPS[self.step_index])
        self.last_dial = ev.value

    def wheel(self, ev):
        """Handle the shuttle ring: -7..+7, only the direction is used (v1)."""
        direction = (ev.value > 0) - (ev.value < 0)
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
        if self.shuttle != 0:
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

    def publish_state(self):
        """Publish the handwheel state for display (JSON like /cnc/status)."""
        state = {'connected': self.dev is not None, 'axis': self.axis,
                 'step_mm': self.STEPS[self.step_index] * 1000.0, 'shuttle': self.shuttle}
        self.state_pub.publish(String(data=json.dumps(state)))

    def destroy_node(self):
        """Ungrab the input device before destroying the node, so the desktop gets it back."""
        if self.dev:
            try:
                self.dev.ungrab()
            except OSError:
                pass    # already unplugged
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
