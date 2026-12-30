"""
End-to-end check of the program streaming without the machine.

Start the stack as described in check_tracking.py (simulator, or grbl_emulator.py with grbl_node
under the name 'grbl_emulated'), then:

    python3 test/check_program.py       # takes about a minute
"""

import random
import sys
import tempfile
import threading
import time

from check_tracking import Check, SIMULATED
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter

FEED = 600      # mm/min = 10 mm/s


class CheckProgram(Check):
    """Runs programs through /cnc/start_program and watches position and GRBL state."""

    def __init__(self):
        super().__init__()
        self.grbl_states = []       # every GRBL state seen in /cnc/status
        self.parameters = self.create_client(SetParameters, '/cnc_manager/set_parameters')

    def on_status(self, msg):
        super().on_status(msg)
        self.grbl_states.append(self.status['grbl_state'])

    def start(self, *lines):
        """Write the lines to a file and start it (the manager reads it before it answers)."""
        with tempfile.NamedTemporaryFile('w', suffix='.nc') as file:
            file.write('\n'.join(lines) + '\n')
            file.flush()
            answer = self.call('start_program', file.name)
        self.until(self.state('RUNNING', 'HOLD'), 1.0)
        self.grbl_states.clear()
        return answer

    def finish(self, timeout=60.0):
        """Wait for the end of the program; return its duration and whether the axes stood."""
        took = self.until(self.state('IDLE', 'ALARM', 'DISCONNECTED'), timeout)
        before = self.position
        time.sleep(0.4)
        return took, before == self.position

    def go(self, x):
        self.move_to((x, 50.0, -10.0))
        self.until(self.at((x, 50.0, -10.0)), 1.0)
        self.until(self.state('IDLE'), 1.0)

    def at_x(self, x):
        return self.at((x, 50.0, -10.0))()

    def run(self):
        self.until(lambda: self.status and self.position)
        self.call('home')
        self.until(self.state('HOMING'), 1.0)
        self.expect('home', self.until(self.state('IDLE'), 30.0) and self.status['homed'])
        segments = [f'G1 X{20 + i}' for i in range(1, 101)]

        # 100 mm in 100 pieces at 10 mm/s take 10 s when nothing stops in between.
        times = {}
        for stream in (False, True):
            value = Parameter('stream_program', value=stream).to_parameter_msg()
            self.result(self.parameters.call_async(SetParameters.Request(parameters=[value])))
            self.go(20.0)
            self.start('G21 G90 G54', f'F{FEED}', *segments)
            count, begin = self.positions, time.monotonic()
            idle_seen = self.until(self.state('IDLE'), 90.0)
            rate = (self.positions - count) / (time.monotonic() - begin)
            times[stream] = idle_seen
            stops = 'IDLE' in self.grbl_states[2:-3]
            self.expect(f'100 pieces, stream={stream}', self.at_x(120.0),
                        f'{idle_seen:.1f} s, position {rate:.1f} Hz, stop seen: {stops}')
        self.expect('streaming does not stop', times[True] < 11.0 and not stops)
        self.expect('status while streaming', rate > 12.0, f'{rate:.1f} Hz')

        self.check_pause_stop(segments)
        self.check_errors(segments)
        self.check_end()
        print('all ok' if not self.failed else f'{self.failed} failed')

    def check_pause_stop(self, segments):
        self.go(20.0)
        self.start(f'G90 F{FEED}', *segments)
        time.sleep(2.0)
        self.expect('pause', self.call('pause').success)
        self.expect('stands still in HOLD', self.still() and self.state('HOLD')(),
                    f'X{self.position[0]:.1f}, line {self.status["line"]}')
        time.sleep(3.0)     # longer than the status timeout of the manager
        self.expect('connection stays during the pause', self.state('HOLD')())
        self.expect('resume', self.call('resume').success)
        _, stood = self.finish()
        self.expect('finished after the pause', stood and self.at_x(120.0), self.status['message'])

        for paused in (False, True):
            self.go(20.0)
            self.start(f'G90 F{FEED}', *segments)
            time.sleep(1.5)
            if paused:
                self.call('pause')
            answer = self.call('stop')
            x = self.position[0]
            self.expect(f'stop, paused={paused}', answer.success and self.still()
                        and self.state('IDLE')() and self.status['homed'] and x < 60.0,
                        f'X{x:.1f}: {answer.message}')
            time.sleep(1.0)
            self.expect('no line follows the stop', self.position[0] < x + 1.0
                        and self.state('IDLE')())
        good = 0
        for _ in range(10):     # the last status can still be the hold of the pause
            self.go(20.0)
            self.start(f'G90 F{FEED}', *segments)
            time.sleep(0.5)
            self.call('pause')
            time.sleep(0.3)
            self.call('resume')
            time.sleep(random.uniform(0.0, 0.1))
            self.call('stop')
            good += self.still() and self.state('IDLE')() and self.status['homed']
            if not self.status['homed']:
                self.call('home')
                self.until(self.state('HOMING'), 1.0)
                self.until(self.state('IDLE'), 30.0)
        self.expect('stop right after a resume keeps the position', good == 10, f'{good}/10')

        self.go(20.0)
        self.start(f'G90 F{FEED}', 'G1 X25')
        self.expect('next program after a stop', self.finish()[1] and self.at_x(25.0),
                    self.status['message'])

    def check_errors(self, segments):
        self.go(20.0)
        self.start(f'G90 F{FEED}', *segments[:20], 'G1 X=5', *segments[20:])
        _, stood = self.finish()
        self.expect('bad line: the lines before it are done, none after it', stood
                    and self.at_x(40.0) and 'Zeile 22' in self.status['message'],
                    f'X{self.position[0]:.2f}: {self.status["message"]}')
        self.expect('ready again', self.state('IDLE')() and self.status['homed'])

    def check_end(self):
        """Check that no program counts as finished while the machine still moves."""
        self.go(20.0)
        self.start(f'G90 F{FEED}', *segments_to(30), 'G90')
        self.expect('last line without a move', self.finish()[1] and self.at_x(30.0))
        self.start('G90', 'M5', 'G4 P0.01', f'G1 X40 F{FEED}')
        self.expect('move after a wait line', self.finish()[1] and self.at_x(40.0))
        self.start('G90', f'G1 X45 F{FEED}', 'M0', 'G1 X50')
        self.until(self.state('HOLD'), 5.0)
        self.expect('M0 pauses', self.still() and self.at_x(45.0) and self.state('HOLD')())
        self.call('resume')
        self.expect('goes on after M0', self.finish()[1] and self.at_x(50.0))
        good, x = 0, 50.0
        for _ in range(25):
            x = 50.0 if x > 80.0 else x + random.choice((0.5, 2.0, 5.0))
            tail = random.choice(([], ['G90'], ['M5'], ['G21']))
            before = random.choice(([], ['M5'], ['G4 P0.01']))
            self.start('G90', *before, f'G1 X{x} F{FEED}', *tail)
            _, stood = self.finish()
            good += stood and self.at_x(x)
        self.expect('25 short programs end at standstill', good == 25, f'{good}/25')


def segments_to(x_end):
    return [f'G1 X{x}' for x in range(21, x_end + 1)]


def main():
    rclpy.init()
    node = CheckProgram()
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
