"""
GRBL emulator on a pseudo terminal, for testing grbl_ros + cnc_manager without the machine.

    python3 test/grbl_emulator.py /tmp/ttyGRBL    # then grbl_node with port:=/tmp/ttyGRBL

Unlike fake_grbl_node (which replaces grbl_ros), this replaces only the controller, so the real
serial protocol of grbl_ros is tested. It copies the GRBL behaviours that broke grbl_ros before:
- '?', '!', '~', 0x18 and 0x85 are realtime bytes, taken out of the stream at once.
- In a feed hold no line is parsed until resume, not even an empty one ('ok' is held back).
- 'ok' for a move comes when it enters the planner (15 blocks), not when it is done; G38.2 and
  $H answer only when finished, G4 and M lines only when all moves before them are done.
- A reset prints the banner; a reset while moving ends in ALARM.
No acceleration, no arcs; positions are machine coordinates in mm.
"""

import os
import re
import select
import sys
import time
import tty

BANNER = "Grbl 1.1h ['$' for help]"
PLANNER_BLOCKS = 15
HOLD_DECEL_S = 0.15     # Hold:1 (decelerating) before Hold:0
HOME_S = 1.0
PROBE_CONTACT_Z = -20.0  # machine Z where the probe plate is touched
TICK_S = 0.01


class Emulator:
    """One GRBL controller: realtime bytes, line parser, planner queue and motion."""

    def __init__(self, fd):
        self.fd = fd
        self.pos = [0.0, 0.0, 0.0]
        self.wco = [0.0, 0.0, 0.0]
        self.state = 'Alarm'      # $22=1: homing required after power on
        self.moves = []           # [target, feed_mm_min, kind] with kind 'run', 'jog', 'probe'
        self.rx = b''             # serial input not parsed yet
        self.absolute = True
        self.feed = 500.0
        self.hold_at = 0.0
        self.busy_until = 0.0     # $H blocks the parser until then
        self.waiting_ok = None    # 'home', 'probe', 'm0': answer when that is finished
        self.write('')
        self.write(BANNER)
        self.write("[MSG:'$H'|'$X' to unlock]")

    def write(self, line):
        os.write(self.fd, (line + '\r\n').encode())

    def status(self):
        pos = ','.join(f'{v:.3f}' for v in self.pos)
        self.write(f'<{self.state}|MPos:{pos}|FS:{self.feed:.0f},0>')

    # ------------------------------------------------------------- input

    def receive(self, data):
        for byte in data:
            if byte == ord('?'):
                self.status()
            elif byte == ord('!'):
                if self.state in ('Run', 'Jog'):
                    self.state, self.hold_at = 'Hold:1', time.monotonic()
            elif byte == ord('~'):
                if self.state == 'Hold:0':
                    self.state = 'Run' if self.moves else 'Idle'
                    if self.waiting_ok == 'm0':
                        self.waiting_ok = None
                        self.write('ok')
            elif byte == 0x18:
                self.reset()
            elif byte == 0x85:
                if self.state == 'Jog':
                    self.moves, self.state = [], 'Idle'
            else:
                self.rx += bytes([byte])

    def reset(self):
        moving = self.state in ('Run', 'Jog', 'Hold:1', 'Home')
        self.moves, self.rx, self.waiting_ok, self.busy_until = [], b'', None, 0.0
        self.absolute = True
        self.state = 'Alarm' if moving or self.state == 'Alarm' else 'Idle'
        self.write('')
        self.write(BANNER)
        if moving:
            self.write('ALARM:3')

    def parse_lines(self):
        """Parse complete lines unless GRBL would not: hold, homing, probing, planner full."""
        while b'\n' in self.rx:
            if self.state.startswith('Hold') or self.waiting_ok or \
                    time.monotonic() < self.busy_until or len(self.moves) >= PLANNER_BLOCKS:
                return
            line, rest = self.rx.split(b'\n', 1)
            line = line.decode().strip().upper().replace(' ', '')
            if self.moves and re.search(r'M|G4(?!\d)', line):
                return      # GRBL finishes all moves first
            self.rx = rest
            answer = self.execute(line)
            if answer:
                self.write(answer)

    # ------------------------------------------------------------- lines

    def execute(self, line):
        """Run one line; return its answer, or None when it comes later."""
        if not line:
            return 'ok'
        if line.startswith('$'):
            return self.dollar(line)
        if self.state == 'Alarm':
            return 'error:9'
        words = re.findall(r'([A-Z])(-?[\d.]+)', line)
        if not words or ''.join(c + v for c, v in words) != line:
            return 'error:20'
        g = [float(v) for c, v in words if c == 'G']
        axes = {c: float(v) for c, v in words if c in 'XYZ'}
        if 'F' in dict(words):
            self.feed = float(dict(words)['F'])
        if 90 in g:
            self.absolute = True
        if 91 in g:
            self.absolute = False
        if 10 in g:     # G10 L20 P1: set work zero so the current position reads as given
            for c, v in axes.items():
                i = 'XYZ'.index(c)
                self.wco[i] = self.pos[i] - v
            return 'ok'
        if 38.2 in g:
            self.add_move(self.target(axes, False), 'probe')
            self.waiting_ok = 'probe'
            return None
        if ('M', '0') in words:     # program pause: the 'ok' comes after the resume
            self.state, self.waiting_ok = 'Hold:0', 'm0'
            return None
        if axes:
            self.add_move(self.target(axes, 53 in g), 'run')
        return 'ok'

    def dollar(self, line):
        if line == '$H':
            self.state, self.waiting_ok = 'Home', 'home'
            self.busy_until = time.monotonic() + HOME_S
            return None
        if line == '$X':
            if self.state == 'Alarm':
                self.state = 'Idle'
                self.write('[MSG:Caution: Unlocked]')
            return 'ok'
        if line.startswith('$J='):
            if self.state not in ('Idle', 'Jog'):
                return 'error:8'
            words = dict(re.findall(r'([A-Z])(-?[\d.]+)', line[3:]))
            absolute = 'G91' not in line[3:] and (self.absolute or 'G90' in line[3:])
            axes = {c: float(v) for c, v in words.items() if c in 'XYZ'}
            target = list(self.moves[-1][0] if self.moves else self.pos)
            for c, v in axes.items():
                i = 'XYZ'.index(c)
                target[i] = v if absolute and 'G53' in line else (
                    v + self.wco[i] if absolute else target[i] + v)
            self.moves.append([target, float(words.get('F', 500)), 'jog'])
            self.state = 'Jog'
            return 'ok'
        if line == '$$':
            for setting in ('$20=0', '$21=1', '$22=1', '$130=450.000', '$131=450.000'):
                self.write(setting)
        elif line == '$#':
            self.write('[G54:{:.3f},{:.3f},{:.3f}]'.format(*self.wco))
        elif line == '$G':
            self.write('[GC:G0 G54 G17 G21 {} G94 M5 M9 T0 F0 S0]'.format(
                'G90' if self.absolute else 'G91'))
        return 'ok'

    def target(self, axes, machine):
        """Target in machine coordinates from G90/G91/G53 words."""
        start = list(self.moves[-1][0] if self.moves else self.pos)
        for c, v in axes.items():
            i = 'XYZ'.index(c)
            if machine:
                start[i] = v
            else:
                start[i] = v + self.wco[i] if self.absolute else start[i] + v
        return start

    def add_move(self, target, kind):
        self.moves.append([target, self.feed, kind])
        if self.state == 'Idle':
            self.state = 'Run'

    # ------------------------------------------------------------- time

    def tick(self, dt):
        now = time.monotonic()
        if self.state == 'Home' and now >= self.busy_until:
            self.pos, self.state, self.waiting_ok = [0.0, 0.0, 0.0], 'Idle', None
            self.write('ok')
        if self.state == 'Hold:1' and now - self.hold_at >= HOLD_DECEL_S:
            self.state = 'Hold:0'
        if self.state in ('Run', 'Jog', 'Hold:1') and self.moves:
            self.step(dt)
        if self.state in ('Run', 'Jog') and not self.moves:
            self.state = 'Idle'
        self.parse_lines()

    def step(self, dt):
        target, feed, kind = self.moves[0]
        if self.state == 'Hold:1':
            feed /= 2  # crude deceleration
        delta = [t - p for t, p in zip(target, self.pos)]
        dist = sum(d * d for d in delta) ** 0.5
        travel = feed / 60.0 * dt
        if dist <= travel:
            self.pos = list(target)
            self.moves.pop(0)
        else:
            self.pos = [p + d * travel / dist for p, d in zip(self.pos, delta)]
        if kind != 'probe':
            return
        if self.pos[2] <= PROBE_CONTACT_Z:
            self.pos[2] = PROBE_CONTACT_Z
            self.moves, self.waiting_ok = [], None
            self.write('[PRB:{:.3f},{:.3f},{:.3f}:1]'.format(*self.pos))
            self.write('ok')
        elif dist <= travel:
            self.moves, self.state, self.waiting_ok = [], 'Alarm', None
            self.write('ALARM:5')


def main():
    link = sys.argv[1] if len(sys.argv) > 1 else '/tmp/ttyGRBL'
    master, slave = os.openpty()
    tty.setraw(slave)
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(os.ttyname(slave), link)
    print(f'GRBL emulator on {link} -> {os.ttyname(slave)}', flush=True)
    emu = Emulator(master)
    last = time.monotonic()
    try:
        while True:
            ready, _, _ = select.select([master], [], [], TICK_S)
            if ready:
                emu.receive(os.read(master, 1024))
            now = time.monotonic()
            emu.tick(now - last)
            last = now
    except KeyboardInterrupt:
        pass
    finally:
        os.remove(link)


if __name__ == '__main__':
    main()
