"""
Manager state machine (ARCHITECTURE.md §5), without rclpy so it can be tested with pytest.

The manager asks check() before it sends a command, calls apply() once the command is sent,
finished() when the activity is over, and feeds every GRBL status into grbl_state().
When an activity counts as finished is decided by the manager; this module only holds the rules.
"""

DISCONNECTED = 'DISCONNECTED'
ALARM = 'ALARM'
HOMING = 'HOMING'
IDLE = 'IDLE'
JOG = 'JOG'
MDI = 'MDI'
MOVING = 'MOVING'
RUNNING = 'RUNNING'
HOLD = 'HOLD'
PROBING = 'PROBING'
TRACKING = 'TRACKING'

STATES = (DISCONNECTED, ALARM, HOMING, IDLE, JOG, MDI, MOVING, RUNNING, HOLD, PROBING, TRACKING)

# Command matrix §5: states in which a command is accepted.
ALLOWED = {
    'home': {ALARM, IDLE},
    'unlock': {ALARM},
    'jog_step': {IDLE, JOG},
    'send_gcode': {IDLE},
    'move_to': {IDLE},
    'start_program': {IDLE},
    'probe': {IDLE},
    'tracking': {IDLE},
    'pause': {MOVING, RUNNING, TRACKING},
    'resume': {HOLD},
    'stop': set(STATES),    # also DISCONNECTED: a missing status must not block a stop
}
NEEDS_HOMED = {'move_to', 'start_program', 'probe', 'tracking'}
NEEDS_REALTIME = {'pause', 'resume', 'stop', 'tracking'}    # tracking ends with a jog cancel

# State entered when an accepted command is applied (pause, resume and stop are special).
TARGET = {
    'home': HOMING,
    'unlock': IDLE,
    'jog_step': JOG,
    'send_gcode': MDI,
    'move_to': MOVING,
    'start_program': RUNNING,
    'probe': PROBING,
    'tracking': TRACKING,
}

STATUS_TIMEOUT_S = 1.5
REALTIME_MISSING = 'nicht verfügbar, Not-Halt benutzen'


class StateMachine:
    """State, homed flag and the rules of §5 for one machine."""

    def __init__(self):
        self.state = DISCONNECTED
        self.homed = False
        self.before_hold = None  # state to return to on resume
        self.hold_seen = False   # GRBL has reported the current hold
        self.old_alarm = False   # home or unlock sent, GRBL may still report the alarm before it
        self.last_status = None  # time of the last GRBL status (s)

    def check(self, command, realtime_available) -> str:
        """Return '' if the command is allowed now, otherwise the reason for the caller."""
        if command in NEEDS_REALTIME and not realtime_available:
            return REALTIME_MISSING
        if self.state not in ALLOWED[command]:
            return f'{command} nicht erlaubt im Zustand {self.state}'
        if command in NEEDS_HOMED and not self.homed:
            return f'{command}: nicht referenziert, zuerst home'
        return ''

    def apply(self, command):
        """Enter the state of an accepted command."""
        reason = self.check(command, realtime_available=True)
        if reason:
            raise ValueError(reason)
        if command == 'pause':
            self.before_hold, self.state, self.hold_seen = self.state, HOLD, False
        elif command == 'resume':
            self.state, self.before_hold = self.before_hold, None
        elif command == 'stop':
            # A stop does not clear an alarm (that needs unlock), and stopping homing or probing
            # leaves the position unknown, so those end in ALARM.
            if self.state in (ALARM, HOMING, PROBING):
                self.to_alarm()
            elif self.state != DISCONNECTED:    # there the next status decides
                self.state, self.before_hold = IDLE, None
        else:
            self.state = TARGET[command]
            self.old_alarm = command in ('home', 'unlock')

    def finished(self, ok=True):
        """End the running activity; failed homing ends in ALARM."""
        if self.state == HOMING:
            if ok:
                self.state, self.homed = IDLE, True
            else:
                self.to_alarm()
        elif self.state in (JOG, MDI, MOVING, RUNNING, PROBING):
            self.state = IDLE

    def tracking(self):
        """Tell whether the tracking mode is on: following a target, or paused while doing so."""
        return TRACKING in (self.state, self.before_hold)

    def grbl_state(self, name, now):
        """Take a GRBL status (state_name of /<id>/state, e.g. 'IDLE' or 'HOLD:0')."""
        self.last_status = now
        grbl = name.split(':')[0].upper()
        if grbl != 'ALARM':
            self.old_alarm = False
        if grbl == 'ALARM':
            # A report sent before '$H' or '$X' reached GRBL is no failure. A real one fails the
            # '$H' too, and after '$X' the manager waits for a fresh report.
            if not (self.state in (HOMING, IDLE) and self.old_alarm):
                self.to_alarm()
        elif self.state == DISCONNECTED and grbl == 'IDLE':
            # Only Idle/Alarm leave DISCONNECTED; a machine found moving is not ours to take over.
            self.state = IDLE
        elif grbl == 'HOLD' and self.state in (MDI, MOVING, RUNNING, HOLD):
            # Also a hold nobody asked for here: M0 in a program, or a button on the machine.
            if self.state != HOLD:
                self.before_hold, self.state = self.state, HOLD
            self.hold_seen = True
        elif (self.state == HOLD and self.hold_seen and grbl in ('RUN', 'IDLE')
              and self.before_hold != TRACKING):
            # Over without our resume, or a late HOLD report had come after it. Only once the hold
            # was seen: right after a pause, reports from before it still arrive. Not for tracking:
            # its pause is a jog cancel, so GRBL is Idle during the whole pause.
            self.state, self.before_hold = self.before_hold, None

    def tick(self, now):
        """Go to DISCONNECTED when no status came for STATUS_TIMEOUT_S."""
        # During $H and G38.2 GRBL answers only when the cycle is finished, so a gap between two
        # status reports is normal there and must not count as a lost connection.
        if self.state in (DISCONNECTED, HOMING, PROBING) or self.last_status is None:
            return
        if now - self.last_status > STATUS_TIMEOUT_S:
            self.state, self.homed, self.before_hold = DISCONNECTED, False, None

    def to_alarm(self):
        """Enter ALARM; GRBL may have lost its position, so homing is required again."""
        self.state, self.homed, self.before_hold = ALARM, False, None
