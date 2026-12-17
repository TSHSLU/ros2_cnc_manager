"""Tests for core/state_machine.py: every cell of the §5 command matrix and every transition."""

from cnc_manager.core import state_machine as sm
from cnc_manager.core.state_machine import (
    ALARM, DISCONNECTED, HOLD, HOMING, IDLE, JOG, MDI, MOVING, PROBING, RUNNING, StateMachine)
import pytest

# §5 matrix typed in again (not imported), columns in the order of COLUMNS.
# x = allowed, h = allowed only when homed, . = rejected.
COLUMNS = (DISCONNECTED, ALARM, HOMING, IDLE, JOG, MDI, MOVING, RUNNING, HOLD, PROBING)
MATRIX = {
    'home':          '. x . x . . . . . .',
    'unlock':        '. x . . . . . . . .',
    'jog_step':      '. . . x x . . . . .',
    'send_gcode':    '. . . x . . . . . .',
    'move_to':       '. . . h . . . . . .',
    'start_program': '. . . h . . . . . .',
    'probe':         '. . . h . . . . . .',
    'pause':         '. . . . . . x x . .',
    'resume':        '. . . . . . . . x .',
    'stop':          '. x x x x x x x x x',
}
CELLS = [(cmd, state, mark)
         for cmd, row in MATRIX.items()
         for state, mark in zip(COLUMNS, row.split())]


def machine(state, homed=False):
    m = StateMachine()
    m.state, m.homed = state, homed
    if state == HOLD:
        m.before_hold = RUNNING
    return m


def test_matrix_covers_all_commands_and_states():
    assert set(MATRIX) == set(sm.ALLOWED)
    assert set(COLUMNS) == set(sm.STATES)


@pytest.mark.parametrize('cmd,state,mark', CELLS)
@pytest.mark.parametrize('homed', [False, True])
def test_matrix_cell(cmd, state, mark, homed):
    m = machine(state, homed)
    allowed = mark == 'x' or (mark == 'h' and homed)
    reason = m.check(cmd, realtime_available=True)
    assert (reason == '') == allowed, reason
    if not allowed:
        assert cmd in reason or 'home' in reason
        with pytest.raises(ValueError):
            m.apply(cmd)
        assert m.state == state  # a rejected command changes nothing


@pytest.mark.parametrize('cmd', ['move_to', 'start_program', 'probe'])
def test_not_homed_reason(cmd):
    reason = machine(IDLE).check(cmd, realtime_available=True)
    assert reason == f'{cmd}: nicht referenziert, zuerst home'


def test_wrong_state_reason():
    reason = machine(RUNNING).check('home', realtime_available=True)
    assert reason == 'home nicht erlaubt im Zustand RUNNING'


@pytest.mark.parametrize('cmd', ['pause', 'resume', 'stop'])
@pytest.mark.parametrize('state', COLUMNS)
def test_realtime_commands_unavailable_without_p3(cmd, state):
    m = machine(state, homed=True)
    assert m.check(cmd, realtime_available=False) == 'nicht verfügbar, Not-Halt benutzen'


@pytest.mark.parametrize('cmd', ['home', 'unlock', 'jog_step', 'send_gcode'])
def test_other_commands_do_not_need_realtime(cmd):
    m = machine(ALARM if cmd == 'unlock' else IDLE)
    assert m.check(cmd, realtime_available=False) == ''


# ---------------------------------------------------------------- transitions


def test_start_disconnected():
    m = StateMachine()
    assert (m.state, m.homed) == (DISCONNECTED, False)


@pytest.mark.parametrize('grbl,expected', [('ALARM', ALARM), ('IDLE', IDLE)])
def test_disconnected_to_first_status(grbl, expected):
    m = StateMachine()
    m.grbl_state(grbl, now=0.0)
    assert m.state == expected


@pytest.mark.parametrize('grbl', ['RUN', 'JOG', 'HOLD:0', 'HOLD:1', 'HOME'])
def test_disconnected_waits_for_idle_or_alarm(grbl):
    m = StateMachine()
    m.grbl_state(grbl, now=0.0)
    assert m.state == DISCONNECTED


def test_home_then_finished_sets_homed():
    m = machine(ALARM)
    m.apply('home')
    assert m.state == HOMING
    m.finished()
    assert (m.state, m.homed) == (IDLE, True)


def test_home_from_idle():
    m = machine(IDLE)
    m.apply('home')
    assert m.state == HOMING


def test_failed_homing_ends_in_alarm():
    m = machine(HOMING)
    m.finished(ok=False)
    assert (m.state, m.homed) == (ALARM, False)


def test_unlock_does_not_set_homed():
    m = machine(ALARM)
    m.apply('unlock')
    assert (m.state, m.homed) == (IDLE, False)


@pytest.mark.parametrize('cmd,active', [
    ('jog_step', JOG), ('send_gcode', MDI), ('move_to', MOVING),
    ('start_program', RUNNING), ('probe', PROBING)])
@pytest.mark.parametrize('ok', [True, False])
def test_activity_from_idle_and_back(cmd, active, ok):
    m = machine(IDLE, homed=True)
    m.apply(cmd)
    assert m.state == active
    m.finished(ok=ok)
    assert (m.state, m.homed) == (IDLE, True)


def test_jog_step_while_jogging_stays_jog():
    m = machine(JOG)
    m.apply('jog_step')
    assert m.state == JOG


@pytest.mark.parametrize('active', [MOVING, RUNNING])
def test_pause_resume_returns_to_previous_state(active):
    m = machine(active, homed=True)
    m.apply('pause')
    assert m.state == HOLD
    m.apply('resume')
    assert m.state == active
    m.finished()
    assert m.state == IDLE


@pytest.mark.parametrize('state', [IDLE, JOG, MDI, MOVING, RUNNING, HOLD])
def test_stop_to_idle(state):
    m = machine(state, homed=True)
    m.apply('stop')
    assert (m.state, m.homed, m.before_hold) == (IDLE, True, None)


@pytest.mark.parametrize('state', [HOMING, PROBING, ALARM])
def test_stop_to_alarm(state):
    m = machine(state, homed=True)
    m.apply('stop')
    assert (m.state, m.homed) == (ALARM, False)


@pytest.mark.parametrize('state', COLUMNS)
@pytest.mark.parametrize('name', ['ALARM', 'Alarm'])
def test_grbl_alarm_from_every_state(state, name):
    m = machine(state, homed=True)
    m.grbl_state(name, now=0.0)
    assert (m.state, m.homed, m.before_hold) == (ALARM, False, None)


@pytest.mark.parametrize('state', [ALARM, IDLE, JOG, MDI, MOVING, RUNNING, HOLD])
def test_timeout_to_disconnected(state):
    m = machine(state, homed=True)
    m.grbl_state('IDLE' if state != ALARM else 'ALARM', now=10.0)
    m.state = state
    m.tick(now=11.5)  # exactly 1.5 s: still connected
    assert m.state == state
    m.tick(now=11.6)
    assert (m.state, m.homed) == (DISCONNECTED, False)


def test_no_timeout_while_homing():
    m = machine(ALARM)
    m.grbl_state('ALARM', now=0.0)
    m.apply('home')
    m.tick(now=60.0)
    assert m.state == HOMING


def test_no_timeout_while_probing():
    m = machine(IDLE, homed=True)
    m.grbl_state('IDLE', now=0.0)
    m.apply('probe')
    m.tick(now=60.0)
    assert (m.state, m.homed) == (PROBING, True)


def test_no_timeout_before_first_status():
    m = StateMachine()
    m.tick(now=100.0)
    assert m.state == DISCONNECTED


def test_reconnect_after_timeout_needs_homing_again():
    m = machine(IDLE, homed=True)
    m.grbl_state('IDLE', now=0.0)
    m.tick(now=2.0)
    m.grbl_state('IDLE', now=3.0)
    assert (m.state, m.homed) == (IDLE, False)


@pytest.mark.parametrize('state', [DISCONNECTED, ALARM, IDLE, HOLD])
def test_finished_without_activity_changes_nothing(state):
    m = machine(state, homed=True)
    m.finished()
    assert m.state == state


def test_status_keeps_state_while_active():
    # Ordinary GRBL states during an activity do not change the manager state;
    # the manager decides via finished() when the activity is over.
    m = machine(IDLE, homed=True)
    m.apply('move_to')
    for name in ['RUN', 'HOLD:1', 'IDLE']:
        m.grbl_state(name, now=1.0)
        assert m.state == MOVING
