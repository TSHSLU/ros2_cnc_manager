"""Tests for core/gcode.py and core/limits.py: rounding, units, filters and soft limits."""

from cnc_manager.core import gcode, limits
import pytest

LIMITS = ((-100.0, 0.0), (-100.0, 0.0), (-40.0, 0.0))


# ---------------------------------------------------------------- units


def test_units():
    assert gcode.m_to_mm(0.0123) == pytest.approx(12.3)
    assert gcode.mm_to_m(12.3) == pytest.approx(0.0123)
    assert gcode.mps_to_mm_min(0.01) == pytest.approx(600.0)


@pytest.mark.parametrize('value,text', [
    (1.0, '1.000'), (-0.0004, '0.000'), (-0.0005, '-0.001'), (0.0005, '0.001'),
    (12.34567, '12.346'), (-0.0, '0.000')])
def test_number_format(value, text):
    assert gcode.num(value) == text


# ---------------------------------------------------------------- jog


def test_jog_one_axis():
    assert gcode.jog_line((1.0, 0.0, 0.0), 600.0) == '$J=G91 G21 X1.000 F600.0'


def test_jog_from_metres_rounds_to_grbl_resolution():
    step_mm = [gcode.m_to_mm(v) for v in (0.0001234, -0.00001, 0.0)]
    assert gcode.jog_line(step_mm, 600.0) == '$J=G91 G21 X0.123 Y-0.010 F600.0'


@pytest.mark.parametrize('step', [(0.0, 0.0, 0.0), (0.0004, -0.0004, 0.0)])
def test_jog_zero_step_refused(step):
    with pytest.raises(ValueError):
        gcode.jog_line(step, 600.0)


def test_jog_all_axes():
    line = gcode.jog_line((0.01, -0.1, 1.0), 300.0)
    assert line == '$J=G91 G21 X0.010 Y-0.100 Z1.000 F300.0'


# ---------------------------------------------------------------- tracking, move_to and probe


def test_track_line_is_an_absolute_jog_in_machine_coordinates():
    assert gcode.track_line((10.0, 20.5, -0.0001), 600.0) == \
        '$J=G53 G90 G21 X10.000 Y20.500 Z0.000 F600.0'


def test_move_feed():
    assert gcode.move_line((-10.0, -20.5, -0.0001), 500.0, rapid=False) == \
        'G21 G90 G53 G01 X-10.000 Y-20.500 Z0.000 F500.0'


def test_move_rapid_has_no_feed():
    assert gcode.move_line((-10.0, 0.0, -5.0), 500.0, rapid=True) == \
        'G21 G90 G53 G00 X-10.000 Y0.000 Z-5.000'


def test_probe_sequence():
    probe, restore, zero = gcode.probe_lines(30.0, 50.0, 20.0)
    assert probe == 'G21 G91 G38.2 Z-30.000 F50.0'
    assert restore == 'G90'
    assert zero == 'G21 G10 L20 P0 Z20.000'


# ---------------------------------------------------------------- MDI filter


@pytest.mark.parametrize('text,line', [
    ('G0 X-10', 'G0 X-10'),
    ('  g1 x1 f100  ', 'g1 x1 f100'),
    ('G0 X1 ; comment', 'G0 X1'),
    ('G0 (move) X1', 'G0  X1'),
    ('G10 L20 P1 X0 Y0', 'G10 L20 P1 X0 Y0'),
    ('G0\tX1', 'G0 X1'),
])
def test_mdi_allowed(text, line):
    assert gcode.filter_mdi(text) == (line, '')


@pytest.mark.parametrize('text,reason', [
    ('', 'leere Zeile'),
    ('   ', 'leere Zeile'),
    ('; only comment', 'leere Zeile'),
    ('(only comment)', 'leere Zeile'),
    ('$H', '$-Befehle sind gesperrt'),
    ('$X', '$-Befehle sind gesperrt'),
    ('$J=G91 X1 F100', '$-Befehle sind gesperrt'),
    ('$$', '$-Befehle sind gesperrt'),
    ('G0 X1 $H', '$-Befehle sind gesperrt'),
    ('?', 'Echtzeitzeichen sind gesperrt'),
    ('!', 'Echtzeitzeichen sind gesperrt'),
    ('~', 'Echtzeitzeichen sind gesperrt'),
    ('G0 X1!', 'Echtzeitzeichen sind gesperrt'),
    ('G0 X1\x18', 'Echtzeitzeichen sind gesperrt'),
    ('G0 X1\x85', 'Echtzeitzeichen sind gesperrt'),
    ('G0 X1\nG0 X2', 'nur eine Zeile erlaubt'),
    ('G0 X1\rG0 X2', 'nur eine Zeile erlaubt'),
])
def test_mdi_blocked(text, reason):
    assert gcode.filter_mdi(text)[1] == reason


def test_mdi_trailing_newline_is_one_line():
    assert gcode.filter_mdi('G0 X1\n') == ('G0 X1', '')


# ---------------------------------------------------------------- program files


def test_program_lines_cleaned():
    text = '%\n(header)\nG21 G90\n\n  G0 X-1 ; go\nM30\n%\n'
    assert gcode.program_lines(text) == ['G21 G90', 'G0 X-1', 'M30']


@pytest.mark.parametrize('text,message', [
    ('G0 X1\n$H\n', 'Zeile 2: $-Befehle sind gesperrt'),
    ('G0 X1\n\nG1 X2 F100 !\n', 'Zeile 3: Echtzeitzeichen sind gesperrt'),
    ('; nothing\n\n%\n', 'Datei enthält keine G-Code-Zeilen'),
])
def test_program_bad_file(text, message):
    with pytest.raises(ValueError, match=message.replace('$', r'\$')):
        gcode.program_lines(text)


# ---------------------------------------------------------------- soft limits


@pytest.mark.parametrize('point', [
    (0.0, 0.0, 0.0), (-100.0, -100.0, -40.0), (-50.0, -0.0000001, -20.0),
    (-100.0000005, 0.0, 0.0)])
def test_inside(point):
    assert limits.outside(point, LIMITS) == ''


@pytest.mark.parametrize('point,reason', [
    ((0.001, 0.0, 0.0), 'X=0.001 mm ausserhalb Soft-Limit [-100.000, 0.000]'),
    ((-100.001, 0.0, 0.0), 'X=-100.001 mm ausserhalb Soft-Limit [-100.000, 0.000]'),
    ((0.0, -100.5, 0.0), 'Y=-100.500 mm ausserhalb Soft-Limit [-100.000, 0.000]'),
    ((0.0, 0.0, -40.01), 'Z=-40.010 mm ausserhalb Soft-Limit [-40.000, 0.000]'),
])
def test_outside(point, reason):
    assert limits.outside(point, LIMITS) == reason


def test_step_target():
    assert limits.step_target((-1.0, -2.0, -3.0), (0.5, 0.0, -1.0)) == (-0.5, -2.0, -4.0)


def test_jog_step_over_limit():
    target = limits.step_target((-0.5, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert limits.outside(target, LIMITS).startswith('X=0.500')


def test_program_hidden_jog_cancel_byte():
    # '\x85' is a line break for str.splitlines(); it must still be found and refused.
    with pytest.raises(ValueError, match='Zeile 1: Echtzeitzeichen'):
        gcode.program_lines('G0 X1\x85G0 X2\n')


def test_program_crlf():
    assert gcode.program_lines('G0 X1\r\nG0 X2\r\n') == ['G0 X1', 'G0 X2']
