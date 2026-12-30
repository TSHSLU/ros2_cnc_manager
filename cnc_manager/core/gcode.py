"""
G-code lines for GRBL 1.1 and the MDI/program filter, without rclpy.

ROS works in SI (m, m/s), GRBL in mm and mm/min; this module is the one place that converts.
All lines use 3 decimals (GRBL resolution is 0.001 mm).
"""

import math
import re

AXES = 'XYZ'
COMMENT = re.compile(r'\([^)]*\)')
# A short dwell: GRBL answers 'ok' only when all planned moves are done (GRBL wiki, Interface,
# 'Synchronization'). It changes no modal state.
WAIT_LINE = 'G4 P0.01'


def m_to_mm(value: float):
    """Convert metres to millimetres."""
    return value * 1000.0


def point_mm(point):
    """Return the x, y, z of a ROS Point or Vector3 (m) as a tuple in mm."""
    return m_to_mm(point.x), m_to_mm(point.y), m_to_mm(point.z)


def mm_to_m(value: float):
    """Convert millimetres to metres."""
    return value / 1000.0


def mps_to_mm_min(value: float):
    """Convert m/s to mm/min."""
    return value * 60000.0


def num(value: float):
    """Format a length in mm for GRBL; +0.0 avoids '-0.000'. NaN and infinity are refused."""
    if not math.isfinite(value):
        raise ValueError(f'ungültige Länge: {value}')
    return f'{round(value, 3) + 0.0:.3f}'


def jog_line(step_mm, feed_mm_min):
    """Return the relative jog line for one step; a step that rounds to 0 is refused."""
    words = [f'{axis}{num(v)}' for axis, v in zip(AXES, step_mm) if round(v, 3) != 0.0]
    if not words:
        raise ValueError('Jog-Schritt ist 0')
    return f'$J=G91 G21 {" ".join(words)} F{feed_mm_min:.1f}'


def track_line(point_mm, feed_mm_min):
    """
    Return the jog to a point in machine coordinates (G53), one piece of the way to a target.

    A jog, because it can be cancelled (0x85) without the reset that a G1 move would need.
    Absolute, because then a lost or repeated piece shifts nothing: the next one still ends where
    it should.
    """
    xyz = ' '.join(f'{axis}{num(v)}' for axis, v in zip(AXES, point_mm))
    return f'$J=G53 G90 G21 {xyz} F{feed_mm_min:.1f}'


def move_line(target_mm, feed_mm_min, rapid):
    """
    Return the absolute move in machine coordinates (G53) for move_to.

    G21 (mm) is always sent: after a G20 in a program or MDI, GRBL would read inches.
    """
    xyz = ' '.join(f'{axis}{num(v)}' for axis, v in zip(AXES, target_mm))
    if rapid:
        return f'G21 G90 G53 G00 {xyz}'
    return f'G21 G90 G53 G01 {xyz} F{feed_mm_min:.1f}'


def probe_lines(max_mm, feed_mm_min, plate_mm):
    """
    Return (probe, restore, set_zero) for the Z probe sequence.

    G38.2 does not accept G53, and the work offset is unknown here, so the probe move is relative
    (G91); 'G90' must follow right away because G91 is modal. set_zero is sent only after contact;
    P0 = the active coordinate system (G54-G59). G21: see move_line().
    """
    return (f'G21 G91 G38.2 Z-{num(max_mm)} F{feed_mm_min:.1f}',
            'G90',
            f'G21 G10 L20 P0 Z{num(plate_mm)}')


def clean_line(text):
    """Remove comments ('; ...' and '( ... )') and surrounding blanks."""
    # strip(' ') on purpose: str.strip() would also drop '\x85' (GRBL jog cancel) unseen.
    return COMMENT.sub('', text.split(';')[0]).replace('\t', ' ').strip(' ')


def line_reason(line):
    """Return why a cleaned line must not go to GRBL, or '' if it may."""
    if not line:
        return 'leere Zeile'
    if '$' in line:
        return '$-Befehle sind gesperrt'
    # Realtime characters act immediately in GRBL, even inside a line, and bypass the manager.
    if any(c in '?!~' or not ' ' <= c <= '~' for c in line):
        return 'Echtzeitzeichen sind gesperrt'
    return ''


def filter_mdi(text):
    """Return (line, reason) for one MDI line; reason is '' when the line may be sent."""
    body = text.rstrip('\r\n')
    if '\n' in body or '\r' in body:
        return '', 'nur eine Zeile erlaubt'
    line = clean_line(body)
    return line, line_reason(line)


def program_lines(text):
    """Return the lines of a G-code file to send; raise ValueError naming the first bad line."""
    lines = []
    # split('\n') on purpose: splitlines() would also split at '\x85' and hide it.
    for number, raw in enumerate(text.split('\n'), 1):
        line = clean_line(raw.rstrip('\r'))
        if not line or line == '%':  # '%' only marks the start/end of a file
            continue
        reason = line_reason(line)
        if reason:
            raise ValueError(f'Zeile {number}: {reason}')
        lines.append(line)
    if not lines:
        raise ValueError('Datei enthält keine G-Code-Zeilen')
    return lines
