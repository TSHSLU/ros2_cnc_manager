"""
Soft limits in machine coordinates (mm), without rclpy.

The manager checks every move_to target, every jog step (when homed) and the probe move before
sending them. Positions are only meaningful after homing, so callers check `homed` first.
"""

EPS_MM = 1e-6  # absorbs float rounding, so a target exactly on the limit is allowed


def outside(point_mm: tuple, limits_mm: tuple) -> str:
    """
    Return why a point lies outside the limits, or '' if it is inside.

    point_mm is (x, y, z), limits_mm is ((xmin, xmax), (ymin, ymax), (zmin, zmax)).
    """
    for axis, value, (low, high) in zip('XYZ', point_mm, limits_mm):
        # 'not inside' instead of 'below or above', so that NaN is refused too.
        if not low - EPS_MM <= value <= high + EPS_MM:
            return f'{axis}={value:.3f} mm ausserhalb Soft-Limit [{low:.3f}, {high:.3f}]'
    return ''


def step_target(base_mm: tuple, step_mm: tuple) -> tuple:
    """Return the end point of a relative step."""
    return tuple(b + s for b, s in zip(base_mm, step_mm))
