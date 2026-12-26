"""
Follow a moving target with short jogs, without rclpy so it can be tested with pytest.

GRBL cannot change a move once it has it: a new target only takes effect after everything that is
already queued. So the way to the target is cut into short pieces, and only so many are sent that
GRBL has work for the next moment (queue_s). The queue is a compromise: a longer one moves
smoothly even when messages are late, a shorter one reacts faster to a new target.

All positions are (x, y, z) in mm in machine coordinates.
"""

import math

ON_PATH_MM = 0.05       # a position this close to the planned path counts as being on it
MIN_PIECE_S = 0.02      # no shorter pieces, except the last one to the target


class Tracker:
    """Decides which piece to send next, and notices when no targets arrive any more."""

    def __init__(self, position, now, feed_mm_min, queue_s, timeout_s):
        speed = feed_mm_min / 60.0      # mm/s
        self.queue_mm = speed * queue_s
        self.min_piece_mm = speed * MIN_PIECE_S
        self.timeout_s = timeout_s
        self.last_target = now      # time of the last target message (s)
        self.target = None          # None until the first valid target
        self.planned = rounded(position)    # end of the last piece sent
        self.queue = []             # pieces GRBL has not finished yet: (start, end)

    def new_target(self, target, now):
        """
        Take a new target; it replaces the old one, whether that was reached or not.

        target is None when the message had no usable target (outside the limits, no tf). The
        sender is alive then, which is all the watchdog asks for, and the old target stays valid.
        """
        self.last_target = now
        if target is not None:
            self.target = target

    def timed_out(self, now):
        """Watchdog: tell whether the sender has been silent for too long."""
        return now - self.last_target > self.timeout_s

    def measured(self, position, stopped):
        """
        Update what is left in GRBL's queue from the measured position.

        stopped means that GRBL has nothing left to do (Idle, or a cancelled jog): the next piece
        then starts where the machine really is, not where it was planned to be.
        """
        if stopped:
            self.queue = []
            # Not for less: a target between two motor steps would be sent again and again.
            if math.dist(position, self.planned) > ON_PATH_MM:
                self.planned = rounded(position)
            return
        # The first match counts: when the path turns back on itself, the position lies on two
        # pieces, and the earlier one gives the longer queue, so never too much is sent.
        for i, (start, end) in enumerate(self.queue):
            if distance_to_piece(position, start, end) <= ON_PATH_MM:
                self.queue[:i + 1] = [(position, end)]
                return

    def next_piece(self):
        """Return the end point of the next piece to send, or None if nothing has to be sent."""
        if self.target is None:
            return None
        missing = math.dist(self.planned, self.target)
        room = self.queue_mm - sum(math.dist(start, end) for start, end in self.queue)
        length = min(missing, room)
        if length < min(missing, self.min_piece_mm):
            return None     # the queue is full
        if length == missing:
            end = self.target
        else:
            end = tuple(p + (t - p) * length / missing for p, t in zip(self.planned, self.target))
        end = rounded(end)
        if end == self.planned:
            return None     # target reached
        self.queue.append((self.planned, end))
        self.planned = end
        return end


def rounded(point):
    """Return the point as GRBL gets it (0.001 mm, see gcode.num()), so that both agree on it."""
    return tuple(round(v, 3) for v in point)


def distance_to_piece(point, start, end):
    """Return the distance of a point from the straight piece start-end."""
    piece = [e - s for s, e in zip(start, end)]
    length_2 = sum(d * d for d in piece)
    if length_2 == 0.0:
        return math.dist(point, start)
    # Share of the piece (0..1) at which it comes closest to the point.
    share = sum((p - s) * d for p, s, d in zip(point, start, piece)) / length_2
    share = min(max(share, 0.0), 1.0)
    return math.dist(point, [s + share * d for s, d in zip(start, piece)])
