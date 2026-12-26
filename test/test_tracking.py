"""Tests for core/tracking.py: pieces, queue length, target changes and the watchdog."""

import math

from cnc_manager.core.tracking import distance_to_piece, Tracker
import pytest

FEED = 600.0        # mm/min = 10 mm/s
QUEUE_S = 0.2       # = 2 mm of motion
TIMEOUT_S = 0.5
START = (100.0, 100.0, -10.0)


@pytest.fixture
def tracker():
    return Tracker(START, 0.0, FEED, QUEUE_S, TIMEOUT_S)


class Machine:
    """Runs the pieces of a tracker at constant speed, 50 ms at a time, like GRBL's planner."""

    def __init__(self, tracker):
        self.tracker = tracker
        self.position = START
        self.pieces = []

    def step(self):
        """Do what the manager does in one period, then move on for 50 ms; return the piece."""
        self.tracker.measured(self.position, stopped=not self.pieces)
        piece = self.tracker.next_piece()
        if piece:
            self.pieces.append(piece)
        travel = FEED / 60.0 * 0.05
        while travel > 1e-9 and self.pieces:
            missing = math.dist(self.position, self.pieces[0])
            if missing <= travel:
                self.position = self.pieces.pop(0)
            else:
                self.position = tuple(p + (e - p) * travel / missing
                                      for p, e in zip(self.position, self.pieces[0]))
            travel -= missing
        return piece

    def queued(self):
        """Return the length of the way GRBL still has to go (mm)."""
        path = [self.position, *self.pieces]
        return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def test_nothing_to_send_without_target(tracker):
    assert tracker.next_piece() is None


def test_first_piece_fills_the_queue_then_waits(tracker):
    tracker.new_target((200.0, 100.0, -10.0), 0.0)
    assert tracker.next_piece() == (102.0, 100.0, -10.0)
    assert tracker.next_piece() is None


def test_steady_motion_sends_what_was_travelled(tracker):
    tracker.new_target((200.0, 100.0, -10.0), 0.0)
    machine = Machine(tracker)
    machine.step()
    pieces = [machine.step() for _ in range(5)]
    assert pieces == [(102.5 + 0.5 * i, 100.0, -10.0) for i in range(5)]


def test_target_is_reached_exactly_and_then_nothing_is_sent(tracker):
    target = (103.21, 98.765, -11.0)
    tracker.new_target(target, 0.0)
    machine = Machine(tracker)
    for _ in range(30):
        machine.step()
    assert machine.position == target
    assert machine.step() is None


def test_target_between_two_motor_steps_is_not_sent_again(tracker):
    tracker.new_target((101.005, 100.0, -10.0), 0.0)
    assert tracker.next_piece() is not None
    tracker.measured((101.0, 100.0, -10.0), stopped=True)     # GRBL reports whole motor steps
    assert tracker.next_piece() is None


def test_newest_target_wins(tracker):
    tracker.new_target((200.0, 100.0, -10.0), 0.0)
    tracker.new_target((100.0, 200.0, -10.0), 0.0)
    assert tracker.next_piece() == (100.0, 102.0, -10.0)


@pytest.mark.parametrize('target', [(0.0, 100.0, -10.0), (110.0, 0.0, -10.0)])
def test_changed_target_never_makes_the_queue_longer(tracker, target):
    # Turning back is the hard case: the way there and the way back lie on each other.
    machine = Machine(tracker)
    targets = [(200.0, 100.0, -10.0), target]
    for period in range(400):
        tracker.new_target(targets[period // 7 % 2], 0.0)
        machine.step()
        assert machine.queued() <= FEED / 60.0 * QUEUE_S + 0.1


def test_reaction_to_a_changed_target(tracker):
    machine = Machine(tracker)
    tracker.new_target((200.0, 100.0, -10.0), 0.0)
    for _ in range(20):
        machine.step()
    tracker.new_target((0.0, 100.0, -10.0), 0.0)
    turned_at = machine.position[0]
    for _ in range(4):      # 0.2 s
        machine.step()
    assert machine.position[0] <= turned_at + FEED / 60.0 * QUEUE_S
    before = machine.position[0]
    machine.step()
    assert machine.position[0] < before


def test_continues_from_the_real_position_after_a_stop(tracker):
    tracker.new_target((200.0, 100.0, -10.0), 0.0)
    tracker.next_piece()
    tracker.measured((101.2, 100.0, -10.0), stopped=True)
    assert tracker.next_piece() == (103.2, 100.0, -10.0)


def test_watchdog(tracker):
    assert not tracker.timed_out(0.5)
    assert tracker.timed_out(0.51)      # also when no target has ever come
    tracker.new_target((200.0, 100.0, -10.0), 1.0)
    assert not tracker.timed_out(1.5)
    assert tracker.timed_out(1.51)


def test_unusable_target_keeps_the_old_one_and_the_watchdog_quiet(tracker):
    tracker.new_target((101.0, 100.0, -10.0), 0.0)
    tracker.new_target(None, 1.0)
    assert not tracker.timed_out(1.5)
    assert tracker.next_piece() == (101.0, 100.0, -10.0)


@pytest.mark.parametrize('point,distance', [
    ((5.0, 0.0, 0.0), 0.0), ((5.0, 3.0, 0.0), 3.0), ((-4.0, 3.0, 0.0), 5.0),
    ((13.0, 0.0, 4.0), 5.0)])
def test_distance_to_piece(point, distance):
    assert distance_to_piece(point, (0.0, 0.0, 0.0), (10.0, 0.0, 0.0)) == pytest.approx(distance)


def test_distance_to_piece_without_length():
    assert distance_to_piece((3.0, 4.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)) == 5.0
