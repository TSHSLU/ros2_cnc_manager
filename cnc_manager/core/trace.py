"""
Trace points for the performance measurement (branch benchmark), without rclpy.

The rows stay in memory and are written once at shutdown, so the measurement causes no disk
access while it runs. time.monotonic_ns() is the same clock in every process on the Jetson.
"""

import csv
import os
from pathlib import Path
import time

COLUMNS = ('t_ns', 'point', 'goal', 'text', 'note')


class Trace:
    """Collects the rows of one process; list.append() is safe from several threads."""

    def __init__(self, directory, process):
        folder = Path(directory).expanduser()
        folder.mkdir(parents=True, exist_ok=True)   # fail at the start, not after the run
        self.path = folder / f'{process}_{os.getpid()}.csv'
        self.rows = []

    def add(self, point, goal='', text='', note=''):
        """Record one point now."""
        self.rows.append((time.monotonic_ns(), point, goal, text, note))

    def write(self):
        """Write all rows to the CSV file."""
        with open(self.path, 'w', newline='', encoding='utf-8') as file:
            writer = csv.writer(file)
            writer.writerow(COLUMNS)
            writer.writerows(list(self.rows))
