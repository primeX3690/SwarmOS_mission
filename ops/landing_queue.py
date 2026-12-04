"""Deterministic FIFO scheduling for staggered takeoff and return/landing requests."""

from collections import deque


class LandingQueue:
    def __init__(self, spacing_s=0.75):
        if spacing_s < 0:
            raise ValueError('spacing_s must not be negative')
        self.spacing_s = float(spacing_s)
        self._queues = {'landing': deque(), 'takeoff': deque()}
        self._queued = {'landing': set(), 'takeoff': set()}
        self._next_time = {'landing': 0.0, 'takeoff': 0.0}

    def enqueue(self, node_id, operation='landing'):
        if operation not in self._queues:
            raise ValueError("operation must be 'landing' or 'takeoff'")
        node_id = str(node_id)
        if node_id not in self._queued[operation]:
            self._queues[operation].append(node_id)
            self._queued[operation].add(node_id)
        return len(self._queues[operation])

    def cancel(self, node_id, operation='landing'):
        if operation not in self._queues:
            raise ValueError("operation must be 'landing' or 'takeoff'")
        node_id = str(node_id)
        if node_id not in self._queued[operation]:
            return False
        self._queued[operation].remove(node_id)
        self._queues[operation] = deque(n for n in self._queues[operation] if n != node_id)
        return True

    def next_due(self, now_s, operation='landing'):
        if operation not in self._queues:
            raise ValueError("operation must be 'landing' or 'takeoff'")
        if not self._queues[operation] or now_s < self._next_time[operation]:
            return None
        node_id = self._queues[operation].popleft()
        self._queued[operation].remove(node_id)
        self._next_time[operation] = float(now_s) + self.spacing_s
        return node_id

    def __len__(self):
        return len(self._queues['landing'])
