"""Bounded failure memory for exploration goals.

A goal location that fails `max_attempts` times is blocked temporarily.  When
the block expires (or the final sweep clears it) the location gets one more
chance; failing again makes the block permanent for the mission - but only if the
failures span at least `min_permanent_span` seconds.  In a building with people a
blocked doorway is usually a person standing in it, so short-lived failures never
become permanent.
"""
from dataclasses import dataclass
import math


@dataclass
class Entry:
    x: float
    y: float
    attempts: int = 0
    until: float = 0.0
    retried: bool = False
    permanent: bool = False
    reason: str = ''
    first: float = 0.0
    deferred: bool = False            # blocked by people, not by failures: expiry changes nothing else


class Blacklist:
    def __init__(self, max_attempts=2, radius=0.6, ttl=120.0, max_entries=200, match_radius=0.35,
                 min_permanent_span=0.0):
        self.min_permanent_span = min_permanent_span
        self.max_attempts = max_attempts
        self.radius = radius
        self.ttl = ttl
        self.max_entries = max_entries
        self.match_radius = match_radius
        self.entries = []

    def _find(self, x, y, radius):
        best, best_d = None, radius
        for e in self.entries:
            d = math.hypot(e.x - x, e.y - y)
            if d <= best_d:
                best, best_d = e, d
        return best

    def _expire(self, now):
        for e in self.entries:
            if not e.permanent and e.until and now >= e.until:
                e.until = 0.0
                if e.deferred:
                    e.deferred = False
                    continue
                e.retried = True
                e.attempts = self.max_attempts - 1

    def add_failure(self, x, y, now, reason=''):
        """Record a failed attempt; returns 'counted', 'temporary' or 'permanent'."""
        self._expire(now)
        e = self._find(x, y, self.match_radius)
        if e is None:
            e = Entry(x, y, first=now)
            self.entries.append(e)
            if len(self.entries) > self.max_entries:
                temp = [t for t in self.entries if not t.permanent and t is not e]
                if temp:
                    self.entries.remove(min(temp, key=lambda t: t.until))
        if e.attempts == 0 and not e.retried:
            e.first = now                     # span of real failures (deferrals do not count)
        e.attempts += 1
        e.deferred = False
        e.reason = reason or e.reason
        if e.attempts < self.max_attempts:
            return 'counted'
        if e.retried and now - e.first >= self.min_permanent_span:
            e.permanent = True
            return 'permanent'
        e.until = now + self.ttl
        return 'temporary'

    def defer(self, x, y, now, ttl, reason='deferred'):
        """Block a location for `ttl` seconds without counting a failure (e.g. a person is in the way)."""
        self._expire(now)
        e = self._find(x, y, self.match_radius)
        if e is None:
            e = Entry(x, y, first=now)
            self.entries.append(e)
        if not e.permanent and not (e.until and now < e.until):
            e.until = now + ttl
            e.deferred = True
            e.reason = reason

    def state(self, x, y, now):
        """'' (free), 'temporary' or 'permanent' for a goal location."""
        self._expire(now)
        result = ''
        for e in self.entries:
            if math.hypot(e.x - x, e.y - y) > self.radius:
                continue
            if e.permanent:
                return 'permanent'
            if e.until and now < e.until:
                result = 'temporary'
        return result

    def attempts(self, x, y):
        e = self._find(x, y, self.match_radius)
        return e.attempts if e else 0

    def release_temporary(self, now):
        """Final sweep: give every temporarily blocked location its last chance now."""
        n = 0
        for e in self.entries:
            if not e.permanent and e.until and now < e.until:
                e.until = now
                n += 1
        self._expire(now)
        return n

    def clear_temporary(self):
        self.entries = [e for e in self.entries if e.permanent]

    def counts(self, now):
        self._expire(now)
        temp = sum(1 for e in self.entries if not e.permanent and e.until and now < e.until)
        perm = sum(1 for e in self.entries if e.permanent)
        return temp, perm
