"""
TiggyUGS trajectory planner for the "WiFi Packet" connection.

A controller with protocol 1.2 plays *timed* segments: so many steps of each
axis, spread evenly over so many microseconds.  It does not plan them: the
speed and the acceleration its motors are asked for are whatever the segments
describe.  The planning is done here.

The planner is given the straight moves of a program one after another and
gives back short slices of them (4 ms each, as a rule) in which the speed

  - is never above the feed rate asked for, nor above what any axis may do;
  - changes no faster than the axes' accelerations allow;
  - is carried from one move into the next where their directions allow it,
    and lowered for a corner only as far as that corner needs (the "junction
    deviation" rule Grbl uses) - instead of standing still at the end of
    every move;
  - is held, round a curve drawn as many short moves, to what the axes'
    accelerations allow for a curve of that radius;
  - always leaves room to come to rest inside what has been planned so far.

A move is not cut into slices before its speeds are final: the planner asks
for more of the program (next() returns None) until what it has been given
reaches far enough ahead, or ends in a stop.

Positions are whole numbers of 1/256 step (the controller keeps the fraction
of a step from one segment to the next), so however a path is cut up the
slices add up to exactly the positions the program names, and every axis
gets an evenly spaced train of pulses.

Nothing in this module talks to a controller or to Qt.
"""

import math
from collections import deque

SUBSTEP = 256                   # positions are in 1/256 step
SLICE_S = 0.004                 # length of a slice
JUNCTION_DEVIATION_MM = 0.01    # how closely a corner is taken at speed (Grbl's $11)
CHORD_TOLERANCE_MM = 0.002      # a slice may cut across the vertices inside it by no more than this
WINDOW_BLOCKS = 1000            # moves held for looking ahead, at most
DWELL_PIECE_S = 0.5             # a dwell is sent in pieces of this length
# Round a curve the axes speed the tool up along it and pull it round at once.  Of the
# acceleration they have, this share is used across the path and the other along it, so
# that the two together are never more than there is (0.866^2 + 0.5^2 = 1).
CURVE_ACROSS = 0.866
CURVE_ALONG = 0.5

FLAG_RAPID = 0x01
FLAG_LAST = 0x02                # the machine stands still at the end of this slice

_INF = float("inf")


class PlanError(ValueError):
    """A move that cannot be planned (an axis it needs has no speed or acceleration)."""


class _Block:
    __slots__ = ("seq", "start", "delta", "length", "unit", "feed", "rapid", "vmax", "vnom", "accel",
                 "junction_sq", "limit_sq", "s2", "line", "stop", "prev", "begun")


class Trajectory:
    """Look-ahead planner: straight moves in, timed slices out.

    steps_per_mm, max_rate (steps/s) and acceleration (steps/s^2) are the
    controller's settings for its six axes; start is where the machine stands,
    in 1/256 step.
    """

    def __init__(self, steps_per_mm, max_rate, acceleration, start,
                 junction_deviation=JUNCTION_DEVIATION_MM, slice_s=SLICE_S):
        self._spm = [float(v) for v in steps_per_mm]
        self._rate_mm = []
        self._acc_mm = []
        for i in range(6):
            spm = self._spm[i]
            ok = spm > 0 and max_rate[i] > 0 and acceleration[i] > 0
            self._rate_mm.append(max_rate[i] / spm if ok else 0.0)
            self._acc_mm.append(acceleration[i] / spm if ok else 0.0)
        # (no path can gain speed faster than this, whichever way it turns)
        self._acc_top = math.sqrt(sum(a * a for a in self._acc_mm))
        self._jd = float(junction_deviation)
        self._slice = float(slice_s)
        self._scale = 1.0

        self._q = deque()               # what has been given and not yet begun: blocks, dwells, marks
        self._blocks = 0                # blocks among them
        self._cons = deque()            # (speed limit^2 + s2, seq), rising: see _push_limit()
        self._tail = tuple(int(v) for v in start)   # where the last move given ends
        self._prev = None               # the last block given, if the next one carries on from it
        self._s2_end = 0.0              # sum of 2 * acceleration * length over every block given
        self._seq = 0

        self._cur = None                # the block being cut into slices
        self._phases = ()
        self._ph_i = 0
        self._ph_t = 0.0
        self._cur_s = 0.0
        self._exit_sq = 0.0
        self._speed_sq = 0.0            # speed^2 at the end of what has been cut so far
        self._done = None               # the block cut last, if the path carries on from it
        self._at = self._tail           # where the path has been cut up to (between blocks)

        self._sl_t = 0.0                # the slice being filled: time, path length, turning inside it
        self._sl_len = 0.0
        self._sl_turn = 0.0
        self._emitted = list(self._tail)    # position at the end of the last slice given out
        self._time = 0.0                # time planned, seconds
        self._us_out = 0                # ...and given out, microseconds
        self._line = 0
        self._rapid = False
        self._out = deque()

    # ------------------------------------------------------------------ input

    @property
    def position(self):
        """Where the last move given ends, in 1/256 step."""
        return self._tail

    @property
    def idle(self):
        """Nothing given is still to come out."""
        return not self._q and self._cur is None and not self._out

    def add_move(self, target, feed_mm_min=None, rapid=False, line=0, exact_stop=False):
        """A straight move to target (six positions in 1/256 step).

        feed_mm_min is the speed along X, Y and Z together - or, for a move of
        the rotary axes alone, along those.  A rapid goes as fast as the axes
        it uses allow.  Returns False for a move that goes nowhere.
        """
        target = tuple(int(v) for v in target)
        delta = tuple(target[i] - self._tail[i] for i in range(6))
        if not any(delta):
            return False
        d_mm = [delta[i] / (SUBSTEP * self._spm[i]) if self._spm[i] > 0 else 0.0 for i in range(6)]
        length = math.sqrt(sum(d * d for d in d_mm))
        linear = math.sqrt(d_mm[0] * d_mm[0] + d_mm[1] * d_mm[1] + d_mm[2] * d_mm[2])
        if length <= 0.0:
            raise PlanError("an axis that is to move has no steps per mm set in the controller")
        unit = tuple(d / length for d in d_mm)

        vmax, acc = _INF, _INF
        for i in range(6):
            if delta[i] == 0:
                continue
            r = abs(unit[i])
            if self._rate_mm[i] <= 0.0 or self._acc_mm[i] <= 0.0:
                raise PlanError("axis %s has no steps per mm, maximum rate or acceleration set in the "
                                "controller" % "XYZABC"[i])
            if r > 1e-12:
                vmax = min(vmax, self._rate_mm[i] / r)
                acc = min(acc, self._acc_mm[i] / r)

        b = _Block()
        b.seq = self._seq
        self._seq += 1
        b.start = self._tail
        b.delta = delta
        b.length = length
        b.unit = unit
        b.rapid = bool(rapid)
        if rapid or feed_mm_min is None:
            b.feed = None
        else:
            # (the feed rate is a speed along X, Y and Z; the planner works along all six)
            feed_len = linear if linear > 1e-9 else length
            b.feed = max(float(feed_mm_min), 0.0) / 60.0 * (length / feed_len)
        b.vmax = vmax
        b.accel = acc
        b.line = line
        b.stop = False
        b.begun = False
        b.prev = self._prev
        self._set_junction(b)
        b.s2 = self._s2_end
        self._s2_end += 2.0 * b.accel * length
        self._set_speeds(b)
        self._push_limit(b.limit_sq + b.s2, b.seq)

        self._q.append(b)
        self._blocks += 1
        self._tail = target
        self._prev = b
        if exact_stop:
            self.add_stop()
        return True

    def add_stop(self):
        """The machine is to stand still at the end of the last move given."""
        b = self._prev
        if b is None:
            return
        b.stop = True
        self._push_limit(self._s2_end, b.seq + 1)
        self._prev = None

    def add_dwell(self, seconds, line=0):
        """Stand still for so long, at the end of the last move given."""
        self.add_stop()
        if seconds > 0:
            self._q.append(("dwell", float(seconds), line))

    def add_mark(self, payload):
        """Something to be done with the machine at rest at this point of the path: next()
        hands the payload back when the slices before it have all been given out."""
        self.add_stop()
        self._q.append(("mark", payload))

    def finish(self):
        """No more is coming: come to rest at the end of what has been given."""
        self.add_stop()

    def restart(self, start):
        """The machine has been moved by other means while it stood (jogged, in a pause
        of the program): the next move given starts from where it stands now."""
        if self._cur is not None or self._blocks:
            raise PlanError("moves are still waiting to be made")
        self._tail = tuple(int(v) for v in start)
        self._at = self._tail
        self._emitted = list(self._tail)
        self._prev = None
        self._done = None
        self._speed_sq = 0.0

    def set_feed_scale(self, scale):
        """Feed override, 1.0 = as programmed.  Takes effect from the slice now being made
        (rapids are not changed by it)."""
        scale = max(0.01, float(scale))
        if abs(scale - self._scale) < 1e-9:
            return
        self._scale = scale
        self._cons.clear()
        blocks = ([self._cur] if self._cur is not None else []) + [b for b in self._q if isinstance(b, _Block)]
        for b in blocks:
            self._set_speeds(b)
            if b is not self._cur:
                self._push_limit(b.limit_sq + b.s2, b.seq)
            if b.stop:
                self._push_limit(b.s2 + 2.0 * b.accel * b.length, b.seq + 1)
        if self._cur is not None:
            self._replan_current()

    # ------------------------------------------------------------- look-ahead

    def _set_junction(self, b):
        """The most a block may be entered at for the corner it begins with."""
        p = b.prev
        if p is None:
            b.junction_sq = 0.0                         # from rest
            return
        # Grbl's junction deviation: the speed at which a circle touching both moves, and
        # passing the corner at the distance 'junction deviation', would be gone round at the
        # acceleration the machine has in the direction the corner turns to.
        cos_theta = -sum(p.unit[i] * b.unit[i] for i in range(6))
        if cos_theta > 0.999999:
            b.junction_sq = 0.0                         # straight back
            return
        if cos_theta < -0.999999:
            b.junction_sq = _INF                        # straight on
            return
        sin_half = math.sqrt(0.5 * (1.0 - cos_theta))
        turn = [b.unit[i] - p.unit[i] for i in range(6)]
        norm = math.sqrt(sum(t * t for t in turn))
        acc = _INF
        for i in range(6):
            r = abs(turn[i]) / norm
            if r > 1e-9 and self._acc_mm[i] > 0.0:
                acc = min(acc, self._acc_mm[i] / r)
        b.junction_sq = acc * self._jd * sin_half / (1.0 - sin_half)

        # A curve drawn as many short moves is a corner at every one of them, and the finer
        # it is drawn the faster that rule alone lets it be taken: a circle of 1 mm radius in
        # chords of 0.002 mm at five times the acceleration the axes have.  So the corner is
        # also held to the speed of the circle that touches both moves at the middle of the
        # shorter - the curve they are a piece of.
        cos_half = math.sqrt(0.5 * (1.0 + cos_theta))
        shorter = min(p.length, b.length)
        radius = 0.5 * shorter * sin_half / cos_half
        least = min(self._acc_mm[i] for i in range(6) if p.delta[i] or b.delta[i])
        round_sq = CURVE_ACROSS * least * radius
        if round_sq < b.junction_sq:
            b.junction_sq = round_sq
            # ...and while they are pulled round it, the axes have less to spare for speeding
            # up and slowing down along it.  (Not a long move that only ends in the curve.)
            along = CURVE_ALONG * least
            if b.length <= 2.0 * shorter and b.accel > along:
                b.accel = along
            if p.length <= 2.0 * shorter and p.accel > along and not p.begun:
                # p is the last move given, and nothing has been planned on the strength of it
                # yet (see _exit_speed_sq): only the end of the list moves
                self._s2_end -= 2.0 * (p.accel - along) * p.length
                p.accel = along

    def _set_speeds(self, b):
        """Nominal speed of a block and, with it, the most it may be entered at."""
        b.vnom = b.vmax if b.feed is None else min(b.vmax, max(b.feed * self._scale, 1e-6))
        p = b.prev
        if p is None:
            b.limit_sq = 0.0
        else:
            b.limit_sq = min(b.junction_sq, p.vnom * p.vnom, b.vnom * b.vnom)

    def _push_limit(self, m, seq):
        """A speed limit at a point of the path, as  limit^2 + s2(point).

        The speed^2 the machine may have at any earlier point P is the least, over all the
        limits ahead of it, of  m - s2(P): what it can slow down from to meet that limit.
        Only limits that are lower than every later one can ever be that least, so the list
        is kept rising and its first entry is the answer - for however many moves ahead.
        """
        cons = self._cons
        while cons and cons[-1][0] >= m:
            cons.pop()
        cons.append((m, seq))

    def _exit_speed_sq(self, b, speed_sq, remaining, must=False):
        """Speed^2 at the end of block b, entered at speed_sq with 'remaining' of it to go.
        None: not known yet, more of the program is wanted first (never with 'must')."""
        cons = self._cons
        while cons and cons[0][1] <= b.seq:
            cons.popleft()
        s_next = b.s2 + 2.0 * b.accel * b.length
        reach = speed_sq + 2.0 * b.accel * remaining
        target = min(cons[0][0] - s_next, reach) if cons else reach
        if target < 0.0:
            target = 0.0
        last = self._prev
        if last is not None:
            # What has been given does not end in a stop: more is to come.  Whatever comes,
            # it must stay possible to come to rest inside what is known - and the last move
            # given is not counted, for the one after it may show it to be part of a curve
            # (_set_junction) and take from the acceleration it was given with.
            rest = last.s2 - s_next
            if rest < target - 1e-9 * (1.0 + target):
                if self._blocks < WINDOW_BLOCKS and not must:
                    return None
                target = max(rest, 0.0)
        # (after the feed override was turned down there may be more speed than can be lost)
        return max(target, speed_sq - 2.0 * b.accel * remaining, 0.0)

    @staticmethod
    def _profile(d, v0_sq, v1_sq, vn, a):
        """Speed over a distance d: [(duration, speed at its start, acceleration), ...]."""
        out = []
        v0 = math.sqrt(v0_sq)
        if v0 > vn * (1.0 + 1e-9):
            # faster than the move is to be made: slow down first
            d_dec = (v0_sq - vn * vn) / (2.0 * a)
            if d_dec >= d:
                v_end = math.sqrt(max(v0_sq - 2.0 * a * d, 0.0))
                out.append(((v0 - v_end) / a, v0, -a))
                return out
            out.append(((v0 - vn) / a, v0, -a))
            d -= d_dec
            v0, v0_sq = vn, vn * vn
        vp_sq = min(vn * vn, (2.0 * a * d + v0_sq + v1_sq) / 2.0)
        vp_sq = max(vp_sq, v0_sq, v1_sq)
        vp = math.sqrt(vp_sq)
        v1 = math.sqrt(v1_sq)
        d2 = d - (vp_sq - v0_sq) / (2.0 * a) - (vp_sq - v1_sq) / (2.0 * a)
        if vp > v0:
            out.append(((vp - v0) / a, v0, a))
        if d2 > 1e-12 and vp > 0.0:
            out.append((d2 / vp, vp, 0.0))
        if vp > v1:
            out.append(((vp - v1) / a, vp, -a))
        return out

    # ---------------------------------------------------------------- slicing

    def next(self):
        """The next thing to send:

            ("slice", steps, duration_us, flags, line)   steps: six counts of 1/256 step
            ("mark", payload)                            see add_mark()
            None                                         more of the program is wanted (or finish())
        """
        while True:
            if self._out:
                return self._out.popleft()
            if self._cur is None:
                if not self._q:
                    return None
                item = self._q[0]
                if isinstance(item, _Block):
                    if not self._begin(item):
                        return None
                    self._q.popleft()
                    self._blocks -= 1
                else:
                    self._q.popleft()
                    self._done = None
                    if item[0] == "dwell":
                        self._dwell(item[1], item[2])
                    else:
                        self._out.append(item)
                continue
            self._advance()

    def _begin(self, b):
        exit_sq = self._exit_speed_sq(b, self._speed_sq, b.length)
        if exit_sq is None:
            return False
        p = self._done
        if p is not None and self._sl_t > 0.0:
            # The slice being filled began before this corner.  It may run on round it only
            # if the straight line it will be played as stays within the tolerance of the
            # corners inside it: at most (its length) x (the turning inside it) / 4.
            turn = math.sqrt(sum((b.unit[i] - p.unit[i]) ** 2 for i in range(6)))
            left = self._slice - self._sl_t
            ahead = math.sqrt(self._speed_sq) * left + 0.5 * self._acc_top * left * left
            if (self._sl_len + ahead) * (self._sl_turn + turn) * 0.25 > CHORD_TOLERANCE_MM:
                self._emit(0)
            else:
                self._sl_turn += turn
        b.begun = True
        self._cur = b
        self._cur_s = 0.0
        self._exit_sq = exit_sq
        self._phases = self._profile(b.length, self._speed_sq, exit_sq, b.vnom, b.accel)
        self._ph_i = 0
        self._ph_t = 0.0
        self._line = b.line
        self._rapid = b.rapid
        return True

    def _replan_current(self):
        b = self._cur
        if self._ph_i < len(self._phases):
            _t, v0, acc = self._phases[self._ph_i]
            v = max(v0 + acc * self._ph_t, 0.0)
        else:
            v = math.sqrt(self._exit_sq)
        remaining = max(b.length - self._cur_s, 0.0)
        exit_sq = self._exit_speed_sq(b, v * v, remaining, must=True)
        self._exit_sq = exit_sq
        self._phases = self._profile(remaining, v * v, exit_sq, b.vnom, b.accel) if remaining > 0.0 else []
        self._ph_i = 0
        self._ph_t = 0.0

    def _advance(self):
        """Go on along the block being cut: to the end of the slice, or of the block."""
        b = self._cur
        if self._ph_i >= len(self._phases):
            self._finish_block()
            return
        duration, v0, acc = self._phases[self._ph_i]
        room = self._slice - self._sl_t
        left = duration - self._ph_t
        dt = left if left <= room else room
        if dt > 0.0:
            t0 = self._ph_t
            ds = v0 * dt + acc * (t0 * dt + 0.5 * dt * dt)
            self._cur_s += ds
            self._sl_len += ds
            self._ph_t += dt
            self._sl_t += dt
            self._time += dt
        if left <= room:
            self._ph_i += 1
            self._ph_t = 0.0
            if self._ph_i >= len(self._phases):
                self._finish_block()
                if self._cur is None and self._sl_t == 0.0:
                    return                              # (the stop at its end closed the slice)
        if self._sl_t >= self._slice - 1e-12:
            self._emit(0)

    def _finish_block(self):
        b = self._cur
        self._cur = None
        self._at = tuple(b.start[i] + b.delta[i] for i in range(6))
        self._speed_sq = self._exit_sq
        if b.stop:
            self._speed_sq = 0.0
            self._done = None
            self._emit(FLAG_LAST)
        else:
            self._done = b

    def _emit(self, flags):
        b = self._cur
        if b is None:
            pos = self._at
        else:
            f = self._cur_s / b.length
            if f > 1.0:
                f = 1.0
            pos = [b.start[i] + int(round(b.delta[i] * f)) for i in range(6)]
        steps = [pos[i] - self._emitted[i] for i in range(6)]
        us = int(round(self._time * 1e6)) - self._us_out
        if us < 1:
            us = 1
        self._us_out += us
        self._emitted = list(pos)
        if self._rapid:
            flags |= FLAG_RAPID
        self._out.append(("slice", steps, us, flags, self._line))
        self._sl_t = 0.0
        self._sl_len = 0.0
        self._sl_turn = 0.0

    def _dwell(self, seconds, line):
        total = int(round(seconds * 1e6))
        self._time += seconds
        self._us_out += total
        while total > 0:
            piece = min(total, int(DWELL_PIECE_S * 1e6))
            total -= piece
            self._out.append(("slice", [0] * 6, piece, FLAG_LAST if total == 0 else 0, line))
