#!/usr/bin/env python3
"""
The trajectory planner (core/trajectory.py) on its own: no controller, no Qt.

    python tests/test_trajectory.py [-k part-of-a-name]

Every path below is planned and the slices that come out are checked against
what a controller would make of them:

  - they add up to exactly the positions asked for;
  - no axis is asked to go faster than its maximum rate;
  - from one slice to the next no axis changes speed by more than its
    acceleration allows (plus, at a corner, the step the junction rule allows);
  - the straight line each slice is played as passes within the tolerance of
    every corner of the program inside it;
  - the result is the same whether the program is handed over all at once or a
    line at a time, as the planner asks for it.
"""

import math
import os
import random
import sys

sys.path.insert(0, os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))

from core import trajectory as tj  # noqa: E402
from core.trajectory import Trajectory, SUBSTEP, FLAG_LAST  # noqa: E402

SPM = [100.0, 100.0, 400.0, 20.0, 20.0, 20.0]         # steps per mm (per degree for A, B, C)
RATE = [8000, 8000, 6000, 2000, 2000, 2000]          # steps/s:   80, 80, 15 mm/s; 100 deg/s
ACC = [50000, 50000, 40000, 10000, 10000, 10000]     # steps/s^2: 500, 500, 100 mm/s^2; 500 deg/s^2


def sub(mm):
    """A position in mm as the planner takes it: 1/256 step."""
    return [int(round(mm[i] * SPM[i] * SUBSTEP)) for i in range(6)]


def mm_of(s):
    return [s[i] / (SPM[i] * SUBSTEP) for i in range(6)]


def pt(x=0.0, y=0.0, z=0.0, a=0.0, b=0.0, c=0.0):
    return [x, y, z, a, b, c]


def plan(points, feed=3000.0, lazy=False, start=None, rapid=(), marks=None, dwells=None, scale_at=None,
         exact=(), spm=SPM, rate=RATE, acc=ACC):
    """Plan a path through points (mm).  Returns (slices, others) where a slice is
    (steps, us, flags, line) and others are ("mark", payload, index of the slice it follows).

    lazy: hand over a point only when the planner asks for more.
    rapid / exact: indexes of points reached by a rapid / with an exact stop.
    marks, dwells: {index of a point: payload / seconds} placed after that point.
    scale_at: (index of a slice, feed scale) - turn the feed override there.
    """
    start = start or pt()
    t = Trajectory(spm, rate, acc, [int(round(start[i] * spm[i] * SUBSTEP)) for i in range(6)])
    todo = list(enumerate(points))
    marks = marks or {}
    dwells = dwells or {}
    finished = [False]

    def give():
        if not todo:
            if not finished[0]:
                t.finish()
                finished[0] = True
                return True
            return False
        i, p = todo.pop(0)
        t.add_move([int(round(p[k] * spm[k] * SUBSTEP)) for k in range(6)], feed, rapid=i in rapid, line=i,
                   exact_stop=i in exact)
        if i in dwells:
            t.add_dwell(dwells[i], line=i)
        if i in marks:
            t.add_mark(marks[i])
        return True

    if not lazy:
        while give():
            pass
    slices, others = [], []
    while True:
        if scale_at and len(slices) == scale_at[0]:
            t.set_feed_scale(scale_at[1])
        item = t.next()
        if item is None:
            if not give():
                break
            continue
        if item[0] == "slice":
            slices.append(item[1:])
        else:
            others.append((item[0], item[1], len(slices)))
    assert t.idle, "the planner still holds something"
    return slices, others


def speeds(slices, spm=SPM):
    """Velocity of each slice: six values in mm/s."""
    return [[st[i] / (spm[i] * SUBSTEP) / (us / 1e6) for i in range(6)] for st, us, _f, _l in slices]


def total_time(slices):
    return sum(s[1] for s in slices) / 1e6


def check_exact(slices, points, start=None, spm=SPM):
    pos = [int(round((start or pt())[i] * spm[i] * SUBSTEP)) for i in range(6)]
    for st, us, _f, _l in slices:
        assert us >= 1, "a slice of no duration"
        for i in range(6):
            pos[i] += st[i]
    want = [int(round(points[-1][i] * spm[i] * SUBSTEP)) for i in range(6)]
    assert pos == want, "the slices end at %s, the path at %s" % (pos, want)


def check_limits(slices, spm=SPM, rate=RATE, acc=ACC, jd=tj.JUNCTION_DEVIATION_MM):
    """Maximum rate and acceleration of every axis."""
    v = speeds(slices, spm)
    worst_rate, worst_acc = 0.0, 0.0
    for k, (st, us, _f, _l) in enumerate(slices):
        for i in range(6):
            lim = rate[i] / spm[i]
            # (a position is rounded to 1/256 step at each end of a slice)
            slack = 2.0 / (spm[i] * SUBSTEP) / (us / 1e6)
            assert abs(v[k][i]) <= lim * 1.0005 + slack, "slice %d: axis %d at %.3f, its maximum is %.3f" % (
                k, i, v[k][i], lim)
            worst_rate = max(worst_rate, abs(v[k][i]) / lim)
        prev_v = v[k - 1] if k else [0.0] * 6
        prev_us = slices[k - 1][1] if k else us
        # the speed of a slice is its mean: from the middle of one to the middle of the next
        dt = (us + prev_us) / 2e6
        for i in range(6):
            a = acc[i] / spm[i]
            # at a corner the junction rule allows a step of up to 2.83 * sqrt(acceleration * deviation)
            allowed = a * dt * 1.02 + 2.9 * math.sqrt(a * jd) + 4.0 / (spm[i] * SUBSTEP) / (min(us, prev_us) / 1e6)
            dv = abs(v[k][i] - prev_v[i])
            assert dv <= allowed, "slice %d: axis %d changes speed by %.3f in %.2f ms (allowed %.3f)" % (
                k, i, dv, dt * 1e3, allowed)
            worst_acc = max(worst_acc, dv / allowed)
    last = v[-1]
    for i in range(6):
        a = acc[i] / spm[i]
        assert abs(last[i]) <= a * slices[-1][1] / 1e6 * 1.02 + 2.9 * math.sqrt(a * jd), \
            "the last slice still moves axis %d at %.3f" % (i, last[i])
    return worst_rate, worst_acc


def dist_point_segment(p, a, b):
    ab = [b[i] - a[i] for i in range(6)]
    ap = [p[i] - a[i] for i in range(6)]
    l2 = sum(x * x for x in ab)
    f = 0.0 if l2 == 0 else max(0.0, min(1.0, sum(ap[i] * ab[i] for i in range(6)) / l2))
    return math.sqrt(sum((ap[i] - f * ab[i]) ** 2 for i in range(6)))


def check_path(slices, points, start=None, spm=SPM, tol=tj.CHORD_TOLERANCE_MM):
    """Every slice ends on the move it says it belongs to, and the corners of the program
    inside a slice lie within the tolerance of the straight line it is played as.
    (plan() numbers the moves: the "line" of a slice is the index of its move.)"""
    verts = [start or pt()] + [list(p) for p in points]
    verts = [[int(round(v[i] * spm[i] * SUBSTEP)) / (spm[i] * SUBSTEP) for i in range(6)] for v in verts]
    eps = 1.5 * math.sqrt(sum((1.0 / (s * SUBSTEP)) ** 2 for s in spm))
    seg = 0                                         # the move verts[seg] -> verts[seg+1] the path is on
    pos = [int(round((start or pt())[i] * spm[i] * SUBSTEP)) for i in range(6)]
    here = mm_of_spm(pos, spm)
    worst = 0.0
    for k, (st, _us, _f, line) in enumerate(slices):
        for i in range(6):
            pos[i] += st[i]
        there = mm_of_spm(pos, spm)
        assert line >= seg, "slice %d belongs to move %d, after one of move %d" % (k, line, seg)
        first, seg = seg, line
        d = dist_point_segment(there, verts[seg], verts[seg + 1])
        assert d <= eps, "slice %d ends %.5f mm off its move (%d)" % (k, d, seg)
        for j in range(first + 1, seg + 1):
            d = dist_point_segment(verts[j], here, there)
            worst = max(worst, d)
            assert d <= tol + eps, "slice %d cuts the corner at %s by %.4f mm" % (k, verts[j][:3], d)
        here = there
    return worst


def mm_of_spm(s, spm):
    return [s[i] / (spm[i] * SUBSTEP) for i in range(6)]


def full_check(points, **kw):
    slices, others = plan(points, **kw)
    start = kw.get("start")
    check_exact(slices, points, start)
    check_limits(slices)
    check_path(slices, points, start)
    return slices, others


# ----------------------------------------------------------------------- tests

def t_one_move():
    slices, _ = full_check([pt(100)], feed=3000)
    # 100 mm at 50 mm/s with 500 mm/s^2: 2.0 s at speed + 0.1 s for speeding up and slowing down
    assert abs(total_time(slices) - 2.1) < 0.01, total_time(slices)
    assert slices[-1][2] & FLAG_LAST, "the last slice is not marked as the end"
    top = max(abs(v[0]) for v in speeds(slices))
    assert 49.9 < top < 50.1, top


def t_short_moves_keep_speed():
    # what the planner is for: 200 moves of 0.5 mm in a line are one move of 100 mm
    points = [pt(0.5 * i) for i in range(1, 201)]
    slices, _ = full_check(points, feed=3000)
    assert abs(total_time(slices) - 2.1) < 0.01, "200 moves of 0.5 mm took %.3f s, one of 100 mm takes 2.1" % \
        total_time(slices)
    v = [abs(s[0]) for s in speeds(slices)]
    t, slow = 0.0, 50.0
    for k, s in enumerate(slices):
        if 0.3 < t < 1.8:
            slow = min(slow, v[k])
        t += s[1] / 1e6
    assert slow > 49.9, "the speed fell to %.2f mm/s between the moves" % slow


def t_tiny_moves():
    # 2000 moves of 0.01 mm: more of them than fit between one slice and the next
    points = [pt(0.01 * i) for i in range(1, 2001)]
    slices, _ = full_check(points, feed=3000)
    assert abs(total_time(slices) - (20.0 / 50 + 0.1)) < 0.01, total_time(slices)
    assert len(slices) < 140, "%d slices for half a second of motion" % len(slices)


def t_lazy_is_the_same():
    rnd = random.Random(5)
    points, p = [], pt()
    for _ in range(300):
        p = [p[0] + rnd.uniform(-3, 3), p[1] + rnd.uniform(-3, 3), p[2] + rnd.uniform(-0.3, 0.3), 0, 0, 0]
        points.append(p)
    a, _ = plan(points, feed=2400)
    b, _ = plan(points, feed=2400, lazy=True)
    assert a == b, "handing the program over a line at a time changed the plan (%d and %d slices)" % (len(a), len(b))
    check_exact(a, points)
    check_limits(a)
    check_path(a, points)


def t_square_corners():
    points = [pt(20), pt(20, 20), pt(0, 20), pt(0, 0)]
    slices, _ = full_check(points, feed=3000)
    # a right angle is taken at sqrt(a * deviation * 2.414) = 3.47 mm/s, not at rest and not at speed
    v = speeds(slices)
    pos, slowest = [0.0, 0.0], 99.0
    for k, (st, us, _f, _l) in enumerate(slices):
        pos[0] += st[0] / (SPM[0] * SUBSTEP)
        pos[1] += st[1] / (SPM[1] * SUBSTEP)
        if abs(pos[0] - 20) < 0.5 and abs(pos[1]) < 0.5:
            slowest = min(slowest, math.hypot(v[k][0], v[k][1]))
    assert 2.0 < slowest < 6.0, "speed at the corner: %.2f mm/s" % slowest
    # four sides of 20 mm: 0.4 s at speed each, less what the corners take
    assert 1.9 < total_time(slices) < 2.2, total_time(slices)


def t_circle():
    # a circle of radius 10 as an arc is handed over: 0.002 mm chords
    r = 10.0
    step = 2.0 * math.acos(1.0 - 0.002 / r)
    n = int(math.ceil(2 * math.pi / step))
    points = [pt(r * math.cos(2 * math.pi * i / n) - r, r * math.sin(2 * math.pi * i / n)) for i in range(1, n + 1)]
    points[-1] = pt(0, 0)
    slices, _ = full_check(points, feed=3000)
    # 62.8 mm at 50 mm/s: 1.26 s, + 0.2 for speeding up and slowing down - round a curve with
    # half the acceleration, the rest being kept for the turning.  The circle itself allows
    # sqrt(0.866 * 500 * 10) = 66 mm/s.
    assert abs(total_time(slices) - (2 * math.pi * r / 50 + 50.0 / 250)) < 0.03, total_time(slices)
    assert 49.9 < max(math.hypot(v[0], v[1]) for v in speeds(slices)) < 50.1
    pos = [0.0, 0.0]
    for st, _us, _f, _l in slices:
        pos[0] += st[0] / (SPM[0] * SUBSTEP)
        pos[1] += st[1] / (SPM[1] * SUBSTEP)
        off = abs(math.hypot(pos[0] + r, pos[1]) - r)
        assert off < 0.0025, "a slice ends %.4f mm off the circle" % off


def t_small_circle_is_slowed():
    # radius 1 mm: the acceleration allows sqrt(0.866 * 500 * 1) = 20.8 mm/s round it, whatever
    # the feed rate (the junction rule alone would let it be taken at 50)
    r = 1.0
    step = 2.0 * math.acos(1.0 - 0.002 / r)
    n = int(math.ceil(2 * math.pi / step))
    points = [pt(r * math.cos(2 * math.pi * i / n) - r, r * math.sin(2 * math.pi * i / n)) for i in range(1, n + 1)]
    points[-1] = pt(0, 0)
    slices, _ = full_check(points, feed=3000)
    v = speeds(slices)
    top = max(math.hypot(s[0], s[1]) for s in v)
    assert 20.0 < top < 21.5, "top speed round a 1 mm circle: %.1f mm/s" % top
    # ...and neither axis is asked for more acceleration than it has - speeding up and
    # turning together.  (Over ten slices: from one slice to the next the speed changes in
    # steps, as it does along a straight line.)
    worst = 0.0
    for k in range(len(v) - 10):
        dt = (sum(s[1] for s in slices[k + 1:k + 10]) + (slices[k][1] + slices[k + 10][1]) / 2) / 1e6
        worst = max(worst, abs(v[k + 10][0] - v[k][0]) / dt, abs(v[k + 10][1] - v[k][1]) / dt)
    assert worst < 500, "acceleration round a 1 mm circle: %.0f mm/s^2 (the axes have 500)" % worst
    assert worst > 400, "acceleration round a 1 mm circle: only %.0f mm/s^2 of the 500 there is" % worst


def t_straight_into_a_curve():
    # a long straight move that ends in a curve keeps its own acceleration: only the pieces
    # of the curve give half of it up
    r = 5.0
    step = 2.0 * math.acos(1.0 - 0.002 / r)
    n = int(math.ceil((math.pi / 2) / step))
    points = [pt(60)] + [pt(60 + r * math.sin(math.pi / 2 * i / n), r - r * math.cos(math.pi / 2 * i / n))
                         for i in range(1, n + 1)] + [pt(65, 65)]
    slices, _ = full_check(points, feed=3000)
    v = speeds(slices)
    assert abs((v[10][0] - v[5][0]) / 0.020 - 500) < 5, "the straight move speeds up at %.0f mm/s^2" % (
        (v[10][0] - v[5][0]) / 0.020)
    # round the corner at sqrt(0.866 * 500 * 5) = 46.5 mm/s at each of its vertices (a little
    # more between two of them; its first and last piece are where the speed is changed)
    corner = [math.hypot(v[k][0], v[k][1]) for k, s in enumerate(slices) if 2 <= s[3] <= n - 1]
    assert 46.0 < min(corner) and max(corner) < 47.4, "speed round the corner: %.1f..%.1f" % (min(corner), max(corner))
    assert abs(total_time(slices) - (60 + math.pi * r / 2 + 60) / 50.0 - 0.1) < 0.03, total_time(slices)


def t_reversal():
    slices, _ = full_check([pt(30), pt(0)], feed=3000)
    # there and back: at rest at the far end
    pos, v = 0.0, speeds(slices)
    at_end = [abs(v[k][0]) for k, s in enumerate(slices) if abs((pos := pos + s[0][0] / (SPM[0] * SUBSTEP)) - 30) < 0.002]
    assert at_end and min(at_end) < 2.5, "speed at the turning point: %s" % at_end
    assert abs(total_time(slices) - 2 * (30.0 / 50 + 0.1)) < 0.02, total_time(slices)


def t_random_paths():
    rnd = random.Random(11)
    worst_dev = 0.0
    for case in range(12):
        points, p = [], pt()
        for _ in range(rnd.randint(5, 120)):
            scale = rnd.choice([0.02, 0.2, 2.0, 20.0])
            p = [p[0] + rnd.uniform(-scale, scale), p[1] + rnd.uniform(-scale, scale),
                 p[2] + rnd.uniform(-scale, scale) * 0.1, p[3] + (rnd.uniform(-5, 5) if rnd.random() < 0.2 else 0), 0, 0]
            points.append(p)
        feed = rnd.choice([300.0, 1500.0, 3000.0, 6000.0])
        slices, _ = plan(points, feed=feed, lazy=case % 2 == 0)
        check_exact(slices, points)
        check_limits(slices)
        worst_dev = max(worst_dev, check_path(slices, points))
    assert worst_dev > 0.0, "no slice ever ran on round a corner: the check of that is not being made"


def t_rotary_alone():
    # A alone: the feed rate is degrees a minute, and its own limits hold
    slices, _ = full_check([pt(a=90)], feed=3000)
    top = max(abs(v[3]) for v in speeds(slices))
    assert 49.5 < top < 50.5, top
    slices, _ = full_check([pt(a=90)], feed=60000)
    top = max(abs(v[3]) for v in speeds(slices))
    assert 99.0 < top < 100.5, "A went at %.1f deg/s, its maximum is 100" % top


def t_rapid():
    slices, _ = full_check([pt(40, 40), pt(40, 40, -5), pt(80, 40, -5)], feed=600, rapid=(0,))
    v = speeds(slices)
    assert max(abs(s[0]) for s in v) > 79.0, "the rapid did not reach X's maximum rate"
    assert all(s[2] & tj.FLAG_RAPID for s in slices if s[3] == 0)
    # the plunge at F600 = 10 mm/s, and Z's acceleration (100 mm/s^2) - check_limits() holds it to that
    assert max(abs(s[2]) for s in v) < 10.05


def t_z_limits_a_slope():
    # a move that is mostly X but takes Z along: Z's maximum rate (15 mm/s) holds the whole move back
    slices, _ = full_check([pt(30, 0, 30)], feed=6000)
    v = speeds(slices)
    assert 14.9 < max(abs(s[2]) for s in v) <= 15.01
    assert max(abs(s[0]) for s in v) <= 15.01


def t_exact_stop():
    points = [pt(10), pt(20), pt(30)]
    slices, _ = full_check(points, feed=3000, exact=(0, 1, 2))
    assert sum(1 for s in slices if s[2] & FLAG_LAST) == 3
    assert abs(total_time(slices) - 3 * (10.0 / 50 + 0.1)) < 0.02, total_time(slices)


def t_dwell_and_marks():
    points = [pt(10), pt(20), pt(30)]
    slices, others = plan(points, feed=3000, dwells={0: 1.25}, marks={1: "spindle off"})
    check_exact(slices, points)
    assert others == [("mark", "spindle off", others[0][2])], others
    k = others[0][2]
    assert slices[k - 1][2] & FLAG_LAST, "the slice before a mark does not end at rest"
    pos = sum(s[0][0] for s in slices[:k])
    assert pos == sub(pt(20))[0], "the mark came at X = %.3f, not at 20" % (pos / (SPM[0] * SUBSTEP))
    still = [s for s in slices if not any(s[0])]
    assert abs(sum(s[1] for s in still) / 1e6 - 1.25) < 1e-6, "dwell of %.3f s" % (sum(s[1] for s in still) / 1e6)
    assert still[-1][2] & FLAG_LAST and all(s[1] <= 500000 for s in still)
    first_still = slices.index(still[0])
    assert sum(s[0][0] for s in slices[:first_still]) == sub(pt(10))[0], "the dwell is not at X = 10"
    assert abs(total_time(slices) - (3 * (10.0 / 50 + 0.1) + 1.25)) < 0.02, total_time(slices)


def t_feed_override():
    points = [pt(0.5 * i) for i in range(1, 401)]                   # 200 mm
    for scale, top in ((0.5, 25.0), (1.5, 75.0)):
        slices, _ = plan(points, feed=3000, scale_at=(120, scale), lazy=True)
        check_exact(slices, points)
        check_limits(slices)
        v = [abs(s[0]) for s in speeds(slices)]
        assert 49.9 < max(v[:120]) < 50.1
        # it has taken effect a tenth of a second (25 slices) later, and holds
        assert all(abs(x - top) < 0.1 for x in v[150:200]), "speed after the override: %.1f..%.1f, not %.1f" % (
            min(v[150:200]), max(v[150:200]), top)
    # turned down in the middle of one long move
    slices, _ = plan([pt(200)], feed=3000, scale_at=(200, 0.1))
    check_exact(slices, [pt(200)])
    check_limits(slices)
    v = [abs(s[0]) for s in speeds(slices)]
    assert all(abs(x - 5.0) < 0.05 for x in v[240:300]), "speed after the override: %s" % v[240:245]


def t_override_then_corner():
    # turned up just before a corner: the corner's own limit still holds
    points = [pt(20), pt(20, 20)]
    slices, _ = plan(points, feed=1200, scale_at=(60, 2.0))
    check_exact(slices, points)
    check_limits(slices)
    check_path(slices, points)


def t_window_full():
    # far more short moves than the planner holds at once, on a machine slow to stop: it may not
    # reach the feed rate, but what it plans must hold - and it must not wait for the end of the file
    acc = [2000] * 6                                                # 20 mm/s^2 on X: 62 mm to stop from 50 mm/s
    points = [pt(0.01 * i) for i in range(1, 6001)]                 # 60 mm in moves of 0.01 mm
    t = Trajectory(SPM, RATE, acc, [0] * 6)
    asked = 0
    slices = []
    most = 0
    todo = list(points)
    while True:
        item = t.next()
        if item is None:
            if not todo:
                if t.idle:
                    break
                t.finish()
                continue
            t.add_move(sub(todo.pop(0)), 3000)
            asked += 1
            most = max(most, t._blocks)
            continue
        slices.append(item[1:])
    assert most <= tj.WINDOW_BLOCKS, "%d moves held" % most
    check_exact(slices, points)
    check_limits(slices, acc=acc)
    top = max(abs(s[0]) for s in speeds(slices))
    # 10 mm of look-ahead at 20 mm/s^2 allows sqrt(2 * 20 * 10) = 20 mm/s
    assert 19.0 < top < 21.0, "top speed with the window full: %.1f mm/s" % top


def t_nothing_and_errors():
    t = Trajectory(SPM, RATE, ACC, sub(pt(5)))
    assert t.add_move(sub(pt(5)), 600) is False, "a move to where the machine is counted as a move"
    t.finish()
    assert t.next() is None and t.idle
    t = Trajectory(SPM, [8000, 8000, 6000, 0, 0, 0], ACC, [0] * 6)
    t.add_move(sub(pt(5)), 600)                                     # fine: A is not asked to move
    try:
        t.add_move(sub(pt(5, a=10)), 600)
    except tj.PlanError as e:
        assert "axis A" in str(e), e
    else:
        raise AssertionError("a move of an axis with no maximum rate was planned")


def t_from_anywhere():
    start = pt(-12.3456, 7.001, 3.0)
    points = [pt(0, 0, 3), pt(0, 0, 0), pt(5.5555, 0.0001, 0)]
    full_check(points, feed=900, start=start)


def t_long_move_time():
    # a move too long for one slice count to matter: 2 m at 80 mm/s
    slices, _ = plan([pt(2000)], feed=None, rapid=(0,))
    check_exact(slices, [pt(2000)])
    assert abs(total_time(slices) - (2000.0 / 80 + 80.0 / 500)) < 0.01, total_time(slices)
    assert all(s[1] == 4000 for s in slices[:-1]), "slices are not 4 ms each"


TESTS = [
    ("one move: time, top speed, end", t_one_move),
    ("short moves in a line keep their speed", t_short_moves_keep_speed),
    ("moves far shorter than a slice", t_tiny_moves),
    ("the same plan a line at a time", t_lazy_is_the_same),
    ("a square: corners taken at their speed", t_square_corners),
    ("a circle: time and roundness", t_circle),
    ("a small circle is slowed by its radius", t_small_circle_is_slowed),
    ("a straight move into a curve and out of it", t_straight_into_a_curve),
    ("there and back", t_reversal),
    ("random paths: exact, within limits, on the path", t_random_paths),
    ("a rotary axis alone", t_rotary_alone),
    ("rapid, then a feed move", t_rapid),
    ("the slowest axis holds a sloping move back", t_z_limits_a_slope),
    ("exact stop", t_exact_stop),
    ("dwell and marks in their place", t_dwell_and_marks),
    ("feed override", t_feed_override),
    ("feed override before a corner", t_override_then_corner),
    ("more moves than are held at once", t_window_full),
    ("no move, and an axis with no settings", t_nothing_and_errors),
    ("from any starting position", t_from_anywhere),
    ("a long move: time and slice length", t_long_move_time),
]


def main():
    only = sys.argv[sys.argv.index("-k") + 1] if "-k" in sys.argv else ""
    failed = 0
    for name, fn in TESTS:
        if only and only not in name:
            continue
        try:
            fn()
            print("PASS  %s" % name)
        except AssertionError as e:
            failed += 1
            print("FAIL  %s\n      %s" % (name, e))
    print("\n%d failed" % failed if failed else "\nall passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
