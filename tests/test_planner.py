#!/usr/bin/env python3
"""
Tests of the program reader (core/planner.py): what it makes of G-code lines.

    python tests/test_planner.py [-k part-of-a-name]

Plain Python, no controller and no window needed.
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from core.gcode_parser import parse_line                        # noqa: E402
from core.planner import MotionPlanner, ProgramError, SUBSTEP   # noqa: E402

SPM = [100.0, 100.0, 400.0, 20.0, 20.0, 20.0]
RATE = [8000, 8000, 6000, 2000, 2000, 2000]
ACC = [50000, 50000, 40000, 10000, 10000, 10000]


def planner(at=(0, 0, 0, 0, 0, 0), offset=(0, 0, 0, 0, 0, 0)):
    p = MotionPlanner()
    p.configure(steps_per_mm=SPM, max_rate=RATE, acceleration=ACC)
    p.work_offset = [float(v) for v in offset]
    p.begin_run(list(at))
    return p


def run(p, text):
    """Every action of a program, with the index of its line in front."""
    out = []
    for n, raw in enumerate(text.strip().splitlines()):
        for action in p.interpret(parse_line(raw, n + 1)):
            out.append((n,) + tuple(action))
    return out


def moves(actions):
    return [a for a in actions if a[1] == 'move']


def mm(target):
    """A move's target (1/256 step) in mm."""
    return [target[i] / (SUBSTEP * SPM[i]) for i in range(6)]


def refused(text, part, p=None):
    p = p or planner()
    try:
        run(p, text)
    except ProgramError as exc:
        assert part in str(exc), "refused, but with: %s" % exc
        return
    raise AssertionError("not refused: %r" % text)


def near(a, b, tol=1e-6):
    return abs(a - b) <= tol


# ---------------------------------------------------------------------------

def t_lines_and_modes():
    a = run(planner(), """
G21 G90
G0 X10 Y5
G1 Z-2 F300
X20
G91
G1 X1 Y1
G90 G0 Z5
""")
    m = moves(a)
    assert len(m) == 5, a
    assert m[0][2:] == ([256000, 128000, 0, 0, 0, 0], None, True, False), m[0]
    assert m[1][2][2] == -2 * 400 * 256 and m[1][3] == 300.0 and m[1][4] is False
    assert m[2][2][0] == 20 * 100 * 256 and m[2][3] == 300.0, "the move with no G word is a G1"
    assert mm(m[3][2])[:2] == [21.0, 6.0], "G91: %s" % mm(m[3][2])
    assert m[4][4] is True and mm(m[4][2])[2] == 5.0


def t_every_word_of_a_line():
    # What a line has is all done, and in the order the standard gives - not only one "command"
    a = run(planner(), "G0 X10 M3 S9000 M8\nG1 G91 X5 F600 M5 M9\n")
    assert [x[1] for x in a] == ['io', 'move', 'io', 'move'], a
    assert a[0] == (0, 'io', 1, 9000, 1), a[0]
    assert a[2] == (1, 'io', 0, 9000, 0), a[2]
    assert mm(a[3][2])[0] == 15.0


def t_spindle_speed_alone():
    p = planner()
    a = run(p, "S5000\nM3\nS8000\nM5\nS100\n")
    assert [x[1:] for x in a] == [('io', 1, 5000, 0), ('io', 1, 8000, 0), ('io', 0, 8000, 0)], a


def t_coolant():
    a = run(planner(), "M8\nM7\nM9\nM7\nM7 M8\n")
    assert [x[4] for x in a] == [1, 3, 0, 2, 3], "flood is bit 0 (M8), mist bit 1 (M7): %s" % a


def t_inches():
    a = run(planner(), "G20\nG1 X1 Y-0.5 A90 F10\nG21\nG1 X0\n")
    m = moves(a)
    assert near(mm(m[0][2])[0], 25.4, 1e-4) and near(mm(m[0][2])[1], -12.7, 1e-4)
    assert mm(m[0][2])[3] == 90.0, "the rotary axes are in degrees whatever the units"
    assert near(m[0][3], 254.0), "F in inches a minute: %s" % m[0][3]
    assert near(m[1][3], 254.0), "the feed stays what it was set to"
    a = run(planner(), "G20\nG1 A90 F100\n")
    assert moves(a)[0][3] == 100.0, "a rotary move alone: degrees a minute, in inches too"


def t_work_zero_and_position():
    # The work zero is at machine X50 Y20; the machine stands at X60 (6000 steps), Y20, Z2
    p = planner(at=(6000, 2000, 800, 0, 0, 0), offset=(50, 20, 0, 0, 0, 0))
    assert [round(v, 6) for v in p.position[:3]] == [10.0, 0.0, 2.0], p.position
    a = run(p, "G1 X0 Y0 F100\nG91 G1 X1\n")
    m = moves(a)
    assert mm(m[0][2])[:3] == [50.0, 20.0, 2.0], "program zero is the work zero: %s" % mm(m[0][2])
    assert mm(m[1][2])[0] == 51.0


def t_machine_coordinates():
    p = planner(at=(6000, 2000, 800, 0, 0, 0), offset=(50, 20, 0, 0, 0, 0))
    a = run(p, "G53 G0 Z0\nG53 G0 X5\nG0 X5\n")
    m = moves(a)
    assert mm(m[0][2])[2] == 0.0 and mm(m[0][2])[0] == 60.0
    assert mm(m[1][2])[0] == 5.0, "G53 X5 is the machine's X5"
    assert mm(m[2][2])[0] == 55.0, "and without G53 the work's"
    refused("G2 G53 X1 I1 F100", "G53")


def t_home_g28():
    p = planner(at=(6000, 2000, 800, 0, 0, 0), offset=(50, 20, 0, 0, 0, 0))
    a = run(p, "G91 G28 Z0\nG90\nG28 X70 Y30\n")
    m = moves(a)
    assert len(m) == 3, a
    assert mm(m[0][2])[:3] == [60.0, 20.0, 0.0], "only Z goes to the machine's zero: %s" % mm(m[0][2])
    assert m[0][3] is None and m[0][4] is True
    assert mm(m[1][2])[:3] == [120.0, 50.0, 0.0], "by way of the point named"
    assert mm(m[2][2])[:3] == [0.0, 0.0, 0.0]
    a = run(planner(at=(100, 200, 400, 20, 0, 0)), "G28\n")
    assert moves(a)[0][2] == [0] * 6, "G28 alone: every axis"


def t_g92():
    p = planner(at=(1000, 0, 0, 0, 0, 0))
    a = run(p, "G92 X0\nG1 X5 F100\nG92.1\nG1 X5\n")
    m = moves(a)
    assert mm(m[0][2])[0] == 15.0, "after G92 X0 at machine X10, X5 is machine X15"
    assert mm(m[1][2])[0] == 5.0, "and after G92.1 it is machine X5 again"
    refused("G92", "G92 with no axis")


def t_dwell_pause_end():
    a = run(planner(), "G4 P1.5\nM0\nT3 M6\nG1 X1 F100 M30\nG1 X50\n")
    assert a[0] == (0, 'dwell', 1.5)
    assert a[1][1] == 'pause' and "M0" in a[1][2]
    assert a[2][1] == 'pause' and "tool 3" in a[2][2]
    assert [x[1] for x in a[3:6]] == ['move', 'io', 'end'], "M30 comes after the move of its line: %s" % a[3:]
    refused("G4 X2", "G4 with an axis word")
    refused("G4", "P word")
    refused("T2 M6 G0 X5", "M6 with a move")


def t_exact_stop():
    a = run(planner(), "G1 X1 F100\nG61\nG1 X2\nG64\nG1 X3\nG9 G1 X4\nG1 X5\n")
    assert [m[5] for m in moves(a)] == [False, True, False, True, False]


def t_inverse_time():
    a = run(planner(), "G93\nG1 X30 Y40 F2\nG1 A90 F4\nG94\nG1 X0 F120\n")
    m = moves(a)
    assert near(m[0][3], 100.0), "50 mm in half a minute: %s" % m[0][3]
    assert near(m[1][3], 360.0), "90 degrees in a quarter of a minute: %s" % m[1][3]
    assert m[2][3] == 120.0
    refused("G93\nG1 X5", "G93")


def arc_points(p, text):
    start = [p.position[i] for i in range(6)]
    m = moves(run(p, text))
    return start, [mm(x[2]) for x in m], m


def t_arc_quarter():
    p = planner()
    run(p, "G0 X10 Y0")
    start, pts, m = arc_points(p, "G3 X0 Y10 I-10 J0 F600")
    assert len(pts) > 20, "a quarter of a 10 mm circle in %d chords" % len(pts)
    for q in pts:
        assert abs(math.hypot(q[0], q[1]) - 10.0) < 0.0003, q
    assert near(pts[-1][0], 0.0) and near(pts[-1][1], 10.0)
    # counter-clockwise: the angle only grows
    angles = [math.atan2(q[1], q[0]) for q in pts]
    assert all(b > a for a, b in zip([0.0] + angles, angles)), "not counter-clockwise"
    # the chords stay within the tolerance of the arc
    prev = start
    for q in pts:
        mid = math.hypot((prev[0] + q[0]) / 2, (prev[1] + q[1]) / 2)
        assert 10.0 - mid < 0.0022, "a chord %.4f mm inside the arc" % (10.0 - mid)
        prev = q
    assert all(x[3] == 600.0 for x in m)


def t_arc_clockwise_and_full_circle():
    p = planner()
    run(p, "G0 X10 Y0")
    _s, pts, _m = arc_points(p, "G2 X0 Y-10 I-10 F600")
    assert pts[0][1] < 0 and near(pts[-1][1], -10.0), "clockwise from (10,0) goes down first"
    p = planner()
    run(p, "G0 X10 Y0")
    _s, pts, _m = arc_points(p, "G2 I-10 F600")
    assert len(pts) > 100 and near(pts[-1][0], 10.0) and near(pts[-1][1], 0.0, 1e-5), "a full circle"
    assert min(q[0] for q in pts) < -9.99, "it goes all the way round"


def t_arc_by_radius():
    # From (0,0) to (10,10) with a radius of 10: a quarter turn about (10,0) clockwise or
    # about (0,10) counter-clockwise; with a negative R the three quarters about the other
    for text, cx, cy in (("G2 X10 Y10 R10 F600", 10.0, 0.0), ("G3 X10 Y10 R10 F600", 0.0, 10.0),
                         ("G2 X10 Y10 R-10 F600", 0.0, 10.0), ("G3 X10 Y10 R-10 F600", 10.0, 0.0)):
        p = planner()
        _s, pts, _m = arc_points(p, text)
        for q in pts:
            assert abs(math.hypot(q[0] - cx, q[1] - cy) - 10.0) < 0.0003, "%s: centre is not (%g, %g)" % (text, cx, cy)
        # (a quarter of this circle is 40 chords, three quarters 118)
        if "R-" in text:
            assert 110 < len(pts) < 125, "%s: %d chords, not the long way round" % (text, len(pts))
        else:
            assert 35 < len(pts) < 45, "%s: %d chords, not the short way" % (text, len(pts))
    refused("G2 X10 Y0 R4 F100", "too small")
    refused("G2 X0 Y0 R5 F100", "cannot end where it starts")


def t_arc_planes_and_helix():
    # G18: the arc is in Z and X; G2 there turns from +Z towards +X
    p = planner()
    run(p, "G0 Z10")
    _s, pts, _m = arc_points(p, "G18 G3 Z0 X10 K-10 Y4 F600")
    for q in pts:
        assert abs(math.hypot(q[2], q[0]) - 10.0) < 0.0003, q
    assert near(pts[-1][1], 4.0) and 0 < pts[len(pts) // 2][1] < 4.0, "Y goes along evenly"
    p = planner()
    run(p, "G0 Y10")
    _s, pts, _m = arc_points(p, "G19 G3 Y0 Z10 J-10 F600")
    for q in pts:
        assert abs(math.hypot(q[1], q[2]) - 10.0) < 0.0003, q
    # a helix in G17: the feed is along the path
    p = planner()
    run(p, "G0 X10")
    _s, pts, m = arc_points(p, "G17 G93 G2 I-10 Z-5 F1")
    assert near(m[0][3], math.hypot(2 * math.pi * 10, 5), 1e-6), "G93 on a helix: its whole length a minute"


def t_arc_absolute_centre():
    p = planner()
    run(p, "G0 X20 Y10")
    _s, pts, _m = arc_points(p, "G90.1 G3 X10 Y20 I10 J10 F600")
    for q in pts:
        assert abs(math.hypot(q[0] - 10, q[1] - 10) - 10.0) < 0.0003, q
    refused("G90.1 G3 X0 Y10 I0 F100", "needs both")


def t_arc_errors():
    refused("G0 X10\nG2 X0 Y9 I-10 F100", "not on its circle")
    refused("G2 X5 Y5 F100", "neither a centre")
    refused("G2 X10 Y0 R5 I5 F100", "both a radius")


def t_refusals():
    refused("G1 X5", "no feed rate")
    refused("G41 D1", "cutter radius compensation")
    refused("G43 H1", "tool table")
    refused("G55", "one work zero")
    refused("G81 X1 Y1 Z-3 R2 F100", "drilling cycle")
    refused("G38.2 Z-10 F50", "probing")
    refused("G12 X1", "not a code TiggyUGS knows")
    refused("M62 P1", "not a code TiggyUGS knows")
    refused("G1 X[1+2] F100", "cannot be read")
    refused("#1=5", "cannot be read")
    refused("G1 X1 U2 F100", "U2")
    refused("G1 X1 X2 F100", "twice")
    refused("G0 G1 X1 F100", "on one line")
    refused("G80\nX5", "no kind of move")
    refused("S70000", "spindle speed")
    p = planner()
    p.configure(steps_per_mm=[100, 100, 400, 0, 20, 20])
    refused("G0 A5", "axis A is not set up", p)


def t_taken_without_effect():
    a = run(planner(), "G17 G40 G49 G54 G80 G94 G97 G98\nM1\nM48\nN10 G0 X1\n%\n(a comment)\n; another\n")
    assert [x[1] for x in a] == ['move'], a


def t_check_leaves_the_planner_alone():
    p = planner(at=(1000, 0, 0, 0, 0, 0))
    lines = [parse_line(t, n + 1) for n, t in enumerate(
        ["G91", "G1 X5 F100", "G41 D2", "G20", "G81 Z1", "M30", "G43 H1"])]
    before = dict((k, (list(v) if isinstance(v, list) else v)) for k, v in p.__dict__.items())
    problems = p.check(lines)
    assert [i for i, _ in problems] == [2, 4], "what is after M30 is not read: %s" % problems
    assert p.__dict__ == before, "check() changed the planner"
    assert p.check([parse_line("G1 X5 F100", 1)]) == []


def t_older_controller_segments():
    p = planner()
    acts = run(p, "G1 X10 Y5 F600\nG0 X0 Y0 Z1\nG1 X0.004\nG1 X0.008\nG1 X0.012\n")
    segs = [p.old_segment(a[2], a[3], a[4]) for a in moves(acts)]
    s = segs[0]
    assert s['steps'] == [1000, 500, 0, 0, 0, 0] and s['flags'] == 0x02
    assert abs(s['duration_us'] - 1118034) < 5, "11.18 mm at 10 mm/s: %d" % s['duration_us']
    assert s['entry_speed_sqr'] == 0 and s['exit_speed_sqr'] == 0
    assert s['acceleration'] == 50000 * 100, s['acceleration']
    r = segs[1]
    assert r['flags'] == 0x03 and r['duration_us'] == 125000, "a rapid at the X axis's 80 mm/s: %s" % r
    # Z has 400 steps of the 1000: at X's 50000 it would be asked for 20000, and it has 40000
    assert r['acceleration'] == 50000 * 100
    # 0.4 of a step a move: no step is lost or made up over the three
    assert [x['steps'][0] if x else 0 for x in segs[2:]] == [0, 1, 0], segs[2:]
    p = planner()
    p.configure(acceleration=[50000, 50000, 4000, 10000, 10000, 10000])
    s = p.old_segment(moves(run(p, "G0 X10 Z1.25"))[0][2], None, True)
    assert s['acceleration'] == 8000 * 100, "held to what Z has: %d" % s['acceleration']
    p = planner()
    p.feed_override_pct = 50
    s = p.old_segment(moves(run(p, "G1 X10 F600"))[0][2], 600.0, False)
    assert abs(s['duration_us'] - 2000000) < 5, "feed override: %d" % s['duration_us']


TESTS = [(name[2:].replace("_", " "), fn) for name, fn in list(globals().items()) if name.startswith("t_")]


def main():
    only = sys.argv[2] if len(sys.argv) > 2 and sys.argv[1] == "-k" else ""
    failed = 0
    for name, fn in TESTS:
        if only and only not in name:
            continue
        try:
            fn()
            print("PASS  %s" % name)
        except AssertionError as exc:
            failed += 1
            print("FAIL  %s\n      %s" % (name, exc))
    print("\n%d failed" % failed if failed else "\nall passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
