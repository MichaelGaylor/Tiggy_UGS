"""
TiggyUGS Motion Planner

Reads a G-code program for the "WiFi Packet" connection, a line at a time,
and says what the machine is to do for it: where to move and at what feed,
what to switch, how long to wait.

How fast the machine goes along the path is not decided here.  For a
controller with protocol 1.2 the moves go to core/trajectory.py, which plans
the speed across them; for an older controller each move becomes one segment
that the controller takes from rest to rest (old_segment()).

What a program may contain is listed at interpret().  A line this connection
cannot do as it is written is refused with the reason (ProgramError), and the
whole program is gone through for that before any of it is run (check()):
nothing in a program is left out in silence.
"""

import math
import re
import logging

from core.gcode_parser import GCodeLine

logger = logging.getLogger(__name__)

# Segment flag bits
FLAG_RAPID = 0x01
FLAG_LAST = 0x02
FLAG_PROBE = 0x04
FLAG_EXACT_STOP = 0x08

# Minimum segment duration
MIN_SEGMENT_DURATION_US = 500
# How far the chords of an arc may lie from it, in mm: for a planned stream...
ARC_TOLERANCE_MM = 0.002
# ...and for a controller that stops at the end of every chord
ARC_TOLERANCE_OLD_MM = 0.01
# Maximum number of chords in one arc (safety limit)
ARC_MAX_SEGMENTS = 20_000
# Inches to mm conversion factor
INCH_TO_MM = 25.4
# Positions go to the trajectory planner in 1/256 step
SUBSTEP = 256
UINT32_MAX = 0xFFFFFFFF

AXES = "XYZABC"
# The two axes of an arc's plane and the one along its axis, for G17, G18 and G19
_PLANES = {'G17': (0, 1, 2), 'G18': (2, 0, 1), 'G19': (1, 2, 0)}
_OFFSETS = "IJK"
# The words a line may have besides G and M
_WORDS = set("XYZABCIJKRFSPT")

_NUMBER = r'[-+]?(?:\d+\.?\d*|\.\d+)'
_WORD_RE = re.compile(r'([A-Z])\s*(' + _NUMBER + r')')
_LINE_RE = re.compile(r'^(?:\s*[A-Z]\s*' + _NUMBER + r')+\s*$')

# Codes that are known and are not done by this connection, with what they are
_NOT_DONE = {}
for _c in ('G41', 'G41.1', 'G42', 'G42.1'):
    _NOT_DONE[_c] = "cutter radius compensation"
for _c in ('G43', 'G43.1', 'G43.2'):
    _NOT_DONE[_c] = "tool length offset: TiggyUGS keeps no tool table, set Z zero with the tool that cuts"
for _c in ('G55', 'G56', 'G57', 'G58', 'G59', 'G59.1', 'G59.2', 'G59.3'):
    _NOT_DONE[_c] = "there is one work zero only, G54"
for _c in ('G73', 'G81', 'G82', 'G83', 'G84', 'G85', 'G86', 'G87', 'G88', 'G89'):
    _NOT_DONE[_c] = "drilling cycle"
for _c in ('G38.2', 'G38.3', 'G38.4', 'G38.5'):
    _NOT_DONE[_c] = "probing"
for _c in ('G33', 'G33.1', 'G76'):
    _NOT_DONE[_c] = "threading"
for _c in ('G28.1', 'G30', 'G30.1'):
    _NOT_DONE[_c] = "stored positions"
_NOT_DONE.update({
    'G10': "setting offsets from the program",
    'G92.3': "bringing back a G92 offset",
    'G95': "feed per revolution",
    'G96': "constant surface speed",
})
del _c


class ProgramError(ValueError):
    """A line of the program that cannot be run as it is written."""


def _code(letter, value):
    """G1, G38.2, M30: a code as it is named here, whatever way it was written (G01, G1.0)."""
    if value == int(value):
        return "%s%d" % (letter, int(value))
    return "%s%s" % (letter, ("%.2f" % value).rstrip('0'))


class MotionPlanner:
    """Reads G-code lines and says what the machine is to do for them.

    Before a program, begin_run() tells it where the machine stands; then
    interpret() takes the lines one after another.
    """

    def __init__(self):
        # The controller's settings, per axis (0=X, 1=Y, 2=Z, 3=A, 4=B, 5=C).
        # The sender sets them from what the controller holds before a program.
        self.steps_per_mm = [800.0, 800.0, 800.0, 800.0, 800.0, 800.0]
        self.max_rate = [20000, 20000, 20000, 20000, 20000, 20000]   # steps/sec
        self.acceleration = [5000, 5000, 5000, 5000, 5000, 5000]     # steps/sec^2

        self.feed_override_pct = 100    # used for a controller without the planned stream
        self.arc_tolerance = ARC_TOLERANCE_MM

        # Where the work zero is in the machine's coordinates, mm (the main
        # window's work offsets); G92 moves the program's zero on from there.
        self.work_offset = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._g92 = [0.0] * 6

        # Where the program is: in its own coordinates (mm, degrees) and, the
        # same place, in the controller's (1/256 step)
        self.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._machine = [0] * 6
        self._old_steps = [0] * 6       # whole steps, for a controller without the stream

        self.spindle_speed = 0.0        # S word
        self.spindle_dir = 0            # 0=off, 1=CW, 2=CCW
        self.coolant_state = 0          # bit 0 = flood (M8), bit 1 = mist (M7)
        self.tool = 0

        # Segment counter
        self.segment_id = 0
        self._modes_reset()

    def _modes_reset(self):
        """The state a program starts in."""
        self.motion_mode = 'G0'         # G0, G1, G2, G3 or G80 (none)
        self.plane = 'G17'
        self.absolute_mode = True       # G90 / G91
        self.arc_absolute = False       # G90.1 / G91.1
        self.metric = True              # G21 / G20
        self.inverse_time = False       # G93 / G94
        self.exact_stop = False         # G61 / G64
        self.feed_rate = None           # F as it was written, and whether in inches
        self._feed_inch = False
        self._g92 = [0.0] * 6

    def reset(self):
        """Reset planner to initial state."""
        self._modes_reset()
        self.position = [0.0] * 6
        self._machine = [0] * 6
        self._old_steps = [0] * 6
        self.spindle_speed = 0.0
        self.spindle_dir = 0
        self.coolant_state = 0
        self.tool = 0
        self.work_offset = [0.0] * 6
        self.segment_id = 0

    def configure(self, steps_per_mm=None, max_rate=None, acceleration=None):
        """Update machine configuration parameters."""
        if steps_per_mm is not None:
            for i, v in enumerate(steps_per_mm[:6]):
                self.steps_per_mm[i] = float(v)
        if max_rate is not None:
            for i, v in enumerate(max_rate[:6]):
                self.max_rate[i] = int(v)
        if acceleration is not None:
            for i, v in enumerate(acceleration[:6]):
                self.acceleration[i] = int(v)

    # ------------------------------------------------------------------
    # Where the machine is
    # ------------------------------------------------------------------

    def begin_run(self, machine_steps, spindle=0, coolant=0):
        """Before a program: where the machine stands (the controller's
        position, steps) and what is switched on."""
        self._modes_reset()
        self.spindle_dir = int(spindle)
        self.coolant_state = int(coolant)
        self.resync(machine_steps)

    def resync(self, machine_steps):
        """The machine stands at machine_steps: carry on from there.  (After a
        pause in which it may have been jogged, or its zero set anew.)"""
        self._machine = [int(s) * SUBSTEP for s in machine_steps]
        self._old_steps = [int(s) for s in machine_steps]
        for i in range(6):
            spm = self.steps_per_mm[i]
            mm = machine_steps[i] / spm if spm > 0 else 0.0
            self.position[i] = mm - self.work_offset[i] - self._g92[i]

    @property
    def machine_position(self):
        """Where the program is, in the controller's terms: 1/256 step."""
        return list(self._machine)

    def _to_machine(self, work):
        out = []
        for i in range(6):
            spm = self.steps_per_mm[i]
            if spm > 0:
                out.append(int(round((work[i] + self.work_offset[i] + self._g92[i]) * spm * SUBSTEP)))
            else:
                out.append(self._machine[i])
        return out

    # ------------------------------------------------------------------
    # Reading the program
    # ------------------------------------------------------------------

    def check(self, lines, limit=12):
        """Go through a whole program without running it.  Returns what in it
        cannot be done: [(index of the line, reason), ...] - empty if it can
        all be run.  The planner is left as it was."""
        saved = {k: (list(v) if isinstance(v, list) else v) for k, v in self.__dict__.items()}
        problems = []
        try:
            for idx, line in enumerate(lines):
                try:
                    actions = self.interpret(line, dry=True)
                except ProgramError as exc:
                    problems.append((idx, str(exc)))
                    if len(problems) >= limit:
                        break
                    continue
                if actions and actions[-1][0] == 'end':
                    break
        finally:
            self.__dict__.update(saved)
        return problems

    def interpret(self, gcode_line: GCodeLine, dry=False) -> list:
        """What one line of the program asks for, in the order it is to be done:

            ('io', spindle, rpm, coolant)       switch these, with the machine at rest
            ('dwell', seconds)                  stand still for so long
            ('move', target, feed, rapid, exact)
                                                a straight move to target (six positions in
                                                1/256 step, the controller's own), at feed mm/min
                                                along X, Y and Z (degrees/min for a move of the
                                                rotary axes alone; None for a rapid), coming to
                                                rest at its end if exact
            ('pause', text)                     wait for the operator, at rest
            ('end',)                            the program ends here

        Understood: G0 G1 G2 G3 (arcs by I J K or R, in the plane of G17 G18 G19,
        with G90.1/G91.1), G4 P, G9, G20 G21, G28, G53, G61 G64, G80, G90 G91,
        G92 G92.1, G93 G94; M0 M2 M30, M3 M4 M5, M6, M7 M8 M9; F, S, T.  Taken
        without effect: G40 G49 G54 G97 G98 G99, M1 M48 M49.  Anything else
        raises ProgramError.  With dry, nothing is given for the moves (check()).
        """
        text = gcode_line.cleaned
        if not text:
            return []
        if not _LINE_RE.match(text):
            raise ProgramError("cannot be read here: %s" % text)

        gs, ms, w = [], [], {}
        stray = None
        for letter, value in _WORD_RE.findall(text):
            if letter == 'N':
                continue
            v = float(value)
            if letter == 'G':
                gs.append(_code('G', v))
            elif letter == 'M':
                ms.append(_code('M', v))
            elif letter not in _WORDS:
                # (said after the codes of the line: G43 H1 is refused for its G43)
                stray = stray or letter + value
            elif letter in w:
                raise ProgramError("%s is given twice" % letter)
            else:
                w[letter] = v

        motion = None           # G0 G1 G2 G3 G80 on this line
        once = None             # G4 G28 G92 G92.1 on this line
        g53 = False
        exact_once = False
        for code in gs:
            if code in ('G0', 'G1', 'G2', 'G3', 'G80'):
                if motion is not None and motion != code:
                    raise ProgramError("%s and %s on one line" % (motion, code))
                motion = code
            elif code in ('G4', 'G28', 'G92', 'G92.1', 'G92.2'):
                if once is not None and once != code:
                    raise ProgramError("%s and %s on one line" % (once, code))
                once = code
            elif code == 'G53':
                g53 = True
            elif code == 'G9':
                exact_once = True
            elif code in _PLANES:
                self.plane = code
            elif code == 'G20':
                self.metric = False
            elif code == 'G21':
                self.metric = True
            elif code == 'G90':
                self.absolute_mode = True
            elif code == 'G91':
                self.absolute_mode = False
            elif code == 'G90.1':
                self.arc_absolute = True
            elif code == 'G91.1':
                self.arc_absolute = False
            elif code == 'G93':
                self.inverse_time = True
            elif code == 'G94':
                self.inverse_time = False
            elif code in ('G61', 'G61.1'):
                self.exact_stop = True
            elif code == 'G64':
                self.exact_stop = False
            elif code in ('G40', 'G49', 'G54', 'G97', 'G98', 'G99'):
                pass
            elif code in _NOT_DONE:
                raise ProgramError("%s (%s) is not done by the WiFi Packet connection" % (code, _NOT_DONE[code]))
            else:
                raise ProgramError("%s is not a code TiggyUGS knows" % code)

        spindle = None
        coolant = []
        stop = None
        tool_change = False
        for code in ms:
            if code in ('M3', 'M4', 'M5'):
                if spindle is not None and spindle != code:
                    raise ProgramError("%s and %s on one line" % (spindle, code))
                spindle = code
            elif code in ('M7', 'M8', 'M9'):
                coolant.append(code)
            elif code in ('M0', 'M2', 'M30'):
                stop = code
            elif code == 'M6':
                tool_change = True
            elif code in ('M1', 'M48', 'M49'):
                pass
            else:
                raise ProgramError("%s is not a code TiggyUGS knows" % code)
        if stray is not None:
            raise ProgramError("the word %s is not understood here" % stray)

        out = []
        unit = 1.0 if self.metric else INCH_TO_MM
        axis_words = any(a in w for a in AXES)

        # Feed, speed, tool
        if 'F' in w and not self.inverse_time:
            self.feed_rate = w['F']
            self._feed_inch = not self.metric
        speed_changed = False
        if 'S' in w:
            if not 0 <= w['S'] <= 65535:
                raise ProgramError("a spindle speed of %g (0 to 65535 can be sent)" % w['S'])
            speed_changed = w['S'] != self.spindle_speed
            self.spindle_speed = w['S']
        if 'T' in w:
            self.tool = int(w['T'])
        if tool_change:
            if axis_words:
                raise ProgramError("M6 with a move on the same line: give the tool change a line of its own")
            out.append(('pause', "Tool change (M6): tool %d" % self.tool))

        # Spindle and coolant
        switch = False
        if spindle is not None:
            self.spindle_dir = {'M3': 1, 'M4': 2, 'M5': 0}[spindle]
            switch = True
        elif speed_changed and self.spindle_dir:
            switch = True
        for code in coolant:
            if code == 'M7':
                self.coolant_state |= 2
            elif code == 'M8':
                self.coolant_state |= 1
            else:
                self.coolant_state = 0
            switch = True
        if switch:
            out.append(('io', self.spindle_dir, int(round(self.spindle_speed)), self.coolant_state))

        if motion is not None:
            self.motion_mode = motion

        if once == 'G4':
            if axis_words:
                raise ProgramError("G4 with an axis word: the time goes in a P word, in seconds")
            if 'P' not in w or w['P'] < 0:
                raise ProgramError("G4 needs the time in a P word, in seconds")
            out.append(('dwell', w['P']))
        elif once == 'G92':
            if motion is not None:
                raise ProgramError("G92 and %s on one line" % motion)
            if not axis_words:
                raise ProgramError("G92 with no axis")
            for i, a in enumerate(AXES):
                if a in w:
                    v = w[a] * (unit if i < 3 else 1.0)
                    self._g92[i] += self.position[i] - v
                    self.position[i] = v
        elif once in ('G92.1', 'G92.2'):
            for i in range(6):
                self.position[i] += self._g92[i]
                self._g92[i] = 0.0
        elif once == 'G28':
            # To the machine's zero, by way of the point named: the axes named, or all of them
            if motion is not None:
                raise ProgramError("G28 and %s on one line" % motion)
            if axis_words:
                self._move(out, self._target(w, False, unit), None, True, False, dry)
            home = list(self.position)
            for i, a in enumerate(AXES):
                if a in w or not axis_words:
                    home[i] = -(self.work_offset[i] + self._g92[i])
            self._move(out, home, None, True, True, dry)
        else:
            mode = self.motion_mode
            arc = mode in ('G2', 'G3')
            if axis_words or (arc and any(c in w for c in "IJKR")):
                if mode == 'G80':
                    raise ProgramError("axis words, and no kind of move in force (after G80)")
                exact = self.exact_stop or exact_once
                target = self._target(w, g53, unit)
                if mode == 'G0':
                    self._move(out, target, None, True, exact, dry)
                elif mode == 'G1':
                    self._move(out, target, self._feed_for(self.position, target, w), False, exact, dry)
                else:
                    if g53:
                        raise ProgramError("G53 goes with G0 and G1 only")
                    self._arc(out, target, w, mode == 'G2', exact, unit, dry)

        # Stops
        if stop == 'M0':
            out.append(('pause', "Program stop (M0)"))
        elif stop is not None:
            self.spindle_dir = 0
            self.coolant_state = 0
            out.append(('io', 0, int(round(self.spindle_speed)), 0))
            out.append(('end',))
        return out

    def _target(self, w, g53, unit):
        """Where the axis words of a line lead, in the program's coordinates."""
        target = list(self.position)
        for i, a in enumerate(AXES):
            if a in w:
                v = w[a] * (unit if i < 3 else 1.0)         # (the rotary axes are in degrees)
                if g53:
                    target[i] = v - self.work_offset[i] - self._g92[i]
                elif self.absolute_mode:
                    target[i] = v
                else:
                    target[i] += v
        return target

    def _feed_for(self, start, end, w, length=None):
        """Feed for a move, mm/min along X, Y and Z - or degrees/min, for a
        move of the rotary axes alone.  length: of an arc, along it."""
        if length is None:
            length = math.sqrt(sum((end[i] - start[i]) ** 2 for i in range(3)))
        rotary_only = length < 1e-9
        if self.inverse_time:
            if w.get('F', 0.0) <= 0:
                raise ProgramError("in G93 every feed move needs an F word of its own")
            if rotary_only:
                length = math.sqrt(sum((end[i] - start[i]) ** 2 for i in range(3, 6)))
            return length * w['F']
        if self.feed_rate is None or self.feed_rate <= 0:
            raise ProgramError("a feed move, and no feed rate (F) has been given")
        return self.feed_rate * (INCH_TO_MM if self._feed_inch and not rotary_only else 1.0)

    def _move(self, out, work, feed, rapid, exact, dry):
        """A straight move to work (the program's coordinates)."""
        target = self._to_machine(work)
        for i in range(6):
            if target[i] != self._machine[i] or abs(work[i] - self.position[i]) > 1e-9:
                if self.steps_per_mm[i] <= 0 or self.max_rate[i] <= 0 or self.acceleration[i] <= 0:
                    raise ProgramError("axis %s is not set up in the controller (steps per mm, maximum "
                                       "rate, acceleration)" % AXES[i])
        self.position = list(work)
        if target != self._machine:
            self._machine = target
            if not dry:
                out.append(('move', target, feed, rapid, exact))

    def _arc(self, out, target, w, clockwise, exact, unit, dry):
        """G2/G3 to target: cut into chords that stay within the arc tolerance.
        The arc lies in the plane in force; the third axis (and A, B, C) move
        evenly along with it."""
        a0, a1, al = _PLANES[self.plane]
        start = self.position
        x = target[a0] - start[a0]
        y = target[a1] - start[a1]
        if 'R' in w:
            if _OFFSETS[a0] in w or _OFFSETS[a1] in w:
                raise ProgramError("an arc with both a radius (R) and a centre")
            r = w['R'] * unit
            d = math.hypot(x, y)
            if d < 1e-7:
                raise ProgramError("an arc given by its radius (R) cannot end where it starts")
            h_sq = 4.0 * r * r - d * d
            if h_sq < 0.0:
                if 0.5 * d - abs(r) > 0.005:
                    raise ProgramError("the radius R%g is too small to reach the end of the arc" % w['R'])
                h_sq = 0.0
            # (the centre lies to the right of the way from start to end for a clockwise
            # arc of up to half a turn, to the left for a counter-clockwise one)
            h = -math.sqrt(h_sq) / d
            if not clockwise:
                h = -h
            if r < 0:                                       # (a negative R: the long way round)
                h = -h
            off0 = 0.5 * (x - y * h)
            off1 = 0.5 * (y + x * h)
        else:
            l0, l1 = _OFFSETS[a0], _OFFSETS[a1]
            if l0 not in w and l1 not in w:
                raise ProgramError("an arc with neither a centre (%s, %s) nor a radius (R)" % (l0, l1))
            if self.arc_absolute:
                if l0 not in w or l1 not in w:
                    raise ProgramError("in G90.1 an arc needs both %s and %s" % (l0, l1))
                off0 = w[l0] * unit - start[a0]
                off1 = w[l1] * unit - start[a1]
            else:
                off0 = w.get(l0, 0.0) * unit
                off1 = w.get(l1, 0.0) * unit
        radius = math.hypot(off0, off1)
        if radius < 1e-7:
            raise ProgramError("an arc of no radius")
        # From the centre: to the start (r0, r1) and to the end (t0, t1)
        r0, r1 = -off0, -off1
        t0, t1 = x - off0, y - off1
        error = abs(math.hypot(t0, t1) - radius)
        if error > 0.005 and (error > 0.5 or error > 0.001 * radius):
            raise ProgramError("the end of the arc is not on its circle (%.3f mm off)" % error)
        angle = math.atan2(r0 * t1 - r1 * t0, r0 * t0 + r1 * t1)
        if clockwise:
            if angle >= -5e-7:
                angle -= 2.0 * math.pi
        elif angle <= 5e-7:
            angle += 2.0 * math.pi

        feed = self._feed_for(start, target, w, length=math.hypot(radius * angle, target[al] - start[al]))
        if dry:
            self._move(out, target, feed, False, exact, True)
            return
        tolerance = self.arc_tolerance
        theta = 2.0 * math.acos(max(1.0 - tolerance / radius, 0.0))
        chords = max(1, min(int(math.ceil(abs(angle) / theta)), ARC_MAX_SEGMENTS))
        c0 = start[a0] + off0
        c1 = start[a1] + off1
        first = math.atan2(r1, r0)
        begin = list(start)
        others = [i for i in range(6) if i != a0 and i != a1]
        for k in range(1, chords):
            f = k / chords
            a = first + angle * f
            point = [0.0] * 6
            point[a0] = c0 + radius * math.cos(a)
            point[a1] = c1 + radius * math.sin(a)
            for i in others:
                point[i] = begin[i] + (target[i] - begin[i]) * f
            self._move(out, point, feed, False, False, False)
        self._move(out, target, feed, False, exact, False)

    # ------------------------------------------------------------------
    # A controller older than protocol 1.2
    # ------------------------------------------------------------------

    def old_segment(self, target, feed, rapid):
        """A move (as interpret() gives it) as one motion segment of the older
        kind: so many steps in so long, which the controller itself takes from
        rest up to speed and back to rest.  None for a move of less than a step.

        Its steps are counted from the whole-step position the moves before it
        add up to, so that a long program ends exactly where it says.
        """
        steps = [((target[i] + SUBSTEP // 2) >> 8) - self._old_steps[i] for i in range(6)]
        if not any(steps):
            return None
        for i in range(6):
            self._old_steps[i] += steps[i]

        d = [steps[i] / self.steps_per_mm[i] if steps[i] else 0.0 for i in range(6)]
        dist = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
        if dist < 1e-9:
            dist = math.sqrt(d[3] * d[3] + d[4] * d[4] + d[5] * d[5])
        # (no axis faster than its maximum rate)
        seconds = max(abs(steps[i]) / self.max_rate[i] for i in range(6) if steps[i])
        if not rapid and feed is not None:
            mm_per_s = max(feed * self.feed_override_pct / 100.0, 0.001) / 60.0
            seconds = max(seconds, dist / mm_per_s)
        duration_us = max(MIN_SEGMENT_DURATION_US, int(round(seconds * 1_000_000)))

        # The controller speeds the axis with the most steps up at the figure it
        # is sent, and the others in proportion: so the most that asks no axis
        # for more than its own acceleration.
        most = max(abs(s) for s in steps)
        accel = min(self.acceleration[i] * most / abs(steps[i]) for i in range(6) if steps[i])

        self.segment_id = (self.segment_id + 1) & 0xFFFF
        return {
            'steps': steps,
            'duration_us': min(duration_us, UINT32_MAX),
            'entry_speed_sqr': 0,
            'exit_speed_sqr': 0,
            'acceleration': max(1, min(int(accel * 100), UINT32_MAX)),
            'segment_id': self.segment_id,
            'flags': FLAG_LAST | (FLAG_RAPID if rapid else 0),
        }
