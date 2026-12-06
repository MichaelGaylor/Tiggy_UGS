"""
TiggyUGS motion stream: timed segments to the controller, none lost.

The "WiFi Packet" connection sends motion in UDP packets, and a UDP packet
may be lost, doubled or overtaken on the way.  Protocol 1.2 deals with that
by numbering: the segments of a stream carry consecutive numbers, the
controller takes them strictly in order and says in every status report
which number it wants next.  This class keeps what the controller has not
yet acknowledged and sends it until it has:

  - each packet repeats the few segments before its new ones, so that one
    lost packet is made good by the next;
  - anything still unacknowledged after a moment goes out again in full;
  - no more is sent than the controller has room for, and no more is asked
    of the planner than keeps a third of a second of motion queued in the
    controller - enough to ride out a poor link, little enough for a feed
    override or a stop to be felt at once.

If the link fails altogether the controller is not left running: with no
more arriving it slows to a stop inside what it has, along the path.

Nothing here plans motion (core/trajectory.py) or uses Qt.
"""

import time
from collections import deque

from core.protocol import (
    MachineState, STATES, ALARMS,
    SEG_FLAG_TIMED, SEG_FLAG_SUBSTEP,
    STATUS_MOTION_ACTIVE, STREAM_UNDERRUN, STREAM_FLUSHING,
)

QUEUE_TARGET_MS = 300       # motion kept queued in the controller
QUEUE_TARGET_MAX_MS = 450   # ...raised towards this when the queue has run low on a poor link
WINDOW = 48                 # most segments on their way, unacknowledged, at once
REPEAT = 4                  # segments already sent that go along with new ones
HELD_MAX = 400              # most segments kept here waiting to be sent or acknowledged
STATUS_LOST_S = 3.0         # no status report for this long: the link is taken to be down
STALL_S = 5.0               # the controller takes nothing for this long without a reason
FLUSH_REPEAT_S = 0.05


class StreamError(RuntimeError):
    """The stream cannot go on: the controller stopped, or is not answering."""


class MotionStream:
    def __init__(self, connection, stop_requested=lambda: False):
        self.conn = connection
        self._stop_requested = stop_requested
        self.stream = 0
        self.status = None              # the latest status report (as wait_status() gives it)
        self._seen = 0
        self._segs = deque()            # segments not yet acknowledged, oldest first
        self._base = 0                  # number of the oldest of them (counted from the start of the stream)
        self._next = 0                  # number of the next to be sent for the first time
        self._unacked_us = 0
        self._t_progress = 0.0
        self._t_ack = 0.0
        self._t_foreign = 0.0
        self._tags = deque()            # (number, tag) of segments, to say which is being played
        self.playing = None             # tag of the segment the controller is playing
        self.target_us = QUEUE_TARGET_MS * 1000
        self.underruns = 0
        self._in_underrun = False
        self.resent = 0

    # ----------------------------------------------------------------- start

    def open(self, timeout=6.0):
        """Begin a new stream with the machine at rest.  Returns the controller's
        position (steps) and the status report it was read from."""
        end = time.monotonic() + timeout
        st = None
        # The machine has to stand still first, and not be in a fault
        while True:
            self._seen, st = self.conn.wait_status(self._seen, 0.2)
            if st is not None:
                if not st.get('has_stream'):
                    raise StreamError("the controller does not report a motion stream")
                state = st['state_id']
                if state in (MachineState.ALARM, MachineState.ESTOP):
                    raise StreamError(self._fault_text(st) + " - reset it first")
                if state == MachineState.IDLE and not (st['flags'] & STATUS_MOTION_ACTIVE) \
                        and not st['jog_mask'] and time.monotonic() - st['time'] < 1.0:
                    break
            if self._stop_requested():
                raise StreamError("stopped")
            if time.monotonic() > end:
                raise StreamError("the controller is not at rest (%s): the program was not started" % (
                    st['state'] if st else "no status report"))

        self.stream = (st['stream_id'] + 1) & 0xFF
        end = time.monotonic() + 3.0
        t_flush = 0.0
        while True:
            now = time.monotonic()
            if now - t_flush >= FLUSH_REPEAT_S:
                self.conn.stream_flush(self.stream, decelerate=False)
                t_flush = now
            self._seen, st = self.conn.wait_status(self._seen, FLUSH_REPEAT_S)
            if st['stream_id'] == self.stream and st['next_segment_id'] == 0 \
                    and not (st['stream_flags'] & STREAM_FLUSHING):
                break
            if now > end:
                raise StreamError("the controller did not start a new motion stream")
        self.status = st
        self._segs.clear()
        self._tags.clear()
        self._base = self._next = 0
        self._unacked_us = 0
        self._t_progress = self._t_ack = time.monotonic()
        self._in_underrun = False
        return list(st['position_steps']), st

    # ------------------------------------------------------------------ feed

    def push(self, steps, duration_us, flags=0, tag=None):
        """One more segment for the controller: steps in 1/256 step."""
        number = self._base + len(self._segs)
        self._segs.append({
            'steps': list(steps),
            'duration_us': int(duration_us),
            'segment_id': number & 0xFFFF,
            'flags': (flags | SEG_FLAG_TIMED | SEG_FLAG_SUBSTEP) & 0xFF,
        })
        self._unacked_us += int(duration_us)
        self._tags.append((number, tag))

    @property
    def ahead_us(self):
        """Motion the controller has not played yet: what it has queued and what is on its way."""
        queued = self.status['queued_ms'] * 1000 if self.status and self.status['stream_id'] == self.stream else 0
        return queued + self._unacked_us

    @property
    def wants_more(self):
        return self.ahead_us < self.target_us and len(self._segs) < HELD_MAX

    @property
    def holding(self):
        """The controller is in a feed hold."""
        return bool(self.status) and self.status['state_id'] == MachineState.HOLD

    def drained(self):
        """Everything pushed has been played and the machine stands still."""
        st = self.status
        return (not self._segs and st is not None and st['stream_id'] == self.stream
                and st['next_segment_id'] == (self._base & 0xFFFF)
                and st['state_id'] == MachineState.IDLE and st['queued_ms'] == 0
                and not (st['flags'] & STATUS_MOTION_ACTIVE))

    def service(self, wait=0.0):
        """Take in the controller's latest report and send what there is room for.
        Raises StreamError if the controller has stopped or is not answering."""
        seen, st = self.conn.wait_status(self._seen, wait)
        now = time.monotonic()
        if st is not None and seen != self._seen:
            self._seen = seen
            self._on_status(st, now)
        elif st is None or now - st['time'] > STATUS_LOST_S:
            raise StreamError("no status report from the controller for %d seconds: is the link down?"
                              % int(STATUS_LOST_S))
        self._send(now)
        return self.status

    def _on_status(self, st, now):
        if st['state_id'] in (MachineState.ALARM, MachineState.ESTOP):
            self.status = st
            raise StreamError(self._fault_text(st))
        if st['stream_id'] != self.stream:
            # (a report that was on its way while the stream was being started, perhaps)
            if not self._t_foreign:
                self._t_foreign = now
            elif now - self._t_foreign > 1.0:
                raise StreamError("another program has taken over the controller")
            return
        self._t_foreign = 0.0
        self.status = st

        # the number it wants next acknowledges everything before it
        acked = self._base + ((st['next_segment_id'] - self._base) & 0xFFFF)
        if acked != self._base and acked - self._base <= len(self._segs):
            while self._base != acked:
                self._unacked_us -= self._segs.popleft()['duration_us']
                self._base += 1
            if self._next < self._base:
                self._next = self._base
            self._t_progress = self._t_ack = now
        if not self._segs or st['state_id'] == MachineState.HOLD:
            self._t_ack = now

        # which segment is it playing?  (for the line shown as running)
        playing = self._base - ((self._base - st['current_segment_id']) & 0xFFFF)
        tags = self._tags
        while len(tags) > 1 and tags[1][0] <= playing:
            tags.popleft()
        if tags:
            self.playing = tags[0][1]

        underrun = bool(st['stream_flags'] & STREAM_UNDERRUN)
        if underrun and not self._in_underrun:
            # The queue ran low with more to come: the link is slower than it was allowed
            # for.  Keep more queued from now on.
            self.underruns += 1
            self.target_us = min(self.target_us + 50000, QUEUE_TARGET_MAX_MS * 1000)
        self._in_underrun = underrun

        if self._segs and st['state_id'] != MachineState.HOLD and st['buffer_available'] > 0 \
                and now - self._t_ack > STALL_S:
            raise StreamError("the controller is not taking the motion it is sent (%s)" % st['state'])

    def _send(self, now):
        st = self.status
        if st is None or st['stream_id'] != self.stream:
            return
        inflight = self._next - self._base
        if inflight == 0:
            self._t_progress = now
        elif now - self._t_progress >= max(0.08, 2.5 * self.conn.status_interval):
            # nothing acknowledged for too long: all of it again
            self.resent += inflight
            self._next = self._base
            inflight = 0
            self._t_progress = now
        end = self._base + len(self._segs)
        room = min(st['buffer_available'], WINDOW) - inflight
        packets = 0
        while self._next < end and room > 0 and packets < 16:
            back = min(REPEAT, self._next - self._base)
            fresh = min(8 - back, end - self._next, room)
            first = self._next - back - self._base
            self.conn.send_stream_segments(self.stream, [self._segs[first + i] for i in range(back + fresh)])
            self._next += fresh
            room -= fresh
            packets += 1

    # ------------------------------------------------------------------- end

    def close(self, decelerate=True, timeout=4.0):
        """Stop: the controller slows down along the path, drops what it had queued and is
        ready for a new stream.  Returns True when it has said so."""
        target = (self.stream + 1) & 0xFF
        end = time.monotonic() + timeout
        t_flush = 0.0
        while True:
            now = time.monotonic()
            if now - t_flush >= FLUSH_REPEAT_S:
                self.conn.stream_flush(target, decelerate=decelerate)
                t_flush = now
            self._seen, st = self.conn.wait_status(self._seen, FLUSH_REPEAT_S)
            if st is not None:
                self.status = st
                if st['state_id'] in (MachineState.ALARM, MachineState.ESTOP):
                    return True                             # stopped already, and for its own reasons
                if st['stream_id'] == target and not (st['stream_flags'] & STREAM_FLUSHING) \
                        and not (st['flags'] & STATUS_MOTION_ACTIVE):
                    self.stream = target
                    self._segs.clear()
                    self._unacked_us = 0
                    return True
            if now > end:
                return False

    @staticmethod
    def _fault_text(st):
        alarm = st.get('alarm_code', 0)
        what = ALARMS.get(alarm, "alarm %d" % alarm)
        return "the controller has stopped: %s (%s)" % (STATES.get(st['state_id'], st['state']), what)
