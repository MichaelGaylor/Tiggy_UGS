"""
TiggyUGS G-Code Sender

Streaming engine that sends G-code to a CNC controller via any
connection backend (serial/GRBL, WiFi packets, etc.).
"""

import logging
import time
from enum import Enum

from PyQt6.QtCore import QObject, QThread, pyqtSignal, QMutex, QMutexLocker, QWaitCondition

from core.gcode_parser import GCodeFile, GCodeLine
from core.planner import ProgramError, ARC_TOLERANCE_MM, ARC_TOLERANCE_OLD_MM, SUBSTEP
from core.protocol import MachineState, STATUS_MOTION_ACTIVE
from core.stream import MotionStream, StreamError
from core.trajectory import Trajectory, PlanError

logger = logging.getLogger(__name__)


class SenderState(str, Enum):
    IDLE = 'idle'
    RUNNING = 'running'
    PAUSED = 'paused'
    STOPPING = 'stopping'


# GRBL RX buffer size in bytes (standard is 128, some builds use 256)
GRBL_RX_BUFFER_SIZE = 128
# Safety margin to leave in the GRBL buffer
GRBL_RX_BUFFER_MARGIN = 8
# Maximum time to wait for an 'ok' from GRBL before timing out (seconds)
GRBL_OK_TIMEOUT = 30.0
# WiFi buffer fill threshold (percentage) at which we pause sending.
# Keep this high (95%) to avoid motion stalls - the ESP32 has a 127 slot
# ring buffer and we want to keep it nearly full for smooth motion.
WIFI_BUFFER_HIGH_WATER = 95
# WiFi buffer fill threshold (percentage) at which we resume sending
WIFI_BUFFER_LOW_WATER = 50


class _SenderWorker(QObject):
    """Worker that runs in a background thread to send G-code lines.

    Supports three ways of sending:
      - GRBL character-counting protocol (for serial connections)
      - WiFi packets as a planned stream: the speed is planned here, across
        the moves of the program, and sent as timed segments (protocol 1.2)
      - WiFi packets the older way, a move at a time, for a controller whose
        firmware does not take the stream
    """

    progress_updated = pyqtSignal(int, int)
    line_sent = pyqtSignal(int, str)
    completed = pyqtSignal()
    error_occurred = pyqtSignal(str)
    io_changed = pyqtSignal(int, int, int)  # spindle_state, spindle_rpm, coolant_state
    message = pyqtSignal(str)               # something for the operator to read
    program_paused = pyqtSignal(str)        # the program itself asked for a pause (M0, M6)

    def __init__(self, connection, gcode_file: GCodeFile, start_line: int,
                 feed_override_func, planner=None, work_offset_func=None):
        super().__init__()
        self.connection = connection
        self.gcode_file = gcode_file
        self.start_line = start_line
        self._feed_override_func = feed_override_func
        self._work_offset_func = work_offset_func
        self.planner = planner

        self._mutex = QMutex()
        self._pause_condition = QWaitCondition()
        self._paused = False
        self._stop_requested = False
        self._reading = 0           # index of the line being read (for error messages)
        self._t_sent = 0.0          # when motion was last sent the older way

    def request_pause(self):
        with QMutexLocker(self._mutex):
            self._paused = True
        # Send feed hold to the controller if it supports it
        try:
            if hasattr(self.connection, 'send_realtime'):
                self.connection.send_realtime('!')
        except Exception:
            pass

    def request_resume(self):
        with QMutexLocker(self._mutex):
            self._paused = False
            self._pause_condition.wakeAll()
        # Send cycle start to the controller if it supports it
        try:
            if hasattr(self.connection, 'send_realtime'):
                self.connection.send_realtime('~')
        except Exception:
            pass

    def request_stop(self):
        with QMutexLocker(self._mutex):
            self._stop_requested = True
            self._paused = False
            self._pause_condition.wakeAll()

    def _is_paused(self) -> bool:
        with QMutexLocker(self._mutex):
            return self._paused

    def _is_stop_requested(self) -> bool:
        with QMutexLocker(self._mutex):
            return self._stop_requested

    def _wait_if_paused(self):
        """Block until un-paused or stop requested."""
        self._mutex.lock()
        while self._paused and not self._stop_requested:
            self._pause_condition.wait(self._mutex)
        self._mutex.unlock()

    def _pause_by_program(self, text: str):
        """The program asks for a pause (M0, M6): as if Pause had been pressed."""
        with QMutexLocker(self._mutex):
            self._paused = True
        self.program_paused.emit(text)

    def run(self):
        """Main sending loop. Called when the worker thread starts."""
        try:
            self._send_loop()
        except Exception as exc:
            logger.exception("Sender worker error")
            self.error_occurred.emit(str(exc))

    def _send_loop(self):
        """Iterate through G-code lines and send them."""
        lines = self.gcode_file.lines
        total = len(lines)
        use_wifi = self.planner is not None and hasattr(self.connection, 'send_segment')

        if not use_wifi:
            self._send_loop_grbl(lines, total)
        elif getattr(self.connection, 'supports_streams', False):
            self._send_loop_stream(lines, total)
        else:
            self._send_loop_wifi(lines, total)

    # ------------------------------------------------------------------
    # GRBL character-counting protocol
    # ------------------------------------------------------------------

    def _send_loop_grbl(self, lines: list, total: int):
        """Send using GRBL character-counting streaming protocol.

        We track how many bytes are sitting in GRBL's RX buffer.  We can
        keep sending as long as the next line fits.  Each 'ok' response
        frees up the bytes from the oldest pending line.
        """
        pending_lengths = []  # lengths of lines waiting for 'ok'
        buffer_fill = 0
        max_fill = GRBL_RX_BUFFER_SIZE - GRBL_RX_BUFFER_MARGIN

        for idx in range(self.start_line, total):
            if self._is_stop_requested():
                break
            self._wait_if_paused()
            if self._is_stop_requested():
                break

            line: GCodeLine = lines[idx]

            # Skip empty and pure comment lines
            if line.is_empty or line.is_comment:
                self.progress_updated.emit(idx + 1, total)
                continue

            send_text = line.cleaned
            if not send_text:
                self.progress_updated.emit(idx + 1, total)
                continue

            # Apply feed override to F-words
            override = self._feed_override_func()
            if override != 100 and 'F' in line.params:
                send_text = self._apply_feed_override(send_text, line.params['F'], override)

            # The line as sent over serial includes the newline character
            line_bytes = len(send_text) + 1  # +1 for \n

            # Wait until there is room in the buffer
            while buffer_fill + line_bytes > max_fill:
                if self._is_stop_requested():
                    return
                # Read responses to free buffer space
                ok_count = self._drain_ok_responses(timeout=GRBL_OK_TIMEOUT)
                if ok_count == 0:
                    # Timeout waiting for ok
                    self.error_occurred.emit(
                        f"Timeout waiting for controller response at line {idx + 1}")
                    return
                for _ in range(ok_count):
                    if pending_lengths:
                        freed = pending_lengths.pop(0)
                        buffer_fill -= freed

            # Send the line
            try:
                self.connection.send_line(send_text)
            except Exception as exc:
                self.error_occurred.emit(f"Send error at line {idx + 1}: {exc}")
                return

            pending_lengths.append(line_bytes)
            buffer_fill += line_bytes

            self.line_sent.emit(idx + 1, send_text)
            self.progress_updated.emit(idx + 1, total)

        # Drain remaining ok responses
        timeout_end = time.monotonic() + GRBL_OK_TIMEOUT
        while pending_lengths and time.monotonic() < timeout_end:
            ok_count = self._drain_ok_responses(timeout=1.0)
            for _ in range(ok_count):
                if pending_lengths:
                    pending_lengths.pop(0)

        if not self._is_stop_requested():
            self.completed.emit()

    def _drain_ok_responses(self, timeout: float = 1.0) -> int:
        """Read responses from the controller, counting 'ok' replies.

        Also watches for 'error:' responses and 'ALARM' states.
        Returns the number of 'ok' responses received.
        """
        ok_count = 0
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            try:
                if hasattr(self.connection, 'read_line'):
                    resp = self.connection.read_line(timeout=min(0.1, deadline - time.monotonic()))
                else:
                    break
            except Exception:
                break

            if resp is None:
                continue

            resp = resp.strip()
            if not resp:
                continue

            if resp.lower() == 'ok':
                ok_count += 1
                break  # got at least one, return quickly
            elif resp.lower().startswith('error'):
                logger.warning("Controller error: %s", resp)
                ok_count += 1  # error still frees a buffer slot in GRBL
                break
            elif 'alarm' in resp.lower():
                self.error_occurred.emit(f"ALARM: {resp}")
                self.request_stop()
                return ok_count
            # Other messages (status reports, etc.) are ignored here

        return ok_count

    # ------------------------------------------------------------------
    # WiFi packet protocol: what both ways of sending begin with
    # ------------------------------------------------------------------

    def _wifi_prepare(self) -> bool:
        """Give the planner the machine as the controller has it set up."""
        conn, planner = self.connection, self.planner
        if getattr(conn, 'settings_read', True) is False:
            self.error_occurred.emit(
                "The program was not started: the machine's settings (steps per mm, maximum "
                "rates, accelerations) could not be read from the controller. Disconnect and "
                "connect again.")
            return False
        if hasattr(conn, 'max_rate') and hasattr(conn, 'acceleration'):
            planner.configure(steps_per_mm=conn.steps_per_mm, max_rate=conn.max_rate,
                              acceleration=conn.acceleration)
        self._take_work_offset()
        return True

    def _take_work_offset(self):
        """Where the operator has set the work zero (it may be set anew in a pause)."""
        if self._work_offset_func is not None:
            self.planner.work_offset = [float(v) for v in self._work_offset_func()][:6]

    def _check_program(self, lines: list) -> bool:
        """Nothing is run of a program that has something in it this connection cannot do."""
        if len(lines) > 50000:
            self.message.emit("Reading the program through before it is run (%d lines)..." % len(lines))
        problems = self.planner.check(lines)
        if not problems:
            return True
        text = "\n".join("  line %d: %s" % (lines[i].line_number or i + 1, why) for i, why in problems)
        self.error_occurred.emit(
            "The program was not started. The WiFi Packet connection cannot run it as it is written:\n"
            + text)
        return False

    def _skip_to_start(self, lines: list, machine_steps):
        """A program started part of the way down: what the lines above set (units,
        feed, G90/G91...) is taken from them, without their moves being made."""
        if self.start_line <= 0:
            return
        for line in lines[:self.start_line]:
            try:
                self.planner.interpret(line, dry=True)
            except ProgramError:
                pass
        self.planner.resync(machine_steps)

    # ------------------------------------------------------------------
    # WiFi packet protocol: the planned stream (protocol 1.2)
    # ------------------------------------------------------------------

    def _send_loop_stream(self, lines: list, total: int):
        """Run the program as a planned stream.

        The planner reads the program; the trajectory planner turns its moves
        into short timed slices whose speed runs on from one move into the
        next; the stream sends them so that none is lost and keeps a third of
        a second of them queued in the controller.  Spindle and coolant are
        switched, and dwells and pauses kept, at the place in the path where
        the program has them.
        """
        link = MotionStream(self.connection, self._is_stop_requested)
        try:
            self._run_stream(link, lines, total)
        except StreamError as exc:
            self._quiet_close(link, 0.5)
            if not self._is_stop_requested():
                self.error_occurred.emit("Program stopped: %s" % exc)
        except (ProgramError, PlanError) as exc:
            self._quiet_close(link, 3.0)
            self.error_occurred.emit("Program stopped at line %d: %s" % (self._reading + 1, exc))

    @staticmethod
    def _quiet_close(link, timeout):
        try:
            link.close(timeout=timeout)
        except Exception:
            pass

    def _run_stream(self, link, lines: list, total: int):
        conn, planner = self.connection, self.planner
        if not self._wifi_prepare():
            return
        position, st = link.open()
        planner.arc_tolerance = ARC_TOLERANCE_MM
        planner.begin_run(position, st['spindle_state'], st['coolant_state'])
        if not self._check_program(lines):
            return
        self._skip_to_start(lines, position)
        traj = Trajectory(planner.steps_per_mm, planner.max_rate, planner.acceleration,
                          planner.machine_position)

        idx = self.start_line
        ended = False               # the program has been read to its end
        pending = None              # to be done with the machine at rest: ('io', ...) or ('pause', text)
        program_pause = False       # paused by the program itself, at rest
        io_tries = 0
        t_io = t_cmd = t_shown = 0.0
        shown = None

        while True:
            if self._is_stop_requested():
                link.close()
                return

            if program_pause:
                # The machine stands and nothing is queued.  It may be jogged meanwhile
                # and its zero set anew (a tool change): Run goes on from where it stands.
                if self._is_paused():
                    time.sleep(0.05)
                    continue
                position, st = link.open()
                self._take_work_offset()
                planner.resync(position)
                traj.restart(planner.machine_position)
                program_pause = False
                pending = None
                continue

            st = link.service(0.02)
            now = time.monotonic()
            paused = self._is_paused()

            # Pause and Run: feed hold and resume, said again until the controller shows it
            if paused:
                if st['state_id'] == MachineState.RUN and now - t_cmd >= 0.1:
                    conn.feed_hold()
                    t_cmd = now
            elif link.holding and now - t_cmd >= 0.1:
                conn.feed_resume()
                t_cmd = now

            # What the program wants done with the machine at rest
            if pending is not None and not paused and link.drained():
                if pending[0] == 'io':
                    _kind, spindle, rpm, coolant = pending
                    if io_tries and st['spindle_state'] == spindle and st['coolant_state'] == coolant:
                        self.io_changed.emit(spindle, rpm, coolant)
                        pending = None
                    elif now - t_io >= 0.15:
                        if io_tries >= 20:
                            raise StreamError("the controller did not switch the spindle and coolant "
                                              "as the program asked")
                        conn.set_io(spindle_state=spindle, spindle_rpm=rpm, coolant_state=coolant)
                        if not io_tries:
                            # (twice: the speed asked for is not in the status report to be checked)
                            conn.set_io(spindle_state=spindle, spindle_rpm=rpm, coolant_state=coolant)
                        io_tries += 1
                        t_io = now
                else:
                    program_pause = True
                    self._pause_by_program(pending[1])
                    continue

            # More of the program, as the controller has room for it
            if pending is None and not paused:
                traj.set_feed_scale(self._feed_override_func() / 100.0)
                limit = now + 0.010
                while link.wants_more:
                    item = traj.next()
                    if item is None:
                        if ended:
                            break
                        if idx >= total:
                            traj.finish()
                            ended = True
                            continue
                        self._reading = idx
                        idx += 1
                        for action in planner.interpret(lines[idx - 1]):
                            kind = action[0]
                            if kind == 'move':
                                traj.add_move(action[1], action[2], action[3], idx - 1, action[4])
                            elif kind == 'dwell':
                                traj.add_dwell(action[1], idx - 1)
                            elif kind == 'end':
                                traj.finish()
                                ended = True
                            else:
                                traj.add_mark(action)
                        if time.monotonic() > limit:
                            break
                    elif item[0] == 'slice':
                        link.push(item[1], item[2], item[3], item[4])
                    else:
                        pending = item[1]
                        io_tries = 0
                        break
                st = link.service(0.0)

            # The line the machine is on
            tag = link.playing
            if tag is not None and tag != shown and now - t_shown >= 0.25:
                shown = tag
                t_shown = now
                self.progress_updated.emit(tag + 1, total)
                if lines[tag].cleaned:
                    self.line_sent.emit(tag + 1, lines[tag].cleaned)

            if ended and pending is None and traj.idle and link.drained():
                self.progress_updated.emit(total, total)
                if link.underruns:
                    self.message.emit(
                        "The controller ran short of motion %d time%s in this program (a slow link, "
                        "or a busy PC): the machine slowed down along the path and went on. Nothing "
                        "was lost." % (link.underruns, "" if link.underruns == 1 else "s"))
                want = [(p + SUBSTEP // 2) >> 8 for p in traj.position]
                got = list(link.status['position_steps'])
                if got != want:
                    self.error_occurred.emit(
                        "The program has been played, but the machine is not where the program "
                        "ends (%s). Check the work and the zero before going on."
                        % self._steps_out(want, got))
                else:
                    self.completed.emit()
                return

    @staticmethod
    def _steps_out(want, got):
        return ", ".join("%s is %d steps out" % ("XYZABC"[i], got[i] - want[i])
                         for i in range(6) if got[i] != want[i])

    # ------------------------------------------------------------------
    # WiFi packet protocol: a controller older than protocol 1.2
    # ------------------------------------------------------------------

    def _send_loop_wifi(self, lines: list, total: int):
        """Send a move at a time, each as one segment the controller takes
        from rest to rest, paced by the room its status report shows.

        This is all a controller with firmware older than 1.2 can be sent: its
        segments cannot say how one move runs on into the next.
        """
        try:
            self._run_old(lines, total)
        except (ProgramError, PlanError) as exc:
            self.error_occurred.emit("Program stopped at line %d: %s" % (self._reading + 1, exc))

    def _run_old(self, lines: list, total: int):
        conn, planner = self.connection, self.planner
        # Target: keep ~60 segments in the buffer (out of ~127 total).
        BUFFER_TARGET = 60
        if not self._wifi_prepare():
            return
        if getattr(conn, 'use_streams', None) is None:
            self.message.emit(
                "This controller's firmware does not take a planned stream (it is older than "
                "1.2): every move starts and ends at rest. Update the firmware for smooth motion.")
        st = self._wait_at_rest(6.0)
        if st is None:
            return
        planner.arc_tolerance = ARC_TOLERANCE_OLD_MM
        planner.begin_run(st['position_steps'], st['spindle_state'], st['coolant_state'])
        if not self._check_program(lines):
            return
        self._skip_to_start(lines, st['position_steps'])
        last_progress_time = time.monotonic()
        ended = False

        for idx in range(self.start_line, total):
            if self._is_stop_requested():
                return
            self._wait_if_paused()
            if self._is_stop_requested() or self._controller_fault():
                return

            line: GCodeLine = lines[idx]
            if line.is_empty or line.is_comment:
                continue

            # Feed override (affects segment duration)
            planner.feed_override_pct = self._feed_override_func()
            self._reading = idx

            for action in planner.interpret(line):
                kind = action[0]
                if kind == 'move':
                    segment = planner.old_segment(action[1], action[2], action[3])
                    if segment is None:
                        continue
                    # Wait if buffer is full enough
                    if not self._pace_wifi_buffer(BUFFER_TARGET):
                        return
                    try:
                        conn.send_motion_segments([segment])
                    except Exception as exc:
                        self.error_occurred.emit(f"Send error at line {idx + 1}: {exc}")
                        return
                    self._t_sent = time.monotonic()
                    # Always yield CPU after each segment so UI stays responsive
                    time.sleep(0.002)
                elif kind == 'end':
                    ended = True
                    break
                else:
                    # Switching, a dwell, a pause: when what was sent has been played
                    if self._wait_at_rest() is None:
                        return
                    if kind == 'io':
                        if not self._switch(action[1], action[2], action[3]):
                            return
                    elif kind == 'dwell':
                        if not self._sleep(action[1]):
                            return
                    else:
                        self._pause_by_program(action[1])
                        self._wait_if_paused()
                        st = self._wait_at_rest(6.0)
                        if st is None:
                            return
                        # (it may have been jogged meanwhile, and its zero set anew)
                        self._take_work_offset()
                        planner.resync(st['position_steps'])
            if ended:
                break

            # Throttle UI updates to ~4/sec
            now = time.monotonic()
            if now - last_progress_time >= 0.25:
                last_progress_time = now
                self.progress_updated.emit(idx + 1, total)
                if line.cleaned:
                    self.line_sent.emit(idx + 1, line.cleaned)

        st = self._wait_at_rest()
        if st is None:
            return
        self.progress_updated.emit(total, total)
        want = [(p + SUBSTEP // 2) >> 8 for p in planner.machine_position]
        got = list(st['position_steps'])
        if got != want:
            # (these segments are not numbered: one lost on the way is not sent again)
            self.error_occurred.emit(
                "The program has been sent, but the machine is not where the program ends "
                "(%s): motion was lost on the way to the controller. Check the work and the "
                "zero before going on." % self._steps_out(want, got))
        else:
            self.completed.emit()

    def _controller_fault(self) -> bool:
        """True, and the error said, if the controller is in alarm or E-stop."""
        _count, st = self.connection.wait_status(0, 0.0)
        if st is not None and st['state_id'] in (MachineState.ALARM, MachineState.ESTOP):
            self.error_occurred.emit("Program stopped: %s" % MotionStream._fault_text(st))
            return True
        return False

    def _wait_at_rest(self, timeout=None):
        """Wait until everything sent has been played and the machine stands.
        Returns the status report that shows it; None if the program is not to
        go on (stopped, or the controller in alarm - the error has been said)."""
        conn = self.connection
        end = None if timeout is None else time.monotonic() + timeout
        seen, calm = 0, 0
        while True:
            if self._is_stop_requested():
                return None
            count, st = conn.wait_status(seen, 0.1)
            now = time.monotonic()
            if st is not None and count != seen:
                seen = count
                if st['state_id'] in (MachineState.ALARM, MachineState.ESTOP):
                    self.error_occurred.emit("Program stopped: %s" % MotionStream._fault_text(st))
                    return None
                # (a report made well after the last segment was sent: it has taken it in)
                rest = (st['state_id'] == MachineState.IDLE and not (st['flags'] & STATUS_MOTION_ACTIVE)
                        and st['time'] - self._t_sent > 0.25)
                calm = calm + 1 if rest else 0
                if calm >= 2:
                    return st
            elif st is None or now - st['time'] > 3.0:
                self.error_occurred.emit("Program stopped: no status report from the controller. "
                                         "Is the link down?")
                return None
            if end is not None and now > end:
                self.error_occurred.emit("The controller is not at rest (%s): the program was not "
                                         "started." % (st['state'] if st else "no status report"))
                return None

    def _switch(self, spindle: int, rpm: int, coolant: int) -> bool:
        """Switch spindle and coolant, and see in the status report that it was done."""
        conn = self.connection
        end = time.monotonic() + 3.0
        seen, sent = 0, 0.0
        while not self._is_stop_requested():
            now = time.monotonic()
            if now - sent >= 0.15:
                conn.set_io(spindle_state=spindle, spindle_rpm=rpm, coolant_state=coolant)
                if not sent:
                    conn.set_io(spindle_state=spindle, spindle_rpm=rpm, coolant_state=coolant)
                    seen = conn.wait_status(0, 0.0)[0]
                sent = now
            count, st = conn.wait_status(seen, 0.1)
            if st is not None and count != seen:
                seen = count
                if st['spindle_state'] == spindle and st['coolant_state'] == coolant:
                    self.io_changed.emit(spindle, rpm, coolant)
                    return True
            if now > end:
                self.error_occurred.emit("Program stopped: the controller did not switch the "
                                         "spindle and coolant as the program asked.")
                return False
        return False

    def _sleep(self, seconds: float) -> bool:
        """A dwell.  False if Stop was pressed in it."""
        end = time.monotonic() + seconds
        while True:
            if self._is_stop_requested():
                return False
            left = end - time.monotonic()
            if left <= 0:
                return True
            time.sleep(min(left, 0.02))

    def _pace_wifi_buffer(self, target_fill: int) -> bool:
        """Wait until the buffer has room. Uses available slot count
        from status reports rather than percentage.  False if the program
        is not to go on (stopped, or the controller in alarm)."""
        while not self._is_stop_requested():
            if self._controller_fault():
                return False
            try:
                avail = self.connection._last_buffer_available
                total = self.connection._last_buffer_total
            except Exception:
                avail = 127
                total = 127

            # Buffer has room if available slots > (total - target)
            used = total - avail
            if used < target_fill:
                return True

            # Buffer is full enough, wait for controller to consume segments
            time.sleep(0.025)
        return False

    @staticmethod
    def _apply_feed_override(text: str, original_f: float, override_pct: int) -> str:
        """Replace F-word in text with overridden value."""
        new_f = original_f * override_pct / 100.0
        import re
        return re.sub(
            r'F[\d.]+',
            f'F{new_f:.1f}',
            text,
            flags=re.IGNORECASE
        )


class GCodeSender(QObject):
    """High-level G-code sender that manages a worker thread.

    Usage:
        sender = GCodeSender()
        sender.set_connection(my_connection)
        sender.load_file(parsed_gcode_file)
        sender.start()
    """

    # Signals
    progress_updated = pyqtSignal(int, int)   # current_line, total_lines
    line_sent = pyqtSignal(int, str)          # line_number, line_text
    completed = pyqtSignal()
    error_occurred = pyqtSignal(str)
    io_changed = pyqtSignal(int, int, int)   # spindle_state, spindle_rpm, coolant
    state_changed = pyqtSignal(str)
    message = pyqtSignal(str)                 # something for the operator to read

    def __init__(self, parent=None):
        super().__init__(parent)
        self.connection = None
        self.gcode_file: GCodeFile | None = None
        self.current_line = 0
        self.state = SenderState.IDLE
        self.feed_override = 100  # percent
        self.planner = None  # set externally for WiFi mode
        # For WiFi mode: gives the work zero in machine coordinates (six mm
        # values) when a program starts, and again after a pause the program
        # asked for
        self.work_offset_func = None
        # True while the program stands in a pause it asked for itself (M0,
        # M6): the machine is at rest with nothing queued, and may be jogged
        self.at_program_pause = False

        self._worker: _SenderWorker | None = None
        self._worker_thread: QThread | None = None

    def set_connection(self, connection):
        """Set the connection backend.

        The connection object must implement at minimum:
          - send_line(text: str)         for GRBL mode
          - read_line(timeout: float)    for GRBL mode
        And optionally for WiFi mode:
          - send_segment(segment: dict)
          - get_buffer_fill() -> int     (0-100 percentage)
        And optionally:
          - send_realtime(char: str)     for feed hold / cycle start
        """
        if self.state != SenderState.IDLE:
            raise RuntimeError("Cannot change connection while sending")
        self.connection = connection

    def set_planner(self, planner):
        """Set the motion planner for WiFi packet mode."""
        if self.state != SenderState.IDLE:
            raise RuntimeError("Cannot change planner while sending")
        self.planner = planner

    def load_file(self, gcode_file: GCodeFile):
        """Load a parsed G-code file for sending."""
        if self.state != SenderState.IDLE:
            raise RuntimeError("Cannot load file while sending")
        self.gcode_file = gcode_file
        self.current_line = 0

    def start(self, from_line: int = 0):
        """Start sending G-code from the given line index (0-based).

        Creates a worker thread and begins streaming.
        """
        if self.connection is None:
            self.error_occurred.emit("No connection set")
            return

        if self.gcode_file is None:
            self.error_occurred.emit("No G-code file loaded")
            return

        if self.state == SenderState.RUNNING:
            logger.warning("Already running")
            return

        if self.state == SenderState.PAUSED:
            self.resume()
            return

        self.current_line = from_line
        self.at_program_pause = False
        self._set_state(SenderState.RUNNING)

        # Create worker and thread
        self._worker_thread = QThread()
        self._worker = _SenderWorker(
            connection=self.connection,
            gcode_file=self.gcode_file,
            start_line=from_line,
            feed_override_func=lambda: self.feed_override,
            planner=self.planner,
            work_offset_func=self.work_offset_func,
        )
        self._worker.moveToThread(self._worker_thread)

        # Connect signals
        self._worker.progress_updated.connect(self._on_progress)
        self._worker.line_sent.connect(self._on_line_sent)
        self._worker.completed.connect(self._on_completed)
        self._worker.error_occurred.connect(self._on_error)
        self._worker.io_changed.connect(self.io_changed)
        self._worker.message.connect(self.message)
        self._worker.program_paused.connect(self._on_program_paused)

        self._worker_thread.started.connect(self._worker.run)
        self._worker_thread.start()

    def pause(self):
        """Pause sending. Sends feed hold to the controller."""
        if self.state != SenderState.RUNNING:
            return
        self._set_state(SenderState.PAUSED)
        if self._worker:
            self._worker.request_pause()

    def resume(self):
        """Resume sending after pause."""
        if self.state != SenderState.PAUSED:
            return
        self.at_program_pause = False
        self._set_state(SenderState.RUNNING)
        if self._worker:
            self._worker.request_resume()

    def stop(self):
        """Stop sending. Cannot be resumed - must start again."""
        if self.state == SenderState.IDLE:
            return

        self._set_state(SenderState.STOPPING)

        if self._worker:
            self._worker.request_stop()

        self._cleanup_thread()
        self.at_program_pause = False
        self._set_state(SenderState.IDLE)

    def set_feed_override(self, percent: int):
        """Set feed rate override percentage (1-200).
        Updates both the cached value and the planner directly."""
        self.feed_override = max(1, min(200, percent))
        # Also update the planner directly so it takes effect immediately
        if self.planner is not None:
            self.planner.feed_override_pct = self.feed_override

    # ------------------------------------------------------------------
    # Private helpers
    # ------------------------------------------------------------------

    def _set_state(self, state: SenderState):
        self.state = state
        self.state_changed.emit(state.value)

    def _on_progress(self, current: int, total: int):
        self.current_line = current
        self.progress_updated.emit(current, total)

    def _on_line_sent(self, line_num: int, text: str):
        self.line_sent.emit(line_num, text)

    def _on_program_paused(self, text: str):
        """The program stands in a pause of its own (M0, M6)."""
        if self.state != SenderState.RUNNING:
            return
        self.at_program_pause = True
        self._set_state(SenderState.PAUSED)
        self.message.emit(
            "%s. The machine is at rest: it can be jogged and its zero set. "
            "Run goes on from where it then stands." % text)

    def _on_completed(self):
        self._cleanup_thread()
        self.at_program_pause = False
        self._set_state(SenderState.IDLE)
        self.completed.emit()

    def _on_error(self, message: str):
        logger.error("Sender error: %s", message)
        self._cleanup_thread()
        self.at_program_pause = False
        self._set_state(SenderState.IDLE)
        self.error_occurred.emit(message)

    def _cleanup_thread(self):
        """Stop and clean up the worker thread."""
        if self._worker_thread is not None:
            if self._worker_thread.isRunning():
                self._worker_thread.quit()
                if not self._worker_thread.wait(5000):  # 5 second timeout
                    logger.warning("Worker thread did not stop, terminating")
                    self._worker_thread.terminate()
                    self._worker_thread.wait(2000)
            self._worker_thread.deleteLater()
            self._worker_thread = None

        if self._worker is not None:
            self._worker.deleteLater()
            self._worker = None
