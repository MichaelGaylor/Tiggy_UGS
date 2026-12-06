"""
Who has the controller's status port on this PC.

A controller sends its status reports to UDP port 58428 of the PC that is
connected to it, and only one program on the PC can listen there.  That
program is as a rule somebody's running machine - Mach3 with the Tiggy
plug-in, another sender - so it is never closed for being in the way.  The
one exception is a copy of TiggyUGS itself that an earlier crash left behind
holding the port; main.py closes that when it starts.

Windows only: elsewhere holders() finds nobody.
"""

import os
import subprocess
import sys

STATUS_PORT = 58428
_NO_WINDOW = getattr(subprocess, 'CREATE_NO_WINDOW', 0)


def parse_netstat(text: str, port: int = STATUS_PORT) -> list:
    """The process ids that have the UDP port bound, from what 'netstat -ano'
    prints.  Only a line whose own (local) address ends in that port counts:
    not one that merely has the number somewhere in it."""
    pids = []
    for line in text.splitlines():
        parts = line.split()
        # e.g.  UDP    0.0.0.0:58428          *:*                    12345
        if len(parts) < 4 or parts[0].upper() != 'UDP':
            continue
        if parts[1].rsplit(':', 1)[-1] != str(port):
            continue
        try:
            pid = int(parts[-1])
        except ValueError:
            continue
        if pid > 0 and pid not in pids:
            pids.append(pid)
    return pids


def _run(args) -> str:
    try:
        return subprocess.run(args, capture_output=True, text=True, timeout=8,
                              creationflags=_NO_WINDOW).stdout
    except Exception:
        return ''


def image_name(pid: int) -> str:
    """The name of a process's program (Mach3.exe); '' if it cannot be found."""
    out = _run(['tasklist', '/FI', 'PID eq %d' % pid, '/FO', 'CSV', '/NH']).strip()
    first = out.splitlines()[0] if out else ''
    if not first.startswith('"'):
        return ''
    return first[1:].split('"', 1)[0]


def holders(port: int = STATUS_PORT) -> list:
    """[(process id, program name), ...] of the other processes on this PC
    that have the UDP port bound."""
    if sys.platform != 'win32':
        return []
    me = os.getpid()
    return [(pid, image_name(pid))
            for pid in parse_netstat(_run(['netstat', '-ano', '-p', 'UDP']), port) if pid != me]


def is_same_program(name: str, executable: str, frozen: bool) -> bool:
    """Whether a process, by the name of its program, is another copy of this
    one.  Only TiggyUGS built as an .exe can tell: run from source it is one
    Python among others, and no Python is closed on a guess."""
    return bool(frozen) and bool(name) and name.lower() == os.path.basename(executable).lower()


def is_this_program(pid: int, name: str) -> bool:
    """True if the process is another copy of TiggyUGS (see is_same_program)."""
    return is_same_program(name, sys.executable, bool(getattr(sys, 'frozen', False)))


def describe(port: int = STATUS_PORT) -> str:
    """Who has the port, in words - for the message when it cannot be had."""
    found = holders(port)
    if not found:
        return ''
    return ", ".join("%s (process %d)" % (name or "a program", pid) for pid, name in found)
