#!/usr/bin/env python3
"""
Tests of core/status_port.py: which processes are taken to hold the
controller's status port, and which of them TiggyUGS may close when it starts.

    python tests/test_status_port.py
"""

import os
import socket
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from core import status_port                                    # noqa: E402

NETSTAT = """
Active Connections

  Proto  Local Address          Foreign Address        State           PID
  TCP    192.168.1.20:50112     93.184.216.34:58428    CLOSE_WAIT      4321
  TCP    0.0.0.0:58428          0.0.0.0:0              LISTENING       777
  UDP    0.0.0.0:53             *:*                                    58428
  UDP    0.0.0.0:5842           *:*                                    1111
  UDP    0.0.0.0:58428          *:*                                    2468
  UDP    192.168.1.20:58428     *:*                                    1357
  UDP    [::]:58428             *:*                                    2468
  UDP    0.0.0.0:158428         *:*                                    9999
"""


def t_only_who_has_the_port():
    # Not the browser whose far end happens to use that port number, not the process whose own
    # number is 58428, not a TCP listener: only a UDP socket bound to 58428 here.
    assert status_port.parse_netstat(NETSTAT) == [2468, 1357], status_port.parse_netstat(NETSTAT)
    assert status_port.parse_netstat("") == []


def t_only_tiggyugs_is_closed():
    same = status_port.is_same_program
    exe = "C:/Program Files/TiggyUGS/TiggyUGS.exe"
    # built as an .exe: another TiggyUGS.exe, and nothing else
    assert same("TiggyUGS.exe", exe, True)
    assert same("tiggyugs.exe", exe, True)
    assert not same("Mach3.exe", exe, True)
    assert not same("python.exe", exe, True)
    assert not same("", exe, True), "nothing known of it: left alone"
    # run from source it is one Python among others: none is closed
    py = "C:/TiggyUGS/venv/Scripts/python.exe"
    assert not same("python.exe", py, False)
    assert not same("pythonw.exe", py, False)
    assert not same("Mach3.exe", py, False)


def t_finds_a_real_holder():
    if sys.platform != "win32":
        print("      (Windows only)")
        return
    port = 58439                                        # (not the status port: nothing is disturbed)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("0.0.0.0", port))
    except OSError:
        print("      (port %d is in use: not tested)" % port)
        s.close()
        return
    try:
        found = status_port.parse_netstat(status_port._run(["netstat", "-ano", "-p", "UDP"]), port)
        assert found == [os.getpid()], "netstat shows %s holding a port this process has" % found
        assert status_port.holders(port) == [], "this process itself is not somebody else"
        name = status_port.image_name(os.getpid())
        assert name.lower() == os.path.basename(sys.executable).lower(), "this process is named %r" % name
        assert not status_port.is_this_program(os.getpid(), name), "a Python run from source is never closed"
    finally:
        s.close()


TESTS = [(name[2:].replace("_", " "), fn) for name, fn in list(globals().items()) if name.startswith("t_")]


def main():
    failed = 0
    for name, fn in TESTS:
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
