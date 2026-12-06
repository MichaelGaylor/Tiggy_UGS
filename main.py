"""
TiggyUGS - Universal G-Code Sender
Entry point for the application.
"""

import sys
import os
import signal
import logging
import atexit
import subprocess

# Add project root to path for imports
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from PyQt6.QtWidgets import QApplication
from PyQt6.QtGui import QFont

from gui.main_window import MainWindow
from core import status_port

_window = None
_cleaned_up = False


def _cleanup():
    """Ensure connections are closed on exit."""
    global _cleaned_up
    if _cleaned_up:
        return
    _cleaned_up = True
    if _window is not None:
        try:
            if _window.connection and _window.connection.is_connected:
                _window.connection.disconnect_from()
        except Exception:
            pass


def _signal_handler(signum, frame):
    """Handle SIGINT/SIGTERM gracefully."""
    _cleanup()
    sys.exit(0)


def _kill_zombie_sockets():
    """Close a copy of TiggyUGS that an earlier crash left holding our UDP
    status port (58428): with it there no status would reach this one.

    Only another TiggyUGS.  Whatever else listens on that port is somebody's
    running machine - Mach3 with the Tiggy plug-in, another sender - and is
    left alone: connecting then says who has the port.  (Every process whose
    line in netstat had "58428" anywhere in it used to be closed here, the
    process number included.)"""
    if sys.platform != 'win32':
        return
    log = logging.getLogger(__name__)
    try:
        for pid, name in status_port.holders():
            if not status_port.is_this_program(pid, name):
                log.warning("UDP port 58428 is in use by %s (process %d): left alone",
                            name or "another program", pid)
                continue
            try:
                subprocess.run(
                    ['taskkill', '/PID', str(pid), '/F'],
                    capture_output=True, timeout=5,
                    creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                log.info("Closed an earlier TiggyUGS (process %d) holding port 58428", pid)
            except (OSError, subprocess.TimeoutExpired):
                pass
    except Exception:
        pass


def main():
    global _window

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    # Kill zombie processes from previous crashes
    _kill_zombie_sockets()

    # Register cleanup handlers
    atexit.register(_cleanup)
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    app = QApplication(sys.argv)
    app.setApplicationName("TiggyUGS")
    app.setOrganizationName("Tiggy")
    app.setApplicationVersion("1.0.0")

    font = QFont("Segoe UI", 10)
    app.setFont(font)

    _window = MainWindow()
    _window.show()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()
