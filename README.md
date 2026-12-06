# TiggyUGS - Universal G-Code Sender

> **This program is no longer developed.** The repository is kept for reference: there will be no fixes and no new releases, and issues are not followed.
>
> To run a [Tiggy WiFi CNC Controller](https://github.com/MichaelGaylor/Tiggy_Wifi_Controller), use a Grbl sender such as [Universal Gcode Sender](https://github.com/winder/Universal-G-Code-Sender) with the controller's own G-code mode (WiFi, TCP port 23, or USB), or Mach3 or LinuxCNC. The controller's repository says how.
>
> The one release, `V1.0-Alpha`, has two faults that were never put right in a release:
>
> - when it starts it closes every other program it finds using port 58428, Mach3 with the Tiggy plug-in among them;
> - in the WiFi Packet mode every line of a program is a move from rest to rest, so a program of short moves stops after each one.
>
> Both are put right on the branch [`packet-lookahead`](https://github.com/MichaelGaylor/Tiggy_UGS/tree/packet-lookahead). That work was tested against the controller's simulator only, never on a machine, and was not released.

A full-featured Universal G-Code Sender for CNC machines, built with Python and PyQt6. Designed for the Tiggy WiFi CNC Controller but also supports standard GRBL controllers via serial and WiFi.

![TiggyUGS Screenshot](https://github.com/MichaelGaylor/Tiggy_UGS/blob/main/resources/screenshot.png?raw=true)

## Download

**[Download TiggyUGS.exe (Windows)](https://github.com/MichaelGaylor/Tiggy_UGS/releases)**

No installation required - just download and run.

## Features

- **3 Connection Methods**
  - **WiFi Packet (Tiggy)** - Native binary protocol for Tiggy WiFi CNC Controllers (TCP + UDP)
  - **Serial GRBL** - Standard GRBL over USB/COM port (115200 baud)
  - **WiFi GRBL** - GRBL over WiFi telnet (port 23)

- **3D Toolpath Visualizer**
  - OpenGL 3D view of loaded G-code
  - Real-time tool position tracking
  - Left-drag to rotate, right-drag to pan, scroll to zoom
  - Progress coloring (completed/current/upcoming)

- **6-Axis Support** (X, Y, Z, A, B, C)
  - Digital Readout (DRO) with work/machine coordinate toggle
  - Per-axis zero buttons

- **Jog Controls**
  - Step mode (precise distance via motion segments)
  - Continuous mode (hold to jog, release to stop)
  - XY cross pad + Z column + ABC buttons
  - Configurable step sizes: 0.01, 0.1, 1.0, 10.0, 100.0 mm
  - Keyboard shortcuts: Arrow keys (XY), Page Up/Down (Z)

- **Run Controls**
  - Run / Pause / Stop / E-STOP
  - Real-time progress bar
  - Feed rate override (0-200%)
  - Spindle speed override (0-200%)
  - Rapid override (25%, 50%, 100%)

- **Spindle & Coolant**
  - CW (M3) / CCW (M4) / OFF (M5) control
  - RPM setting
  - Flood (M8) / Mist (M7) / Off (M9) coolant control
  - Real-time status display from controller

- **Tolerant G-Code Parser**
  - Handles Mach3, LinuxCNC, GRBL, and other formats
  - Missing spaces, mixed case, N-words, comments, % delimiters
  - G90/G91 absolute/incremental, G20/G21 inch/metric
  - Arc linearization (G2/G3 with I/J/K or R format)

- **Console**
  - Manual G-code command entry
  - Color-coded output (sent/response/error/info)
  - Command history (up/down arrows)

- **Connection Settings Saved**
  - IP address, port, baud rate remembered between sessions
  - Auto-discovery for Tiggy WiFi controllers

## Programs over WiFi Packet

In the WiFi Packet mode the controller is sent motion, not G-code: TiggyUGS reads the program and plans it. (In the two GRBL modes the program is sent as text and the controller plans it.)

- **Planned across the moves.** The speed is carried from one move into the next wherever the corner between them allows, within each axis's maximum rate and acceleration as they are set in the controller. A program of many short moves runs at its feed rate instead of coming to rest after each one.
- **Sent as a timed stream** to a controller with firmware 1.2 or later. About a third of a second of motion is kept waiting in the controller, packets lost on the way are sent again, and if the link fails the controller brings the machine to rest. A controller with older firmware is sent one move at a time, each from rest to rest: every program still runs, but slowly where its moves are short.
- **Spindle, coolant, dwell and pauses happen in their place**, with the machine at rest. The first three outputs follow the spindle, flood and mist, for relays.
- **M0 and M6 wait.** The machine is at rest: it can be jogged and its zero set again (a tool change), and Run goes on from where it then stands.
- **A program is read through before it is started.** If it has something this mode does not do, it is not started, and the lines are listed with the reason.

What a program may contain in this mode:

| | |
|---|---|
| Motion | `G0` `G1` `G2` `G3` (`I J K` or `R`, in any plane, helical), `G4`, `G9`, `G28`, `G53` |
| Modes | `G17` `G18` `G19`, `G20` `G21`, `G61` `G64`, `G80`, `G90` `G91`, `G90.1` `G91.1`, `G92` `G92.1` `G92.2`, `G93` `G94` |
| Switching | `M0`, `M2` `M30`, `M3` `M4` `M5`, `M6`, `M7` `M8` `M9`, `F`, `S`, `T` |
| Taken without effect | `G40` `G49` `G54` `G97` `G98` `G99`, `M1` `M48` `M49` |
| Not done: the program is not started | cutter radius compensation (`G41` `G42`), tool length offsets (`G43`), work zeros other than `G54`, drilling cycles (`G73`, `G81`-`G89`), probing (`G38`), threading (`G33` `G76`), `G10`, `G28.1` `G30`, `G95`, `G96` |

Only one program at a time on a PC can be connected to a controller in this mode (the controller sends its status to UDP port 58428 of the PC). If the port is taken, connecting says which program has it.

## Requirements

- Python 3.10+
- Windows 10/11 (for the pre-built EXE)

### Python Dependencies

```
PyQt6>=6.6.0
PyOpenGL>=3.1.7
numpy>=1.24.0
pyserial>=3.5
```

## Running from Source

```bash
# Install dependencies
pip install -r requirements.txt

# Run
python main.py
```

## Building the EXE

```bash
# Run the build script (creates venv, installs deps, builds EXE)
build.bat

# Output: dist/TiggyUGS.exe
```

## Project Structure

```
TiggyUGS/
  main.py                  # Application entry point
  build.bat                # PyInstaller build script
  requirements.txt         # Python dependencies
  core/
    protocol.py            # Tiggy WiFi CNC binary protocol
    gcode_parser.py        # Tolerant G-code parser
    gcode_sender.py        # G-code streaming engine
    planner.py             # Reads the program for the WiFi Packet mode (G-code to moves)
    trajectory.py          # Plans the speed across the moves
    stream.py              # Sends the planned motion as a timed stream
    status_port.py         # Which program has the controller's status port
  connection/
    base.py                # Abstract connection interface
    wifi_packet.py         # Tiggy WiFi packet protocol (TCP+UDP)
    serial_grbl.py         # Serial GRBL connection
    wifi_grbl.py           # WiFi GRBL telnet connection
  gui/
    main_window.py         # Main application window
    dro_widget.py          # Digital Readout display
    jog_widget.py          # Jog control panel
    control_widget.py      # Run controls, overrides, spindle/coolant
    console_widget.py      # Command console
    status_bar_widget.py   # Connection and machine status bar
    visualizer_widget.py   # OpenGL 3D toolpath viewer
  resources/               # Icons and assets
  tests/                   # Tests of the planning (see below)
```

## Tests

```bash
python tests/test_trajectory.py
python tests/test_planner.py
python tests/test_status_port.py
```

The connection, the sender and the main window are tested against the controller's firmware built for the PC. Those tests are in the firmware's repository, [Tiggy_Wifi_Controller](https://github.com/MichaelGaylor/Tiggy_Wifi_Controller): `tools/ugs_compat_test.py` and `tools/ugs_window_test.py`.

## Tiggy WiFi CNC Protocol

The WiFi Packet connection mode uses a custom binary protocol:
- **TCP port 58429** - Handshake, configuration, keepalive
- **UDP port 58427** - Motion segments, jog, E-stop, I/O control (PC to controller)
- **UDP port 58428** - Status reports, alarms (controller to PC)

Compatible with all Tiggy controller boards:
- Tiggy Standard (ESP32-S3-Zero)
- Tiggy Pro Octal (ESP32-S3-DevKitC-1 N16R8)
- Tiggy Pro Quad (ESP32-S3-DevKitC-1 N8)
- Tiggy Classic (ESP32-WROOM-32)

## License

MIT License

## Author

Michael Gaylor
