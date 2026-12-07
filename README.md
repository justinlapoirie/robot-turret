# Autonomous Robot Turret

An autonomous pan-tilt turret that tracks a colored target with a webcam and fires a Nerf Jolt blaster once the target has held still. Computer vision runs on a laptop, and a NUCLEO-F401RE microcontroller drives the servos and enforces all safety logic.

Developed over multiple iterations as a collaborative Embedded Systems project.

## Contents

- [Overview](#overview)
- [System States](#system-states)
- [Hardware](#hardware)
- [Software Architecture](#software-architecture)
- [Set-up Guide](#set-up-guide)
- [Breadboard Setup](#breadboard-setup)
- [Circuit Diagram](#circuit-diagram)
- [Operation](#operation)
- [Calibration and Controls](#calibration-and-controls)
- [Safety Features](#safety-features)
- [Configuration Reference](#configuration-reference)
- [Troubleshooting](#troubleshooting)

## Overview

The system is split in two so that each side does what it is best at:

| Component | Responsibility |
|---|---|
| **Laptop** (`motionTracker.py`) | Captures video, locates the target, converts its image position to pan/tilt servo commands, decides when to fire |
| **Nucleo F401RE** (`RobotTurret.cpp`) | Owns the state machine, drives the pan, tilt and trigger servos, reads the buttons, shows the state on LEDs, and enforces safety limits |

The laptop only ever sends two kinds of command: where to aim, and a request to fire. The Nucleo decides whether to honor them. A buggy or crashed script cannot move the servos outside their limits or fire outside the LIVE state.

### Current implementation

- The webcam (Logitech C920) is **stationary**, placed in front of the pan-tilt system. Target image position maps directly to an absolute servo pulse width. Mounting the camera on the turret is a planned extension and will need an incremental control loop (see [Calibration and Controls](#calibration-and-controls)).
- Three MG996R servos (pan, tilt, trigger) are driven by the microcontroller, each from its own power supply.
- A button on the breadboard steps through the system states. The microcontroller continuously exchanges status packets with the Python script, so a lost link is detected and the system drops to a safe state.
- LEDs display the current state.

## System States

| State | LED | Behavior |
|---|---|---|
| **HALT** | Red | Safe state. Aim and fire commands are ignored, pan/tilt hold their last position, and the trigger servo rests off the trigger. Reload and cock the blaster by hand in this state. |
| **READY** | Green | Pan and tilt servos move to their default center position. The next button press is ignored until they have arrived, so every run starts from the same reference position. |
| **LIVE** | Blue | The system is armed and autonomous. Tracking data moves the servos. When the target has held still for 1.5 s, the laptop sends a fire command. |
| **FIRING** | All LEDs blink | The trigger servo squeezes for 300 ms and releases. The system then returns to HALT to be reloaded. |

```mermaid
stateDiagram-v2
    [*] --> HALT
    HALT --> READY: go button
    READY --> LIVE: go button (servos centered)
    LIVE --> FIRING: target still for 1.5 s
    FIRING --> HALT: trigger released
    LIVE --> HALT: abort button / link timeout
    READY --> HALT: abort button
    FIRING --> HALT: abort button
```

## Hardware

| Qty | Item |
|---|---|
| 1 | NUCLEO-F401RE development board |
| 3 | MG996R servos (pan, tilt, trigger) on a pan-tilt bracket |
| 3 | Power supplies for the servos, rated for the servo voltage (about 6 V) and at least 3 A each |
| 1 | Logitech C920 webcam |
| 1 | Nerf Jolt blaster, mounted on the pan-tilt bracket with the trigger servo arm positioned at its trigger |
| 1 | Breadboard |
| 3 | LEDs (red, green, blue) with 330 Ω resistors |
| 3 | 10 kΩ resistors (servo signal pulldowns) |
| 1 | Tactile push button |
| 3 | 470-1000 µF electrolytic capacitors, rated 10 V or more |
| 1 | USB cable (Nucleo to laptop) and assorted jumper wires |

## Software Architecture

Both programs communicate over the Nucleo's ST-Link virtual COM port at **115200 baud** using newline-terminated ASCII lines. Servo positions are expressed as **pulse widths in microseconds** (1500 µs is center).

| Direction | Message | Meaning |
|---|---|---|
| Laptop → Nucleo | `A,<pan_us>,<tilt_us>` | Aim at absolute pulse widths. Sent every frame and doubles as the heartbeat. |
| Laptop → Nucleo | `F` | Fire request. Accepted only in LIVE with a fresh heartbeat. |
| Nucleo → Laptop | `S,<STATE>,<pan_us>,<tilt_us>` | Status, 10 times per second and on every state change. |
| Nucleo → Laptop | `E,<BOOT\|WATCHDOG\|REJECTED>` | Events and errors. |

Absolute commands are used instead of relative moves, so a dropped or corrupted packet is corrected by the next one instead of permanently desynchronizing the two sides. When LIVE begins, the script initializes from the angles the Nucleo reports.

## Set-up Guide

1. **Assemble the hardware.** Wire the electronics by following the [Breadboard Setup](#breadboard-setup).

2. **Create the Python environment** (Python 3.9 or newer). Keep `motionTracker.py` in the project folder, next to the `.venv` folder rather than inside it.

   ```powershell
   python -m venv .venv
   .venv\Scripts\activate
   pip install opencv-python pyserial numpy
   ```

   If PowerShell refuses to run the activation script, either skip activation and call `.venv\Scripts\python.exe` directly, or run `Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned` once.

3. **Select the webcam (Windows).** Open Settings → Bluetooth & devices → Cameras, and leave only the desired webcam enabled. Disable any others, such as a laptop's built-in camera.

4. **Flash the microcontroller.** In [Mbed Studio](https://os.mbed.com/studio/) (or a similar Mbed OS 6 toolchain), create a project for the NUCLEO-F401RE and add `RobotTurret.cpp`. Only one file in the project may contain `main()`, so remove or rename the default `main.cpp`. Build and flash the board.

5. **Find the serial port.** With the Nucleo plugged in:

   ```powershell
   .venv\Scripts\python.exe motionTracker.py --list
   ```

   The Nucleo appears as `STMicroelectronics STLink Virtual COM Port`, for example `COM3`.

6. **Run the tracker.** Close any serial monitor in Mbed Studio first, since only one program can hold the port:

   ```powershell
   .venv\Scripts\python.exe motionTracker.py --port COM3
   ```

   The camera preview opens. Click the target in the preview window to sample its color (a bright, saturated object works best).

7. **Operate the system** using the button on the breadboard. See [Operation](#operation).

### Command-line options

| Option | Description |
|---|---|
| `--port COM3` | Serial port of the Nucleo (required) |
| `--list` | List available serial ports and exit |
| `--sweep` | Slowly sweep pan and tilt to test the servos, with no camera |
| `--fire` | Allow firing: auto-fire when the target holds still, plus the `f` key. **Without this flag the trigger is never pulled.** |
| `--camera N` | Camera index (default 0) |
| `--width`, `--height` | Processing and preview size (default 640 × 480) |

## Breadboard Setup

Rows are the numbered breadboard rows. Holes a-e of a row are connected, as are f-j. The two halves are separate. The long rails are used for ground.

### 1. Common ground rail

Choose one **blue (−) rail** as the common ground. The following all connect to it:

- A **GND** pin on the Nucleo (the one beside AREF/D13 on the CN5 header works)
- The **− output of each servo power supply**
- The brown or black wire of each servo
- All LED cathodes, the button, and the three pulldown resistors (below)

### 2. State LEDs

Each LED has a 330 Ω resistor. The resistor bridges two rows, the LED anode (long leg) goes in the second row, and the cathode (short leg) goes in the next row, then to the ground rail.

| LED | Nucleo pin → jumper | Resistor | Anode | Cathode → ground rail |
|---|---|---|---|---|
| Red | **D5** → e4 | a4 to a5 | b5 | b6, jumper e6 → rail |
| Green | **D4** → e9 | a9 to a10 | b10 | b11, jumper e11 → rail |
| Blue | **D9** → e14 | a14 to a15 | b15 | b16, jumper e16 → rail |

### 3. Go button

Place a 4-pin tactile button across the center gap at rows 20-22. Jumper **D2** → e20 and jumper f22 → ground rail. The Nucleo's internal pull-up is used, so no external resistor is needed.

The **abort** button is the blue USER button already on the Nucleo, so nothing needs wiring for it.

### 4. Servo signals

Each signal wire gets a 10 kΩ pulldown to ground so the pin cannot float during a reset or reflash and twitch a servo.

| Servo | Signal wire | Nucleo pin → jumper | 10 kΩ pulldown |
|---|---|---|---|
| Pan | a25 | **A0** (PA_0) → e25 | c25 to c26, jumper e26 → rail |
| Tilt | a30 | **A1** (PA_1) → e30 | c30 to c31, jumper e31 → rail |
| Trigger | a35 | **D6** (PB_10) → e35 | c35 to c36, jumper e36 → rail |

### 5. Servo power

Each servo has its own supply and outlet.

- Each servo's **red wire** goes to **its own supply's + output**, and nowhere else. Never connect servo power to the Nucleo's 5V or 3.3V pins.
- Each servo's **brown or black wire** goes to the common ground rail.
- Fit a 470-1000 µF capacitor across each supply's + and − leads, close to the servo connector. The striped leg is negative. This absorbs current spikes that can glitch the signals.
- Breadboard contacts are only good for about 1 A, while a stalled MG996R can briefly draw more. Preferably connect each servo's ground **directly to its own supply's −**, then run one thin wire from that − to the ground rail, so the heavy current never passes through the breadboard.

### Pin summary

| Function | Nucleo pin |
|---|---|
| Red LED | D5 |
| Green LED | D4 |
| Blue LED | D9 |
| Go button | D2 |
| Abort button | USER button (on board) |
| Pan servo signal | A0 (PA_0) |
| Tilt servo signal | A1 (PA_1) |
| Trigger servo signal | D6 (PB_10) |

### Final check

- Nothing is connected to D3 or D10 from earlier prototypes.
- All grounds, including each supply's −, meet at the same rail.
- No servo red wire touches a rail connected to the Nucleo.

## Circuit Diagram

The complete circuit is listed below as connection tables. Component values and breadboard rows are in [Breadboard Setup](#breadboard-setup).

### Signal connections

| From | Through | To | Purpose |
|---|---|---|---|
| Nucleo **D5** | 330 Ω resistor | Red LED anode, cathode to GND | HALT indicator |
| Nucleo **D4** | 330 Ω resistor | Green LED anode, cathode to GND | READY indicator |
| Nucleo **D9** | 330 Ω resistor | Blue LED anode, cathode to GND | LIVE indicator |
| Nucleo **D2** | Push button | GND | Go button (internal pull-up, active low) |
| Nucleo **USER button** (on board) | none | GND (on board) | Abort button, forces HALT |
| Nucleo **A0** (PA_0) | 10 kΩ pulldown to GND | Pan servo signal (yellow/orange) | Pan position command |
| Nucleo **A1** (PA_1) | 10 kΩ pulldown to GND | Tilt servo signal (yellow/orange) | Tilt position command |
| Nucleo **D6** (PB_10) | 10 kΩ pulldown to GND | Trigger servo signal (yellow/orange) | Trigger command |

### Power connections

| From | Through | To | Purpose |
|---|---|---|---|
| Supply 1 **+** | 470-1000 µF capacitor to Supply 1 − | Pan servo red wire | Pan servo power |
| Supply 2 **+** | 470-1000 µF capacitor to Supply 2 − | Tilt servo red wire | Tilt servo power |
| Supply 3 **+** | 470-1000 µF capacitor to Supply 3 − | Trigger servo red wire | Trigger servo power |

No servo power connects to the Nucleo's 5V or 3.3V pins.

### Common ground net

All of the following are joined on the single ground rail:

| Item | Connection |
|---|---|
| Nucleo | GND pin (CN5 header, beside AREF/D13) |
| Supplies 1, 2, 3 | − output of each |
| Servos | Brown/black wire of the pan, tilt and trigger servos |
| LEDs | Cathodes of the red, green and blue LEDs |
| Go button | Side opposite D2 |
| Pulldown resistors | Ground end of all three 10 kΩ resistors |

### Host connections

| From | To | Purpose |
|---|---|---|
| Nucleo USB (ST-Link) | Laptop USB | Power, programming, and serial link at 115200 baud |
| Logitech C920 | Laptop USB | Video input for `motionTracker.py` |

## Operation

1. Plug in the Nucleo's USB cable first, with the servo supplies unplugged. The red LED should be on (HALT).
2. Hand-center the turret and keep hands and cables clear. Then plug in the servo supplies. The trigger servo should sit at rest.
3. Reload the blaster and cock it by hand (HALT state).
4. Press the **go** button once. The LED turns green and pan/tilt move to center.
5. Start `motionTracker.py` and click the target in the preview to select it.
6. Press the **go** button again. The LED turns blue, and the turret now follows the target.
7. If the target holds still for 1.5 s (and `--fire` was given), the blaster fires and the system returns to HALT. Reload and repeat.

Press the blue USER button on the Nucleo at any time to return to HALT immediately.

## Calibration and Controls

Because the camera and turret are at different positions, the mapping from image position to servo angle is approximate. Calibrate it live at the distance you intend to use, then copy the values printed on exit (`q`) into the `cfg` dictionary near the top of `motionTracker.py`.

| Key | Action |
|---|---|
| `w` `a` `s` `d` | Manual aim. Overrides tracking, which resumes after 3 s with no key press. |
| `+` / `-` | Larger / smaller manual step |
| `j` / `l` | Pan trim −10 / +10 µs |
| `i` / `k` | Tilt trim −10 / +10 µs |
| `z` / `x` | Shrink / grow the tracking range (gain) |
| `1` / `2` | Flip pan / tilt direction |
| `c` | Reset trims, gain and directions |
| `f` | Fire (only with `--fire`, and only while LIVE) |
| `q` | Quit and print calibration values |
| Mouse click | Sample the target color |

The preview overlay shows the current state, link status, pulse widths, manual or tracking mode, and how long the target has been still.

## Safety Features

- **Fire is opt-in.** The script never fires unless started with `--fire`.
- **State-gated firing.** The Nucleo accepts a fire request only in LIVE, with a heartbeat received in the last 500 ms.
- **Link watchdog.** If no aim packet arrives for 500 ms in LIVE, the system stops and drops to HALT.
- **Abort button.** The on-board USER button forces HALT from any state and releases the trigger immediately.
- **Self-timed trigger.** The pull and release sequence runs on the Nucleo's own timing, so a crashed laptop script cannot leave the trigger held.
- **Travel limits.** Pan and tilt are clamped on the microcontroller (not just in Python), and movement is slew-limited.
- **Silent start.** No pan/tilt pulses are sent until the first READY, and the signal pins have pulldowns, so servos do not twitch at power-up.
- **Hardware.** Keep a switch or an easy-to-reach unplug point for the servo supplies, since cutting servo power is the true emergency stop.

**Always** keep the blaster pointed at a safe direction, wear eye protection, keep people out of the firing area, and test the trigger mechanism without darts loaded before the first live run.

## Configuration Reference

| Setting | Location | Default |
|---|---|---|
| Pan limits | `RobotTurret.cpp`, `PAN_MIN_US` / `PAN_MAX_US`, and `motionTracker.py` | 1000-2000 µs |
| Tilt limits | `RobotTurret.cpp`, `TILT_MIN_US` / `TILT_MAX_US`, and `motionTracker.py` | 1300-1700 µs |
| Trigger rest / pull | `RobotTurret.cpp`, `TRIGGER_REST_US` / `TRIGGER_PULL_US` | 1500 / 1000 µs |
| Trigger pull hold, release | `RobotTurret.cpp`, `PULL_HOLD_MS` / `RELEASE_MS` | 300 ms, 300 ms |
| Servo slew rate | `RobotTurret.cpp`, `MAX_STEP_US` | 20 µs per 20 ms |
| Watchdog timeout | `RobotTurret.cpp`, `WATCHDOG_MS` | 500 ms |
| Stationary hold time | `motionTracker.py`, `HOLD_S` | 1.5 s |
| Stationary tolerance | `motionTracker.py`, `STILL_US` | 25 µs |
| Manual override timeout | `motionTracker.py`, `MANUAL_HOLD_S` | 3 s |

The limits in the firmware and the script must stay consistent. Widen them only after confirming the bracket's real mechanical limits.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `could not open port 'COM3'`, access denied | Another program holds the port. Close the serial monitor in Mbed Studio, other terminal programs, or a leftover Python process, or re-plug the USB cable. |
| `No module named 'cv2'` | Run with the virtual environment's Python (`.venv\Scripts\python.exe`), not the system or WSL Python, and install the dependencies. |
| Script cannot see the camera or port | Run from Windows (PowerShell or the PyCharm terminal), not from WSL. |
| Camera preview is black or opens the wrong camera | Disable other cameras in Windows settings, or pass `--camera 1`. |
| Preview window is too large | Drag its edges to resize, or pass a smaller `--width` and `--height`. |
| Turret moves the wrong way | Press `1` (pan) or `2` (tilt) in the preview, then copy the calibration values. |
| Servos jitter at rest | Check ground connections and capacitors, and lower `SMOOTH` or raise `DEADBAND_US` in `motionTracker.py`. |
| System drops to HALT by itself | The 500 ms link watchdog tripped. Check the USB cable and that the script is still running. |
| Nucleo resets when servos move | Servo current is sagging the supply or ground. Add capacitors, shorten wiring, and route servo ground directly to its supply. |
| Wrong target is tracked | Click the center of the target again in good lighting, or choose a more saturated color. |
