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
- [Manual Demo Mode](#manual-demo-mode)
- [Safety Features](#safety-features)
- [Configuration Reference](#configuration-reference)
- [Troubleshooting](#troubleshooting)

## Overview

The system is split in two so that each side does what it is best at:

| Component | Responsibility |
|---|---|
| **Laptop** (`tracker_corners.py`) | Captures video, locates the target, converts its image position to pan/tilt angles, decides when to fire |
| **Nucleo F401RE** (`main.cpp`) | Owns the state machine, drives the pan, tilt and trigger servos, reads the buttons, shows the state on LEDs, and enforces safety limits |

The laptop only ever sends two kinds of command: where to aim, and a request to fire. The Nucleo decides whether to honor them. A buggy or crashed script cannot move the servos outside their limits or fire outside the LIVE state.

### Current implementation

- The webcam is **stationary**, placed close to the turret and facing the same direction. Target image position maps directly to an absolute pan/tilt angle using a two-corner calibration. Mounting the camera on the moving turret is a possible extension and would need an incremental control loop instead.
- The preview is mirrored (selfie mode), so moving the target left also moves it left on screen.
- Three MG996R servos (pan, tilt, trigger) are driven by the microcontroller, each from its own 5 V plug-in power supply.
- The trigger servo pulls the blaster's trigger through a string tied from its arm to the trigger.
- A button on the breadboard steps through the system states. The microcontroller continuously exchanges status packets with the Python script, so a lost link is detected and the system drops to a safe state.
- LEDs display the current state.

## System States

| State | LED | Behavior |
|---|---|---|
| **HALT** | Red | Safe state. Aim and fire commands are ignored, pan/tilt hold their last position, and the trigger servo rests with its string slack. Reload and cock the blaster by hand in this state. |
| **READY** | Yellow | Pan and tilt servos move to their home position (90°, 90°). The next button press is ignored until they have arrived, so every run starts from the same reference position. |
| **LIVE** | Green | The system is armed and autonomous. Tracking data moves the servos. When the target has held still for 1.5 s, the laptop sends a fire command. |
| **FIRING** | All LEDs blink | The trigger servo pulls the string for 300 ms and releases. The LEDs blink for 1.5 s in total, then the system returns to HALT to be reloaded. |

```mermaid
stateDiagram-v2
    [*] --> HALT
    HALT --> READY: go button
    READY --> LIVE: go button (servos at home)
    LIVE --> FIRING: target still for 1.5 s
    FIRING --> HALT: fire sequence done
    LIVE --> HALT: abort button / link timeout
    READY --> HALT: abort button
    FIRING --> HALT: abort button
```

## Video Demonstration
[![Video Title](https://img.youtube.com/vi/bFJL_b2r8w0/0.jpg)](https://www.youtube.com/watch?v=bFJL_b2r8w0)

## Hardware

| Qty | Item |
|---|---|
| 1 | NUCLEO-F401RE development board |
| 3 | MG996R servos, 180° positional (pan, tilt, trigger) on a pan-tilt bracket |
| 3 | 5 V 2 A plug-in power supplies for the servos (barrel plug cut off, red and black leads stripped) |
| 1 | Webcam (laptop built-in, or a USB webcam mounted on the turret's fixed base) |
| 1 | Nerf Jolt blaster, mounted on the pan-tilt bracket |
| 1 | String, tied from the trigger servo's arm to the blaster's trigger |
| 1 | Breadboard |
| 3 | LEDs (red, yellow, green) with 330 Ω resistors |
| 1 | Tactile push button |
| 1 | USB cable (Nucleo to laptop) and assorted jumper wires |
| - | Solder and heat shrink or electrical tape for the servo power joints |

## Software Architecture

Both programs communicate over the Nucleo's ST-Link virtual COM port at **115200 baud** using newline-terminated ASCII lines. Servo positions are expressed as **angles in degrees** (90° is center). The firmware converts each angle to a pulse width of 600 µs + 10 µs per degree, so 0° = 600 µs, 90° = 1500 µs and 180° = 2400 µs.

| Direction | Message | Meaning |
|---|---|---|
| Laptop → Nucleo | `A,<pan_deg>,<tilt_deg>` | Aim at absolute angles, e.g. `A,92.5,88.0`. Sent every frame and doubles as the heartbeat. Values outside 0-180 are rejected, and the rest are clamped to the travel limits. |
| Laptop → Nucleo | `F` | Fire request. Accepted only in LIVE with an aim packet received in the last 500 ms. |
| Nucleo → Laptop | `S,<STATE>,<pan_deg>,<tilt_deg>` | Status, 10 times per second and on every state change. |
| Nucleo → Laptop | `E,<BOOT\|WATCHDOG\|REJECTED>` | Events and errors. |

Absolute commands are used instead of relative moves, so a dropped or corrupted packet is corrected by the next one instead of permanently desynchronizing the two sides. When LIVE begins, the script initializes from the angles the Nucleo reports.

## Set-up Guide

1. **Assemble the hardware.** Wire the electronics by following the [Breadboard Setup](#breadboard-setup).

2. **Create the Python environment** (Python 3.9 or newer). In PyCharm, create a Pure Python project with a project venv, or from PowerShell in the project folder:

   ```powershell
   python -m venv .venv
   .venv\Scripts\activate
   pip install opencv-python pyserial numpy
   ```

   Keep `tracker_corners.py` in the project folder, next to the `.venv` folder rather than inside it. If PowerShell refuses to run the activation script, either skip activation and call `.venv\Scripts\python.exe` directly, or run `Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned` once.

3. **Select the webcam.** The built-in laptop camera is usually index 0 and a USB webcam is usually index 1 (`--camera 1`). Alternatively, disable unwanted cameras in Settings → Bluetooth & devices → Cameras.

4. **Flash the microcontroller.** In [Mbed Studio](https://os.mbed.com/studio/) (or a similar Mbed OS 6 toolchain), create a project for the NUCLEO-F401RE and replace its `main.cpp` with ours. Only one file in the project may contain `main()`. Build and flash the board. The red LED turns on.

5. **Find the serial port.** With the Nucleo plugged in:

   ```powershell
   python tracker_corners.py --list
   ```

   The Nucleo appears as `STMicroelectronics STLink Virtual COM Port`, for example `COM5`. Ignore Bluetooth ports.

6. **Run the tracker.** Close any serial monitor in Mbed Studio first, since only one program can hold the port:

   ```powershell
   python tracker_corners.py --port COM5
   ```

   The camera preview opens. The default target color is bright green. Click the target in the preview window to sample its exact color (a bright, saturated object works best).

7. **Calibrate** the first time, or after moving the camera or turret. See [Calibration and Controls](#calibration-and-controls).

8. **Operate the system** using the button on the breadboard. See [Operation](#operation).

### Command-line options

| Option | Description |
|---|---|
| `--port COM5` | Serial port of the Nucleo (required) |
| `--list` | List available serial ports and exit |
| `--sweep` | Slowly sweep pan and tilt to test the servos, with no camera (press go twice to start) |
| `--fire` | Allow firing: auto-fire when the target holds still for 1.5 s. **Without this flag the trigger is never pulled.** |
| `--camera N` | Camera index (default 0) |
| `--width`, `--height` | Processing and preview size (default 640 × 480) |

## Breadboard Setup

Rows are the numbered breadboard rows. Holes a-e of a row are connected, as are f-j. The two halves are separate. The long rails are used for ground.

### 1. Common ground rail

Choose one **blue (−) rail** as the common ground. The following all connect to it:

- A **GND** pin on the Nucleo (the one beside AREF/D13 on the CN5 header works)
- One jumper from each servo's soldered ground joint (see [Servo power](#5-servo-power))
- All LED cathodes and the button

Many breadboards split each rail in the middle (look for a break in the printed line). Keep every ground on the same half of the rail, or bridge the two halves with a jumper. A servo whose ground lands on the other half gets no common ground and will not respond to its signal.

### 2. State LEDs

Each LED has a 330 Ω resistor. The resistor bridges two rows, the LED anode (long leg) goes in the second row, and the cathode (short leg) goes in the next row, then to the ground rail.

| LED | Nucleo pin → jumper | Resistor | Anode | Cathode → ground rail |
|---|---|---|---|---|
| Red (HALT) | **D5** → e4 | a4 to a5 | b5 | b6, jumper e6 → rail |
| Yellow (READY) | **D6** → e9 | a9 to a10 | b10 | b11, jumper e11 → rail |
| Green (LIVE) | **D9** → e14 | a14 to a15 | b15 | b16, jumper e16 → rail |

### 3. Go button

Place a 4-pin tactile button across the center gap at rows 20-22. Jumper **D2** → e20 and jumper f22 → ground rail. The Nucleo's internal pull-up is used, so no external resistor is needed.

The **abort** button is the blue USER button already on the Nucleo, so nothing needs wiring for it.

### 4. Servo signals

Each servo's signal wire (yellow) connects directly to its Nucleo pin with a jumper. No resistors are used on the signal lines.

| Servo | Signal wire | Nucleo pin | Timer |
|---|---|---|---|
| Pan | Yellow | **A0** (PA_0) | TIM2 ch1 |
| Tilt | Yellow | **A1** (PA_1) | TIM2 ch2 |
| Trigger | Yellow | **D10** (PB_6) | TIM4 ch1 |

All three pins are hardware PWM outputs. Do not move a servo to D3 (PB_3): it is TIM2 ch2, the same output as A1.

### 5. Servo power

Each servo has its own 5 V supply and outlet. The supply's barrel plug is cut off and its two leads are stripped (red = +, black = −; confirm with a multimeter before connecting).

- Each supply's **red (+)** lead is **soldered** to its servo's **red** wire, and goes nowhere else. Never connect servo power to the Nucleo's 5V or 3.3V pins or to the breadboard.
- Each supply's **black (−)** lead and its servo's **brown** wire are **soldered together into one joint**, along with a jumper wire. That jumper runs to the common ground rail.
- Insulate every joint with heat shrink or electrical tape.

Joining each servo's ground directly to its own supply keeps the servo's heavy current (around 2.5 A when stalled) off the breadboard, whose contacts are only good for about 1 A. The jumper to the rail only carries the small signal reference current.

### Pin summary

| Function | Nucleo pin |
|---|---|
| Red LED (HALT) | D5 |
| Yellow LED (READY) | D6 |
| Green LED (LIVE) | D9 |
| Go button | D2 |
| Abort button | USER button (on board) |
| Pan servo signal | A0 (PA_0) |
| Tilt servo signal | A1 (PA_1) |
| Trigger servo signal | D10 (PB_6) |

### Final check

- Nothing is connected to D3 or D4 from earlier prototypes.
- All grounds meet on the same rail (same half, if the rail is split), and that rail connects to a Nucleo GND pin.
- No servo or supply red wire touches the breadboard or the Nucleo.
- Every solder joint is insulated.

## Circuit Diagram

The complete circuit is listed below as connection tables. Component values and breadboard rows are in [Breadboard Setup](#breadboard-setup).

### Signal connections

| From | Through | To | Purpose |
|---|---|---|---|
| Nucleo **D5** | 330 Ω resistor | Red LED anode, cathode to GND | HALT indicator |
| Nucleo **D6** | 330 Ω resistor | Yellow LED anode, cathode to GND | READY indicator |
| Nucleo **D9** | 330 Ω resistor | Green LED anode, cathode to GND | LIVE indicator |
| Nucleo **D2** | Push button | GND | Go button (internal pull-up, active low) |
| Nucleo **USER button** (on board) | none | GND (on board) | Abort button, forces HALT |
| Nucleo **A0** (PA_0) | direct jumper | Pan servo signal (yellow) | Pan position command |
| Nucleo **A1** (PA_1) | direct jumper | Tilt servo signal (yellow) | Tilt position command |
| Nucleo **D10** (PB_6) | direct jumper | Trigger servo signal (yellow) | Trigger command |

### Power connections

| From | Through | To | Purpose |
|---|---|---|---|
| Supply 1 **+** (red) | solder joint | Pan servo red wire | Pan servo power |
| Supply 2 **+** (red) | solder joint | Tilt servo red wire | Tilt servo power |
| Supply 3 **+** (red) | solder joint | Trigger servo red wire | Trigger servo power |

No servo power connects to the Nucleo's 5V or 3.3V pins.

### Common ground net

All of the following are joined on the single ground rail:

| Item | Connection |
|---|---|
| Nucleo | GND pin (CN5 header, beside AREF/D13) |
| Supplies and servos 1, 2, 3 | Each supply's − soldered to its servo's brown wire, one jumper from each joint to the rail |
| LEDs | Cathodes of the red, yellow and green LEDs |
| Go button | Side opposite D2 |

### Host connections

| From | To | Purpose |
|---|---|---|
| Nucleo USB (ST-Link) | Laptop USB | Power, programming, and serial link at 115200 baud |
| USB webcam (if used) | Laptop USB | Video input for `tracker_corners.py` |

## Operation

1. Plug in the Nucleo's USB cable first, with the servo supplies unplugged. The red LED should be on (HALT).
2. Keep hands and cables clear. Then plug in the servo supplies. The trigger servo moves to rest with its string slack.
3. Reload the blaster and cock it by hand (HALT state).
4. Start `tracker_corners.py` (add `--fire` to allow firing) and click the target in the preview to select it.
5. Press the **go** button once. The LED turns yellow and pan/tilt move to home.
6. Press the **go** button again. The LED turns green, and the turret now follows the target.
7. If the target holds still for 1.5 s (and `--fire` was given), the blaster fires and the system returns to HALT. Reload, cock, and press go twice to repeat.

Press the blue USER button on the Nucleo at any time to return to HALT immediately. Press `q` in the preview to quit; the Nucleo drops to HALT within 0.5 s. To power down, unplug the servo supplies first, then the USB cable.

## Calibration and Controls

Because the camera and turret are at different positions, the mapping from image position to servo angle must be calibrated. `tracker_corners.py` uses a **two-corner calibration**: you aim the barrel at the spot shown in the top-left corner of the preview, then at the spot shown in the bottom-right corner. Every pixel in between is mapped with a straight-line interpolation:

```
pan  = pan_left + (pixel_x / frame_width)  × (pan_right  − pan_left)
tilt = tilt_top + (pixel_y / frame_height) × (tilt_bottom − tilt_top)
```

Because the two corners are measured directly, a servo mounted "backwards" simply ends up with a larger number on one side, and no direction flipping is needed. The four values are saved to `calibration.json` next to the script and loaded automatically on every run.

### Calibration steps

1. Run the tracker and press go twice so the turret is LIVE (green LED).
2. Click the preview window so it receives key presses, then press `k`. Yellow brackets appear in the top-left and bottom-right corners.
3. Use `a`/`d` and `w`/`s` to aim the barrel at whatever is shown in the **top-left** corner, then press `t`.
4. Aim at whatever is shown in the **bottom-right** corner, then press `b`.
5. Press `k` to return to tracking.

Calibrate with the target at the distance you will actually use. A laser pointer taped along the barrel makes it easy to see where the turret is aiming. After calibrating, do not move the camera or turret, or tilt the laptop screen.

### Keys

| Key | Action |
|---|---|
| Mouse click | Sample the target color |
| `k` | Enter / leave calibration mode (firing is disabled while calibrating) |
| `a` / `d` | Nudge pan (calibration mode only) |
| `w` / `s` | Nudge tilt (calibration mode only) |
| `+` / `-` | Larger / smaller nudge step (calibration mode only) |
| `t` | Save the current aim as the top-left corner |
| `b` | Save the current aim as the bottom-right corner |
| `q` | Quit |

The preview overlay shows the current state, link status, pan and tilt angles, how long the target has been still, processing time, and the saved calibration. In calibration mode it also warns when the aim is at a software travel limit.

## Manual Demo Mode

A separate firmware, the manual demo `main.cpp`, runs the turret without the laptop camera, which makes a reliable backup for demonstrations. Keep it in its own Mbed Studio project and flash it in place of the tracking firmware. It uses the same wiring.

Open a serial terminal at 115200 baud:

| Control | Action |
|---|---|
| `a` / `d`, `w` / `s` | Pan, tilt |
| `c` | Center pan and tilt |
| `+` / `-` | Larger / smaller step |
| Blue USER button or `x` | Arm / disarm |
| D2 button or `f` | Fire (only when armed) |

LEDs: red = SAFE (fire ignored, cock the blaster here), green = ARMED, yellow = FIRING. After each shot it returns to SAFE, so the blaster must be re-cocked and re-armed before the next one.

## Safety Features

- **Fire is opt-in.** The script never fires unless started with `--fire`, and never while in calibration mode.
- **State-gated firing.** The Nucleo accepts a fire request only in LIVE, with an aim packet received in the last 500 ms.
- **Link watchdog.** If no aim packet arrives for 500 ms in LIVE, the system stops and drops to HALT.
- **Abort button.** The on-board USER button forces HALT from any state and returns the trigger to rest immediately.
- **Self-timed trigger.** The pull and release sequence runs on the Nucleo's own timing, so a crashed laptop script cannot leave the trigger held.
- **Travel limits.** Pan and tilt are clamped on the microcontroller (not just in Python), and movement is slew-limited to 2° per 20 ms.
- **Quiet start.** No pan/tilt pulses are sent until the first READY, and the trigger servo is sent straight to rest at boot, so it can never start up pulling the trigger. The Nucleo is powered before the servo supplies so every servo wakes up to a valid signal.
- **Hardware.** Keep the servo supplies' plugs within easy reach, since unplugging servo power is the true emergency stop.

**Always** keep the blaster pointed at a safe direction, wear eye protection, keep people out of the firing area, aim at targets rather than people's faces, and test the trigger mechanism without darts loaded before the first live run.

## Configuration Reference

| Setting | Location | Default |
|---|---|---|
| Home position | `main.cpp` `HOME_PAN` / `HOME_TILT`, and `tracker_corners.py` | 90°, 90° (1500 µs) |
| Pan limits | `main.cpp` `PAN_MIN` / `PAN_MAX`, and `tracker_corners.py` | 45-135° (1050-1950 µs) |
| Tilt limits | `main.cpp` `TILT_MIN` / `TILT_MAX`, and `tracker_corners.py` | 65-115° (1250-1750 µs) |
| Angle to pulse mapping | `main.cpp` `PULSE_MIN_US` / `PULSE_MAX_US` | 600 µs (0°) to 2400 µs (180°) |
| Trigger rest / pull | `main.cpp` `TRIGGER_REST_US` / `TRIGGER_PULL_US` | 1500 / 1000 µs |
| Trigger hold | `main.cpp` `TRIGGER_HOLD_MS` | 300 ms |
| Fire sequence length | `main.cpp` `FIRE_MS` | 1500 ms |
| Servo slew rate | `main.cpp` `MAX_STEP_DEG` | 2° per 20 ms |
| Watchdog timeout | `main.cpp` `WATCHDOG_MS` | 500 ms |
| Calibration corners | `calibration.json` (written by `t` / `b`) | defaults in `DEFAULT_CALIBRATION` |
| Target color | `tracker_corners.py` `HSV_LO` / `HSV_HI` (or click in the preview) | bright green |
| Minimum target size | `tracker_corners.py` `MIN_AREA` | 150 px |
| Tracking smoothing | `tracker_corners.py` `SMOOTH` | 0.4 (higher = snappier) |
| Deadband | `tracker_corners.py` `DEADBAND_DEG` | 0.5° |
| Stationary hold time | `tracker_corners.py` `HOLD_S` | 1.5 s |
| Stationary tolerance | `tracker_corners.py` `STILL_DEG` | 2.0° |

The limits in the firmware and the script must stay consistent. Widen them only after confirming the bracket's real mechanical limits.

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `could not open port 'COM5'`, access denied | Another program holds the port. Close the serial monitor in Mbed Studio, other terminal programs, or a leftover Python process, or re-plug the USB cable. |
| `No module named 'cv2'` | Run with the virtual environment's Python (the terminal prompt should show `(.venv)`), not the system or WSL Python, and install the dependencies. |
| Script cannot see the camera or port | Run from Windows (PowerShell or the PyCharm terminal), not from WSL. |
| Camera preview is black or opens the wrong camera | Pass `--camera 1` (or 0), or disable other cameras in Windows settings. |
| Preview window is too large | Drag its edges to resize, or pass a smaller `--width` and `--height`. |
| Turret moves the wrong way or aims at the wrong spot | Recalibrate (`k`, `t`, `b`, `k`). The two corners set both direction and range. |
| Aim is right at one distance but off at others | The camera and turret see the target from different positions (parallax). Calibrate at the demo distance, and place the camera as close to the pan pivot as possible. |
| "At a software limit" while calibrating | That corner is outside the travel limits. Move the camera back for a narrower view, or widen the limits in both files after checking the bracket. |
| A servo goes limp or ignores commands while LIVE | Its ground jumper is not on the same rail (or rail half) as the Nucleo GND. Move it next to a ground that works. If it never twitches when its supply is plugged in, check the supply and its solder joints. |
| Servos jitter at rest | Check ground connections, and raise `DEADBAND_DEG` or lower `SMOOTH` in `tracker_corners.py`. |
| Tracking feels sluggish | Raise `SMOOTH` (for example 0.6). |
| System drops to HALT by itself | The 500 ms link watchdog tripped. Check the USB cable and that the script is still running. |
| Nucleo resets or a servo stutters when servos move | A 2 A supply is sagging during a current spike. Keep the trigger pull no further than needed and check the ground joints. A 470-1000 µF capacitor across a supply's leads at the servo is an optional fix. |
| Trigger does not fire reliably | Increase the pull slightly (lower `TRIGGER_PULL_US`), use non-stretchy string, and secure the knots. Do not pull far past the trigger's click, or the servo stalls. |
| Wrong target is tracked | Click the center of the target again in good lighting, remove other objects of the same color from view, or choose a more saturated color. |


Developed by Justin Lapoirie, Wesley Loewenberg, Ian Lindsey
