#!/usr/bin/env python3
"""motionTracker.py -- stationary C920 -> colour-blob tracker -> Nucleo -> pan/tilt/trigger.

Pan and tilt are commanded as servo pulse widths in microseconds (1500 = center), the
same units as the servo test program. The camera is fixed in front of the turret, so
the target's image position maps straight to a pan/tilt pulse width. Because the camera
and the turret are not at the same spot, calibrate the mapping live with the keys below.

Usage:
  python motionTracker.py --list
  python motionTracker.py --port COM3 --sweep   # slow servo test, no camera
  python motionTracker.py --port COM3           # track (the trigger is never fired)
  python motionTracker.py --port COM3 --fire    # also allow firing (auto and the F key)

Keys in the preview window:
  w a s d   manual aim. Overrides tracking, and tracking resumes after 3 s with no key.
  + / -     bigger / smaller manual step
  j / l     pan trim  -10 / +10 us          i / k   tilt trim  -10 / +10 us
  z / x     shrink / grow the tracking range (gain), both axes
  1 / 2     flip pan / tilt direction       c       reset trims, gain and directions
  f         fire (only with --fire, and only while the Nucleo is LIVE)
  q         quit (prints the calibration values)
  click     sample the target colour
"""
import argparse
import math
import platform
import threading
import time

import cv2
import numpy as np
import serial
from serial.tools import list_ports

BAUD = 115200
HSV_LO, HSV_HI = [35, 100, 100], [85, 255, 255]  # default target: bright green
MIN_AREA = 150

# Pulse widths in microseconds. These must match RobotTurret.cpp (the Nucleo also clamps).
CENTER_US = 1500
PAN_MIN_US, PAN_MAX_US = 1000, 2000
TILT_MIN_US, TILT_MAX_US = 1300, 1700

SMOOTH = 0.4            # 0..1, higher = snappier
DEADBAND_US = 6         # ignore target changes smaller than this (stops servo buzz)
STILL_US, HOLD_S = 25, 1.5   # auto-fire when still within 25 us for 1.5 s
MANUAL_HOLD_S = 3.0     # seconds without a WASD key before tracking resumes
MANUAL_STEP_US = 20     # pulse change per WASD key event
TRIM_STEP_US = 10

# Live-tunable calibration. Ranges are the pulse change at the image edge.
# Directions follow the manual keys: a larger pan pulse = right, a larger tilt pulse = down.
cfg = dict(pan_range=350.0, tilt_range=200.0, pan_trim=0.0, tilt_trim=0.0,
           sign_pan=+1, sign_tilt=+1)
CFG_DEFAULT = dict(cfg)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Aimer:
    """Holds the commanded pan/tilt pulse widths and merges tracking with manual control."""

    def __init__(self):
        self.pan = self.tilt = float(CENTER_US)
        self.manual_until = 0.0
        self.manual_step = MANUAL_STEP_US

    def sync(self, pan, tilt):
        self.pan, self.tilt = float(pan), float(tilt)

    def manual_active(self, now):
        return now < self.manual_until

    def manual_left(self, now):
        return max(0.0, self.manual_until - now)

    def manual_key(self, ch, now):
        dx, dy = {"a": (-1, 0), "d": (1, 0), "w": (0, -1), "s": (0, 1)}[ch]
        self.pan = clamp(self.pan + dx * self.manual_step, PAN_MIN_US, PAN_MAX_US)
        self.tilt = clamp(self.tilt + dy * self.manual_step, TILT_MIN_US, TILT_MAX_US)
        self.manual_until = now + MANUAL_HOLD_S

    def track(self, tgt, w, h, now):
        """Follow the target unless a manual key was pressed in the last 3 s."""
        if tgt is None or self.manual_active(now):
            return
        nx = (tgt[0] - w / 2) / (w / 2)   # -1 (left edge) .. +1 (right edge)
        ny = (tgt[1] - h / 2) / (h / 2)   # -1 (top edge)  .. +1 (bottom edge)
        tp = clamp(CENTER_US + cfg["pan_trim"] + cfg["sign_pan"] * nx * cfg["pan_range"],
                   PAN_MIN_US, PAN_MAX_US)
        tt = clamp(CENTER_US + cfg["tilt_trim"] + cfg["sign_tilt"] * ny * cfg["tilt_range"],
                   TILT_MIN_US, TILT_MAX_US)
        if abs(tp - self.pan) > DEADBAND_US:
            self.pan += SMOOTH * (tp - self.pan)
        if abs(tt - self.tilt) > DEADBAND_US:
            self.tilt += SMOOTH * (tt - self.tilt)


class Camera:
    """Reads in a thread and keeps only the newest frame (no stale-buffer lag)."""

    def __init__(self, idx, width, height):
        sysname = platform.system()
        backend = (cv2.CAP_DSHOW if sysname == "Windows"
                   else cv2.CAP_V4L2 if sysname == "Linux" else cv2.CAP_ANY)
        self.cap = cv2.VideoCapture(idx, backend)
        if not self.cap.isOpened():
            raise SystemExit("Could not open camera %d" % idx)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.frame, self.n, self.t = None, 0, 0.0
        self.cond = threading.Condition()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            ok, f = self.cap.read()
            if ok:
                with self.cond:
                    self.frame, self.t = f, time.perf_counter()
                    self.n += 1
                    self.cond.notify_all()

    def next(self, last_n):
        with self.cond:
            self.cond.wait_for(lambda: self.n != last_n)
            return self.frame, self.n, self.t


class Link:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.state, self.pan, self.tilt, self.last_rx = "?", CENTER_US, CENTER_US, 0.0
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while True:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
            except serial.SerialException:
                time.sleep(0.1)
                continue
            p = line.split(",")
            if p[0] == "S" and len(p) == 4:
                try:
                    self.pan, self.tilt = int(p[2]), int(p[3])
                    self.state = p[1]
                    self.last_rx = time.time()
                except ValueError:
                    pass
            elif p[0] == "E":
                print("Nucleo event:", line)

    def alive(self):
        return time.time() - self.last_rx < 0.5

    def aim(self, pan, tilt):
        self.ser.write(("A,%d,%d\n" % (round(pan), round(tilt))).encode())

    def fire(self):
        self.ser.write(b"F\n")


def find_target(hsv, rng):
    mask = cv2.inRange(hsv, rng["lo"], rng["hi"])
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(c) < MIN_AREA:
        return None
    m = cv2.moments(c)
    return m["m10"] / m["m00"], m["m01"] / m["m00"]


def on_mouse(event, x, y, flags, rng):
    if event == cv2.EVENT_LBUTTONDOWN and rng["hsv"] is not None:
        h, s, v = [int(i) for i in rng["hsv"][y, x]]
        rng["lo"] = np.array([max(0, h - 10), max(40, s - 70), max(40, v - 70)])
        rng["hi"] = np.array([min(179, h + 10), 255, 255])
        print("Target colour set: HSV", (h, s, v))


def run_sweep(link):
    print("Sweep mode: press the go button twice to enter LIVE. The turret sweeps slowly.")
    t0 = time.time()
    while True:
        if link.state == "LIVE":
            t = time.time() - t0
            link.aim(CENTER_US + 300 * math.sin(0.8 * t), CENTER_US + 120 * math.sin(0.5 * t))
        time.sleep(0.033)


def handle_calibration_key(ch, aimer):
    if ch == "j":
        cfg["pan_trim"] -= TRIM_STEP_US
    elif ch == "l":
        cfg["pan_trim"] += TRIM_STEP_US
    elif ch == "i":
        cfg["tilt_trim"] -= TRIM_STEP_US
    elif ch == "k":
        cfg["tilt_trim"] += TRIM_STEP_US
    elif ch == "z":
        cfg["pan_range"] *= 0.95
        cfg["tilt_range"] *= 0.95
    elif ch == "x":
        cfg["pan_range"] *= 1.05
        cfg["tilt_range"] *= 1.05
    elif ch == "1":
        cfg["sign_pan"] *= -1
    elif ch == "2":
        cfg["sign_tilt"] *= -1
    elif ch == "c":
        cfg.update(CFG_DEFAULT)
    elif ch in ("+", "="):
        aimer.manual_step = min(100, aimer.manual_step * 2)
    elif ch == "-":
        aimer.manual_step = max(5, aimer.manual_step // 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=640, help="processing/preview width")
    ap.add_argument("--height", type=int, default=480, help="processing/preview height")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--sweep", action="store_true", help="servo test, no camera")
    ap.add_argument("--fire", action="store_true",
                    help="allow firing: auto-fire when the target holds still, plus the F key")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return
    if not args.port:
        ap.error("--port is required (use --list to find it)")

    link = Link(args.port)
    if args.sweep:
        run_sweep(link)
        return

    cam = Camera(args.camera, args.width, args.height)
    rng = {"lo": np.array(HSV_LO), "hi": np.array(HSV_HI), "hsv": None}
    cv2.namedWindow("tracker", cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow("tracker", args.width, args.height)
    cv2.setMouseCallback("tracker", on_mouse, rng)

    aimer = Aimer()
    n, prev_state = 0, None
    still_t0 = anchor = None

    while True:
        frame, n, t_cap = cam.next(n)
        # Some drivers ignore the requested size, so downscale in software.
        if frame.shape[1] != args.width or frame.shape[0] != args.height:
            frame = cv2.resize(frame, (args.width, args.height), interpolation=cv2.INTER_AREA)
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        rng["hsv"] = hsv
        tgt = find_target(hsv, rng)
        state = link.state
        now = time.time()

        if state != prev_state:
            print("State:", state)
            prev_state = state
            if state == "LIVE":  # start from where the Nucleo says the turret is
                aimer.sync(link.pan, link.tilt)
                aimer.manual_until = 0.0
            still_t0 = anchor = None

        aimer.track(tgt, w, h, now)
        manual = aimer.manual_active(now)

        hold = 0.0
        if state == "LIVE":
            link.aim(aimer.pan, aimer.tilt)  # every frame; doubles as the heartbeat
            if tgt and not manual:
                if (anchor is None or abs(aimer.pan - anchor[0]) > STILL_US
                        or abs(aimer.tilt - anchor[1]) > STILL_US):
                    anchor, still_t0 = (aimer.pan, aimer.tilt), now
                hold = now - still_t0
                if args.fire and hold >= HOLD_S:
                    link.fire()
                    anchor = still_t0 = None
            else:
                anchor = still_t0 = None
        latency_ms = (time.perf_counter() - t_cap) * 1000

        # Preview overlay
        cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
        if tgt:
            cv2.circle(frame, (int(tgt[0]), int(tgt[1])), 10, (0, 0, 255), 2)
        mode = "MANUAL %.1fs" % aimer.manual_left(now) if manual else "TRACK"
        l1 = "%s  %s  link:%s  pan %d tilt %d  still %.1fs  proc %.0fms" % (
            state, mode, "OK" if link.alive() else "DOWN", aimer.pan, aimer.tilt, hold, latency_ms)
        l2 = "trim %+.0f/%+.0f  range %.0f/%.0f  sign %+d/%+d  step %d  %s" % (
            cfg["pan_trim"], cfg["tilt_trim"], cfg["pan_range"], cfg["tilt_range"],
            cfg["sign_pan"], cfg["sign_tilt"], aimer.manual_step,
            "FIRE ENABLED" if args.fire else "no-fire")
        cv2.putText(frame, l1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.putText(frame, l2, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.imshow("tracker", frame)

        k = cv2.waitKey(1) & 0xFF
        if k == 255:
            continue
        ch = chr(k).lower()
        if ch == "q":
            break
        if ch in "wasd" and state == "LIVE":   # manual aim only while the turret is live
            aimer.manual_key(ch, time.time())
        elif ch == "f" and args.fire and state == "LIVE":
            link.fire()
        else:
            handle_calibration_key(ch, aimer)

    cv2.destroyAllWindows()
    print("\nCalibration to copy into the script's cfg dict:")
    print(cfg)
    print("Script closed: the Nucleo will drop to HALT within 0.5 s.")


if __name__ == "__main__":
    main()
