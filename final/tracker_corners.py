#!/usr/bin/env python3
"""Stationary webcam -> colour-blob tracker -> Nucleo -> pan/tilt servos.

Same as tracker_test2.py, but calibrated with the two-corner method:
you aim the barrel at the spot shown in the TOP-LEFT corner of the camera
view, then at the spot shown in the BOTTOM-RIGHT corner. Every pixel in
between is mapped to a servo angle with a straight-line map (like Arduino's
map()). The two corners are saved to calibration.json, so you only do this
once per setup.

Usage:
  python tracker_corners.py --list
  python tracker_corners.py --port COM5 --sweep   # servo test, no camera
  python tracker_corners.py --port COM5           # track the target
  python tracker_corners.py --port COM5 --fire    # also fire (real trigger servo)

Preview-window keys:
  click   sample the target colour
  k       enter / leave calibration mode
  q       quit

Calibration mode keys (turret must be LIVE, green LED):
  a / d   nudge pan            w / s   nudge tilt
  + / -   bigger / smaller nudge step
  t       save aim as TOP-LEFT corner
  b       save aim as BOTTOM-RIGHT corner
"""
import argparse
import json
import math
import os
import platform
import threading
import time

import cv2
import numpy as np
import serial
from serial.tools import list_ports

BAUD = 115200
HSV_LO, HSV_HI = [35, 100, 100], [85, 255, 255]  # default: bright green
MIN_AREA = 150

# Must match the firmware (it clamps to these as well).
HOME_PAN, HOME_TILT = 90.0, 90.0
PAN_MIN, PAN_MAX = 45.0, 135.0
TILT_MIN, TILT_MAX = 65.0, 115.0

SMOOTH = 0.4          # 0..1, higher = snappier
DEADBAND_DEG = 0.5    # ignore target changes smaller than this (stops servo buzz)
STILL_DEG, HOLD_S = 2.0, 1.5

# ---------------- Two-corner calibration ----------------
# Saved next to this script, so it is found no matter where you run it from.
CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "calibration.json")

# Starting guess until you calibrate (video is mirrored, selfie mode):
# image left = pan 55, image right = pan 125, image top = tilt 65, bottom = tilt 115.
DEFAULT_CALIBRATION = dict(pan_left=55.0, pan_right=125.0,
                           tilt_top=65.0, tilt_bottom=115.0)


def load_calibration():
    if os.path.exists(CALIBRATION_FILE):
        with open(CALIBRATION_FILE) as calibration_file:
            calibration = json.load(calibration_file)
        print("Loaded calibration:", calibration)
        return calibration
    print("No calibration.json yet, using defaults. Press k to calibrate.")
    return dict(DEFAULT_CALIBRATION)


def save_calibration(calibration):
    with open(CALIBRATION_FILE, "w") as calibration_file:
        json.dump(calibration, calibration_file, indent=2)
    print("Saved calibration:", calibration)


def pixel_to_angles(pixel_x, pixel_y, frame_width, frame_height, calibration):
    """Straight-line map from a pixel to servo angles.

    At pixel_x = 0 this gives pan_left, at pixel_x = frame_width it gives
    pan_right, and everything in between is proportional. The same goes for
    tilt. Because left/right can be either bigger or smaller numbers, this also
    handles servos that are mounted 'backwards'. No direction flipping needed.
    """
    pan = calibration["pan_left"] + (pixel_x / frame_width) * (
        calibration["pan_right"] - calibration["pan_left"])
    tilt = calibration["tilt_top"] + (pixel_y / frame_height) * (
        calibration["tilt_bottom"] - calibration["tilt_top"])
    return clamp(pan, PAN_MIN, PAN_MAX), clamp(tilt, TILT_MIN, TILT_MAX)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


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
        self.state, self.pan, self.tilt, self.last_rx = "?", HOME_PAN, HOME_TILT, 0.0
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
                    self.pan, self.tilt = float(p[2]), float(p[3])
                    self.state = p[1]
                    self.last_rx = time.time()
                except ValueError:
                    pass
            elif p[0] == "E":
                print("Nucleo event:", line)

    def alive(self):
        return time.time() - self.last_rx < 0.5

    def aim(self, pan, tilt):
        self.ser.write(("A,%.1f,%.1f\n" % (pan, tilt)).encode())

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
    print("Sweep mode: press the go button twice to enter LIVE. The turret will sweep slowly.")
    t0 = time.time()
    while True:
        if link.state == "LIVE":
            t = time.time() - t0
            link.aim(HOME_PAN + 25 * math.sin(0.8 * t), HOME_TILT + 15 * math.sin(0.5 * t))
        time.sleep(0.033)


def draw_corner_marks(frame, frame_width, frame_height):
    """Yellow brackets in the two corners you aim at during calibration."""
    yellow, size = (0, 255, 255), 30
    right, bottom = frame_width - 1, frame_height - 1
    cv2.line(frame, (0, 0), (size, 0), yellow, 3)
    cv2.line(frame, (0, 0), (0, size), yellow, 3)
    cv2.line(frame, (right, bottom), (right - size, bottom), yellow, 3)
    cv2.line(frame, (right, bottom), (right, bottom - size), yellow, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=640, help="processing/preview width")
    ap.add_argument("--height", type=int, default=480, help="processing/preview height")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--sweep", action="store_true", help="servo test, no camera")
    ap.add_argument("--fire", action="store_true",
                    help="send the fire command after the target holds still")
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

    calibration = load_calibration()
    calibrating = False
    nudge_step = 0.5  # degrees per key press in calibration mode

    cam = Camera(args.camera, args.width, args.height)
    rng = {"lo": np.array(HSV_LO), "hi": np.array(HSV_HI), "hsv": None}
    cv2.namedWindow("tracker", cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow("tracker", args.width, args.height)
    cv2.setMouseCallback("tracker", on_mouse, rng)

    n, prev_state = 0, None
    pan, tilt = HOME_PAN, HOME_TILT
    still_t0 = anchor = None

    while True:
        frame, n, t_cap = cam.next(n)
        # Some drivers ignore the requested size, so downscale in software.
        if frame.shape[1] != args.width or frame.shape[0] != args.height:
            frame = cv2.resize(frame, (args.width, args.height), interpolation=cv2.INTER_AREA)
        # Selfie mode: mirror left/right BEFORE any processing, so tracking,
        # calibration and the preview all agree on which way is left.
        frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        rng["hsv"] = hsv
        tgt = find_target(hsv, rng)
        state = link.state

        if state != prev_state:
            print("State:", state)
            prev_state = state
            if state == "LIVE":  # start from where the Nucleo says the turret is
                pan, tilt = link.pan, link.tilt
            still_t0 = anchor = None

        # In calibration mode the keys aim the turret, so ignore the target.
        if tgt and not calibrating:
            tp, tt = pixel_to_angles(tgt[0], tgt[1], w, h, calibration)
            if abs(tp - pan) > DEADBAND_DEG:
                pan += SMOOTH * (tp - pan)
            if abs(tt - tilt) > DEADBAND_DEG:
                tilt += SMOOTH * (tt - tilt)

        hold = 0.0
        if state == "LIVE":
            link.aim(pan, tilt)  # every frame; doubles as the heartbeat
            now = time.time()
            if tgt and not calibrating:
                if (anchor is None or abs(pan - anchor[0]) > STILL_DEG
                        or abs(tilt - anchor[1]) > STILL_DEG):
                    anchor, still_t0 = (pan, tilt), now
                hold = now - still_t0
                if args.fire and hold >= HOLD_S:
                    link.fire()
                    anchor = still_t0 = None
            else:
                anchor = still_t0 = None
        latency_ms = (time.perf_counter() - t_cap) * 1000

        # Preview overlay
        cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
        if tgt and not calibrating:
            cv2.circle(frame, (int(tgt[0]), int(tgt[1])), 10, (0, 0, 255), 2)
        l1 = "%s  link:%s  pan %.1f tilt %.1f  still %.1fs  proc %.0fms%s" % (
            state, "OK" if link.alive() else "DOWN", pan, tilt, hold, latency_ms,
            "" if args.fire else "  [no-fire]")
        l2 = "cal: pan %.1f..%.1f  tilt %.1f..%.1f" % (
            calibration["pan_left"], calibration["pan_right"],
            calibration["tilt_top"], calibration["tilt_bottom"])
        cv2.putText(frame, l1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.putText(frame, l2, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        if calibrating:
            draw_corner_marks(frame, w, h)
            l3 = "CALIBRATING  a/d w/s nudge (step %.1f)  t=top-left  b=bottom-right  k=done" % nudge_step
            cv2.putText(frame, l3, (8, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
            if state != "LIVE":
                cv2.putText(frame, "Press go twice (LIVE) so the turret can move", (8, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
            if pan in (PAN_MIN, PAN_MAX) or tilt in (TILT_MIN, TILT_MAX):
                cv2.putText(frame, "At a software limit (see PAN/TILT_MIN/MAX)", (8, 100),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        cv2.imshow("tracker", frame)

        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        elif k == ord("k"):
            calibrating = not calibrating
            print("Calibration mode", "ON" if calibrating else "OFF")
        elif calibrating:
            if k == ord("a"):
                pan = clamp(pan - nudge_step, PAN_MIN, PAN_MAX)
            elif k == ord("d"):
                pan = clamp(pan + nudge_step, PAN_MIN, PAN_MAX)
            elif k == ord("w"):
                tilt = clamp(tilt - nudge_step, TILT_MIN, TILT_MAX)
            elif k == ord("s"):
                tilt = clamp(tilt + nudge_step, TILT_MIN, TILT_MAX)
            elif k in (ord("+"), ord("=")):
                nudge_step = min(nudge_step * 2, 8.0)
            elif k == ord("-"):
                nudge_step = max(nudge_step / 2, 0.1)
            elif k == ord("t"):
                calibration["pan_left"], calibration["tilt_top"] = round(pan, 1), round(tilt, 1)
                save_calibration(calibration)
            elif k == ord("b"):
                calibration["pan_right"], calibration["tilt_bottom"] = round(pan, 1), round(tilt, 1)
                save_calibration(calibration)

    cv2.destroyAllWindows()
    print("Script closed: the Nucleo will drop to HALT within 0.5 s.")


if __name__ == "__main__":
    main()
