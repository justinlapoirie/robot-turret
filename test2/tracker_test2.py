#!/usr/bin/env python3
"""Stationary C920 -> colour-blob tracker -> Nucleo -> pan/tilt servos.

The camera stays fixed (below and in front of the turret), so image position maps
directly to an absolute servo angle. Because the camera and the turret are not at
the same spot, you calibrate that mapping live with the keys below.

Usage:
  python tracker_test2.py --list
  python tracker_test2.py --port COM3 --sweep   # servo test, no camera
  python tracker_test2.py --port COM3           # track the target
  python tracker_test2.py --port COM3 --fire    # also send the (simulated) fire command

Preview-window keys:
  click   sample the target colour        q   quit (prints calibration values)
  a / d   pan trim  -0.5 / +0.5 deg       w / s   tilt trim +0.5 / -0.5 deg
  z / x   shrink / grow the angle range (gain), both axes
  1 / 2   flip pan / tilt direction       c   reset trims and gain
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
HSV_LO, HSV_HI = [35, 100, 100], [85, 255, 255]  # default: bright green
MIN_AREA = 150

# Must match the firmware (it clamps to these as well).
HOME_PAN, HOME_TILT = 90.0, 90.0
PAN_MIN, PAN_MAX = 45.0, 135.0
TILT_MIN, TILT_MAX = 65.0, 115.0

SMOOTH = 0.4          # 0..1, higher = snappier
DEADBAND_DEG = 0.5    # ignore target changes smaller than this (stops servo buzz)
STILL_DEG, HOLD_S = 2.0, 1.5

# Live-tunable calibration. Ranges are the angle change at the image edge.
cfg = dict(pan_range=35.0, tilt_range=25.0, pan_trim=0.0, tilt_trim=0.0,
           sign_pan=+1, sign_tilt=-1)
CFG_DEFAULT = dict(cfg)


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


def handle_key(k):
    if k == ord("a"):
        cfg["pan_trim"] -= 0.5
    elif k == ord("d"):
        cfg["pan_trim"] += 0.5
    elif k == ord("w"):
        cfg["tilt_trim"] += 0.5
    elif k == ord("s"):
        cfg["tilt_trim"] -= 0.5
    elif k == ord("z"):
        cfg["pan_range"] *= 0.95
        cfg["tilt_range"] *= 0.95
    elif k == ord("x"):
        cfg["pan_range"] *= 1.05
        cfg["tilt_range"] *= 1.05
    elif k == ord("1"):
        cfg["sign_pan"] *= -1
    elif k == ord("2"):
        cfg["sign_tilt"] *= -1
    elif k == ord("c"):
        cfg.update(CFG_DEFAULT)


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

        if tgt:
            nx = (tgt[0] - w / 2) / (w / 2)   # -1 (left edge) .. +1 (right edge)
            ny = (tgt[1] - h / 2) / (h / 2)   # -1 (top edge)  .. +1 (bottom edge)
            tp = clamp(HOME_PAN + cfg["pan_trim"] + cfg["sign_pan"] * nx * cfg["pan_range"],
                       PAN_MIN, PAN_MAX)
            tt = clamp(HOME_TILT + cfg["tilt_trim"] + cfg["sign_tilt"] * ny * cfg["tilt_range"],
                       TILT_MIN, TILT_MAX)
            if abs(tp - pan) > DEADBAND_DEG:
                pan += SMOOTH * (tp - pan)
            if abs(tt - tilt) > DEADBAND_DEG:
                tilt += SMOOTH * (tt - tilt)

        hold = 0.0
        if state == "LIVE":
            link.aim(pan, tilt)  # every frame; doubles as the heartbeat
            now = time.time()
            if tgt:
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
        if tgt:
            cv2.circle(frame, (int(tgt[0]), int(tgt[1])), 10, (0, 0, 255), 2)
        l1 = "%s  link:%s  pan %.1f tilt %.1f  still %.1fs  proc %.0fms%s" % (
            state, "OK" if link.alive() else "DOWN", pan, tilt, hold, latency_ms,
            "" if args.fire else "  [no-fire]")
        l2 = "trim %+.1f/%+.1f  range %.1f/%.1f  sign %+d/%+d" % (
            cfg["pan_trim"], cfg["tilt_trim"], cfg["pan_range"], cfg["tilt_range"],
            cfg["sign_pan"], cfg["sign_tilt"])
        cv2.putText(frame, l1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.putText(frame, l2, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.imshow("tracker", frame)

        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        handle_key(k)

    cv2.destroyAllWindows()
    print("\nCalibration to copy into the script's cfg dict:")
    print(cfg)
    print("Script closed: the Nucleo will drop to HALT within 0.5 s.")


if __name__ == "__main__":
    main()
