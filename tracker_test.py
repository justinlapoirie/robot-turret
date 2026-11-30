#prototype motion tracker
# gets data from stationary camera, sends positional data via usb link to nucleo board
# nucleo board sends system state back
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
PAN_RANGE = TILT_RANGE = 90.0  # +/- degrees at the image edge
SIGN_PAN, SIGN_TILT = +1, -1   # target right -> pan up, target up -> tilt up
SMOOTH = 0.5                   # 0..1, higher = snappier
STILL_DEG, HOLD_S = 2.0, 1.5   # fire when angles stay within 2 deg for 1.5 s


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Camera:
    """Reads in a thread and keeps only the newest frame (no stale-buffer lag)."""

    def __init__(self, idx):
        sysname = platform.system()
        backend = (cv2.CAP_DSHOW if sysname == "Windows"
                   else cv2.CAP_V4L2 if sysname == "Linux" else cv2.CAP_ANY)
        self.cap = cv2.VideoCapture(idx, backend)
        if not self.cap.isOpened():
            raise SystemExit("Could not open camera %d" % idx)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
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
        self.state, self.pan, self.tilt, self.last_rx = "?", 90.0, 90.0, 0.0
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
    print("Sweep mode: press the go button twice on the breadboard to enter LIVE.")
    t0 = time.time()
    while True:
        if link.state == "LIVE":
            t = time.time() - t0
            link.aim(90 + 80 * math.sin(t), 90 + 80 * math.sin(0.6 * t))
        time.sleep(0.033)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--sweep", action="store_true")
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

    cam = Camera(args.camera)
    rng = {"lo": np.array(HSV_LO), "hi": np.array(HSV_HI), "hsv": None}
    cv2.namedWindow("tracker")
    cv2.setMouseCallback("tracker", on_mouse, rng)

    n, prev_state = 0, None
    pan = tilt = 90.0
    still_t0 = anchor = None

    while True:
        frame, n, t_cap = cam.next(n)
        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        rng["hsv"] = hsv
        tgt = find_target(hsv, rng)
        state = link.state

        if state != prev_state:
            print("State:", state)
            prev_state = state
            if state == "LIVE":  # sync from the Nucleo's reported angles
                pan, tilt = link.pan, link.tilt
            still_t0 = anchor = None

        if tgt:
            tp = clamp(90 + SIGN_PAN * (tgt[0] - w / 2) / (w / 2) * PAN_RANGE, 0, 180)
            tt = clamp(90 + SIGN_TILT * (tgt[1] - h / 2) / (h / 2) * TILT_RANGE, 0, 180)
            pan += SMOOTH * (tp - pan)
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
                if hold >= HOLD_S:
                    link.fire()
                    anchor = still_t0 = None
            else:
                anchor = still_t0 = None
        latency_ms = (time.perf_counter() - t_cap) * 1000

        # Preview overlay
        cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
        if tgt:
            cv2.circle(frame, (int(tgt[0]), int(tgt[1])), 10, (0, 0, 255), 2)
        txt = "%s  link:%s  pan %.1f tilt %.1f  hold %.1fs  proc %.1fms" % (
            state, "OK" if link.alive() else "DOWN", pan, tilt, hold, latency_ms)
        cv2.putText(frame, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.imshow("tracker", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
