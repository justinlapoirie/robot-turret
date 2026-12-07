// RobotTurret.cpp -- Nucleo F401RE, Mbed OS 6.
// Pan / tilt / trigger MG996R servos, driven by commands from motionTracker.py.
// Only ONE file in the Mbed project may contain main(): remove or rename main.cpp
// and the servo test program before building this.
//
// Pins:
//   Pan servo signal      PA_0  (A0)
//   Tilt servo signal     PA_1  (A1)
//   Trigger servo signal  PB_10 (D6)
//   Red LED D5, Green LED D4, Blue LED D9   (state indicators)
//   D2 = "go" button to GND (internal pull-up)
//   Blue USER button on the Nucleo = abort -> HALT
//   Servos run from an EXTERNAL supply whose GND is tied to the Nucleo GND.
//
// States:
//   HALT   (red)   Reload and cock by hand. Trigger servo at REST. Pan/tilt hold position.
//   READY  (green) Pan/tilt slew to center. The go button is ignored until they arrive.
//   LIVE   (blue)  Aim packets move pan/tilt. A fire request is accepted.
//   FIRING (all LEDs blink) Trigger pulled, released, then back to HALT.
//
// Protocol (ASCII, newline terminated, pulse widths in microseconds):
//   laptop -> board:  A,<pan_us>,<tilt_us>   aim (also the heartbeat)
//                     F                      fire request
//   board  -> laptop: S,<STATE>,<pan_us>,<tilt_us>   status, 10 Hz and on every change
//                     E,<BOOT|WATCHDOG|REJECTED>     events

#include "mbed.h"
#include <chrono>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

using namespace std::chrono;

// ---------------- Tunables (pulse widths in microseconds) ----------------
const int CENTER_US = 1500;

// Software travel limits, enforced here as well as in Python. Pan uses the full
// range that was tested safe; tilt carries the blaster's weight, so it is narrower.
// Widen them only after checking the real mechanical limits of the bracket.
const int PAN_MIN_US = 1000, PAN_MAX_US = 2000;
const int TILT_MIN_US = 1300, TILT_MAX_US = 1700;

// Trigger servo: 1500 = arm just off the trigger, 1000 = squeezing it.
const int TRIGGER_REST_US = 1500;
const int TRIGGER_PULL_US = 1000;
const int PULL_HOLD_MS = 300;   // hold the squeeze long enough to release the dart
const int RELEASE_MS = 300;     // time to let go before going back to HALT

const int MAX_STEP_US = 20;     // pan/tilt slew per tick = 1000 us/s
const int SERVO_TICK_MS = 20;
const int WATCHDOG_MS = 500;    // no aim packet for this long in LIVE -> HALT
// -------------------------------------------------------------------------

BufferedSerial pc(USBTX, USBRX, 115200);
DigitalIn goBtn(D2, PullUp);
DigitalIn abortBtn(BUTTON1);  // active low
DigitalOut ledR(D5), ledG(D4), ledB(D9);
PwmOut panServo(PA_0);
PwmOut tiltServo(PA_1);
PwmOut triggerServo(PB_10);
Timer clk;

enum State { HALT, READY, LIVE, FIRING };
const char *NAMES[] = {"HALT", "READY", "LIVE", "FIRING"};

State state = HALT;
int curPan = CENTER_US, curTilt = CENTER_US;  // what is being sent to the servos
int tgtPan = CENTER_US, tgtTilt = CENTER_US;  // where we are slewing to
bool panTiltOn = false;                       // no pan/tilt pulses until the first READY
bool released = false;                        // trigger already let go in this FIRING
int lastAimMs = 0;
int fireStartMs = 0;

int nowMs() { return (int)duration_cast<milliseconds>(clk.elapsed_time()).count(); }

int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

void sendLine(const char *s) { pc.write(s, strlen(s)); }

void sendStatus() {
    char b[48];
    snprintf(b, sizeof b, "S,%s,%d,%d\n", NAMES[state], curPan, curTilt);
    sendLine(b);
}

void setTrigger(int us) { triggerServo.pulsewidth_us(us); }

void setState(State s) {
    state = s;
    if (s == HALT) {
        tgtPan = curPan;  // stop moving right where we are
        tgtTilt = curTilt;
        setTrigger(TRIGGER_REST_US);  // whatever happened, let go of the trigger
    }
    sendStatus();  // report immediately on every transition
}

void enablePanTilt() {
    panTiltOn = true;
    panServo.pulsewidth_us(curPan);
    tiltServo.pulsewidth_us(curTilt);
}

int stepToward(int cur, int tgt) { return cur + clampi(tgt - cur, -MAX_STEP_US, MAX_STEP_US); }

void servoTick() {
    if (!panTiltOn) return;
    curPan = stepToward(curPan, tgtPan);
    curTilt = stepToward(curTilt, tgtTilt);
    panServo.pulsewidth_us(curPan);
    tiltServo.pulsewidth_us(curTilt);
}

bool atHome() { return abs(curPan - CENTER_US) <= 1 && abs(curTilt - CENTER_US) <= 1; }

void updateLeds(int now) {
    bool blink = (((now - fireStartMs) / 150) % 2) == 0;
    switch (state) {
    case HALT:   ledR = 1; ledG = 0; ledB = 0; break;
    case READY:  ledR = 0; ledG = 1; ledB = 0; break;
    case LIVE:   ledR = 0; ledG = 0; ledB = 1; break;
    case FIRING: ledR = blink; ledG = blink; ledB = blink; break;
    }
}

void handleLine(char *l) {
    if (l[0] == 'A' && l[1] == ',') {
        if (state != LIVE) return;  // silently ignored outside LIVE
        char *end;
        long p = strtol(l + 2, &end, 10);
        if (*end != ',') { sendLine("E,REJECTED\n"); return; }
        long t = strtol(end + 1, &end, 10);
        if (*end != '\0' || p < 500 || p > 2500 || t < 500 || t > 2500) {  // garbage check
            sendLine("E,REJECTED\n");
            return;
        }
        tgtPan = clampi((int)p, PAN_MIN_US, PAN_MAX_US);  // travel limits enforced here too
        tgtTilt = clampi((int)t, TILT_MIN_US, TILT_MAX_US);
        lastAimMs = nowMs();
    } else if (l[0] == 'F' && l[1] == '\0') {
        int now = nowMs();
        if (state == LIVE && now - lastAimMs < WATCHDOG_MS) {  // only in LIVE, with a fresh heartbeat
            fireStartMs = now;
            released = false;
            setTrigger(TRIGGER_PULL_US);
            setState(FIRING);
        } else {
            sendLine("E,REJECTED\n");
        }
    } else {
        sendLine("E,REJECTED\n");
    }
}

void onGoPressed(int now) {
    if (state == HALT) {
        tgtPan = CENTER_US;
        tgtTilt = CENTER_US;
        if (!panTiltOn) enablePanTilt();
        setState(READY);
    } else if (state == READY && atHome()) {
        lastAimMs = now;
        setState(LIVE);
    }
}

int main() {
    clk.start();
    panServo.period_ms(20);  // servos expect a pulse every 20 ms
    tiltServo.period_ms(20);
    triggerServo.period_ms(20);
    panServo.pulsewidth_us(0);   // no pan/tilt pulses until the first READY
    tiltServo.pulsewidth_us(0);
    setTrigger(TRIGGER_REST_US);  // trigger arm always starts off the trigger
    sendLine("E,BOOT\n");

    char buf[32];
    int n = 0, lastStatusMs = 0, lastGoMs = 0, lastTickMs = 0;
    bool goPrev = false;

    while (true) {
        int now = nowMs();

        // Non-blocking serial line assembly
        char c;
        while (pc.readable() && pc.read(&c, 1) == 1) {
            if (c == '\n' || c == '\r') {
                if (n > 0) {
                    buf[n] = 0;
                    handleLine(buf);
                    n = 0;
                }
            } else if (n < (int)sizeof(buf) - 1) {
                buf[n++] = c;
            } else {
                n = 0;  // overflow: drop the partial line
            }
        }

        // Go button, with simple debounce
        bool go = !goBtn.read();
        if (go && !goPrev && now - lastGoMs > 50) {
            lastGoMs = now;
            onGoPressed(now);
        }
        goPrev = go;

        // Abort button: back to HALT from any state (also releases the trigger)
        if (!abortBtn.read() && state != HALT) {
            setState(HALT);
        }

        // Watchdog: no aim packet for too long -> hold position and go to HALT
        if (state == LIVE && now - lastAimMs > WATCHDOG_MS) {
            sendLine("E,WATCHDOG\n");
            setState(HALT);
        }

        // Fire sequence: pull, hold, release, then HALT. Runs on its own timing, so a
        // crashed laptop script can never leave the trigger held.
        if (state == FIRING) {
            int dt = now - fireStartMs;
            if (!released && dt >= PULL_HOLD_MS) {
                setTrigger(TRIGGER_REST_US);
                released = true;
            }
            if (dt >= PULL_HOLD_MS + RELEASE_MS) {
                setState(HALT);
            }
        }

        // Pan/tilt slew at 50 Hz
        if (now - lastTickMs >= SERVO_TICK_MS) {
            lastTickMs = now;
            servoTick();
        }

        // Periodic status at 10 Hz
        if (now - lastStatusMs >= 100) {
            lastStatusMs = now;
            sendStatus();
        }

        updateLeds(now);
        ThisThread::sleep_for(2ms);
    }
}
