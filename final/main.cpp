// Servo firmware: Nucleo F401RE, Mbed OS 6.
// Same state machine and ASCII protocol as the LED prototype. Drives the pan
// and tilt servos, plus a trigger servo that pulls a string on the Nerf trigger.
//
// Wiring:
//   D5 = red LED, D6 = green LED, D9 = blue LED  (state indicators, each with a 330 ohm resistor)
//   D2 = "go" button to GND (internal pull-up)
//   A0  = pan servo signal
//   A1  = tilt servo signal
//   D10 = trigger servo signal
//   Blue USER button on the Nucleo = abort -> HALT
//   Servos are powered from EXTERNAL supplies, with their GNDs tied to Nucleo GND.
//
// HALT   : red.   Servos hold their last position (output stays off until first READY).
// READY  : green. Servos slew to HOME. The go button is ignored until they arrive.
// LIVE   : blue.  Aim packets move the servos.
// FIRING : trigger servo pulls for TRIGGER_HOLD_MS, then releases. All LEDs blink
//          for FIRE_MS total, then HALT. Re-cock the blaster, then press go twice.

#include "mbed.h"
#include <chrono>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

using namespace std::chrono;

// ---------------- Tunables ----------------
const float HOME_PAN = 90.0f, HOME_TILT = 90.0f;

// Software travel limits in degrees. Start narrow, widen only after checking
// that nothing on the turret hits its mechanical stops.
const float PAN_MIN = 45.0f, PAN_MAX = 135.0f;
const float TILT_MIN = 65.0f, TILT_MAX = 115.0f;

// Pulse width that maps to 0 and 180 degrees. Angles are nominal: the real travel
// depends on the servo model, so rely on the limits above, not on these numbers.
const int PULSE_MIN_US = 600, PULSE_MAX_US = 2400;

const float MAX_STEP_DEG = 2.0f;  // slew limit per 20 ms tick = 100 deg/s
const int SERVO_TICK_MS = 20;
const int WATCHDOG_MS = 500;
const int FIRE_MS = 1500;

// Trigger servo, in microseconds (measured on our turret with the manual test).
// REST: string just slack. PULL: just past the trigger's click point.
// Do not pull further than needed: the string stalls the servo past the click.
const int TRIGGER_REST_US = 1500;
const int TRIGGER_PULL_US = 1000;
const int TRIGGER_HOLD_MS = 300;  // how long the trigger is held before releasing
// ------------------------------------------

BufferedSerial pc(USBTX, USBRX, 115200);
DigitalIn goBtn(D2, PullUp);
DigitalIn abortBtn(BUTTON1);  // active low
DigitalOut ledR(D5), ledG(D6), ledB(D9);
PwmOut panServo(A0), tiltServo(A1);  // TIM2 ch1 and ch2
PwmOut triggerServo(D10);            // TIM4 ch1
Timer clk;

enum State { HALT, READY, LIVE, FIRING };
const char *NAMES[] = {"HALT", "READY", "LIVE", "FIRING"};

State state = HALT;
float curPan = HOME_PAN, curTilt = HOME_TILT;  // what is being sent to the servos
float tgtPan = HOME_PAN, tgtTilt = HOME_TILT;  // where we are slewing to
bool servosOn = false;                         // no pulses are sent until first READY
int lastAimMs = 0;
int fireStartMs = 0;

int nowMs() { return (int)duration_cast<milliseconds>(clk.elapsed_time()).count(); }

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void sendLine(const char *s) { pc.write(s, strlen(s)); }

void sendStatus() {
    // Integer tenths of a degree, so no float printf support is needed.
    char b[48];
    int p = (int)(curPan * 10.0f + 0.5f), t = (int)(curTilt * 10.0f + 0.5f);
    snprintf(b, sizeof b, "S,%s,%d.%d,%d.%d\n", NAMES[state], p / 10, p % 10, t / 10, t % 10);
    sendLine(b);
}

void setState(State s) {
    state = s;
    if (s == HALT) {  // stop moving right where we are
        tgtPan = curPan;
        tgtTilt = curTilt;
    }
    sendStatus();  // report immediately on every transition
}

void writeServo(PwmOut &s, float deg) {
    s.pulsewidth_us(PULSE_MIN_US + (int)((PULSE_MAX_US - PULSE_MIN_US) * deg / 180.0f));
}

void enableServos() {
    servosOn = true;
    writeServo(panServo, curPan);
    writeServo(tiltServo, curTilt);
}

float stepToward(float cur, float tgt) {
    float d = clampf(tgt - cur, -MAX_STEP_DEG, MAX_STEP_DEG);
    return cur + d;
}

void servoTick() {
    if (!servosOn) return;
    curPan = stepToward(curPan, tgtPan);
    curTilt = stepToward(curTilt, tgtTilt);
    writeServo(panServo, curPan);
    writeServo(tiltServo, curTilt);
}

// The trigger only pulls during the first part of FIRING. Every other state
// (including an abort to HALT mid-shot) sends it straight back to REST.
void updateTrigger(int now) {
    bool pulling = (state == FIRING) && (now - fireStartMs < TRIGGER_HOLD_MS);
    triggerServo.pulsewidth_us(pulling ? TRIGGER_PULL_US : TRIGGER_REST_US);
}

bool atHome() { return fabsf(curPan - HOME_PAN) < 0.5f && fabsf(curTilt - HOME_TILT) < 0.5f; }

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
        float p = strtof(l + 2, &end);
        if (*end != ',') { sendLine("E,REJECTED\n"); return; }
        float t = strtof(end + 1, &end);
        if (!(p >= 0 && p <= 180 && t >= 0 && t <= 180)) {  // also catches NaN
            sendLine("E,REJECTED\n");
            return;
        }
        tgtPan = clampf(p, PAN_MIN, PAN_MAX);  // limits enforced here, not just in Python
        tgtTilt = clampf(t, TILT_MIN, TILT_MAX);
        lastAimMs = nowMs();
    } else if (l[0] == 'F' && l[1] == '\0') {
        int now = nowMs();
        if (state == LIVE && now - lastAimMs < WATCHDOG_MS) {
            fireStartMs = now;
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
        tgtPan = HOME_PAN;
        tgtTilt = HOME_TILT;
        if (!servosOn) enableServos();
        setState(READY);
    } else if (state == READY && atHome()) {
        lastAimMs = now;
        setState(LIVE);
    }
}

int main() {
    clk.start();
    panServo.period_ms(20);
    tiltServo.period_ms(20);
    panServo.pulsewidth_us(0);  // no pulses until the first READY
    tiltServo.pulsewidth_us(0);
    // The trigger goes to REST right away (string slack), so it can never
    // be left pulling the trigger after a reset.
    triggerServo.period_ms(20);
    triggerServo.pulsewidth_us(TRIGGER_REST_US);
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

        // Abort button
        if (!abortBtn.read() && state != HALT) {
            setState(HALT);
        }

        // Watchdog: no aim packet for too long -> hold position and go to HALT
        if (state == LIVE && now - lastAimMs > WATCHDOG_MS) {
            sendLine("E,WATCHDOG\n");
            setState(HALT);
        }

        // Trigger servo: pull at the start of FIRING, rest otherwise
        updateTrigger(now);

        // Fire sequence finished
        if (state == FIRING && now - fireStartMs > FIRE_MS) {
            setState(HALT);
        }

        // Servo slew at 50 Hz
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
