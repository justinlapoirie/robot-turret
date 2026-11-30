// Prototype firmware: Nucleo F401RE, Mbed OS 6.
// Same state machine and ASCII protocol as the real turret, but the three LEDs
// stand in for the servos.
//
// Wiring (each LED: pin -> 330 ohm -> LED anode, LED cathode -> GND):
//   D5 = red LED, D6 = green LED, D9 = blue LED
//   D2 = "go" button to GND (internal pull-up)
//   Blue USER button on the Nucleo = abort -> HALT
//
// HALT  : red solid
// READY : green solid (pan/tilt reset to 90)
// LIVE  : red brightness = pan, green brightness = tilt,
//         blue dim = valid aim packets are arriving
// FIRING: all three LEDs blink for 1.5 s, then back to HALT

#include "mbed.h"
#include <chrono>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

using namespace std::chrono;

BufferedSerial pc(USBTX, USBRX, 115200);
DigitalIn goBtn(D2, PullUp);
DigitalIn abortBtn(BUTTON1);  // active low
PwmOut ledR(D5), ledG(D6), ledB(D9);
Timer clk;

enum State { HALT, READY, LIVE, FIRING };
const char *NAMES[] = {"HALT", "READY", "LIVE", "FIRING"};

State state = HALT;
float pan = 90.0f, tilt = 90.0f;
int lastAimMs = 0;
int fireStartMs = 0;

const float HOME = 90.0f;
const int WATCHDOG_MS = 500;
const int FIRE_MS = 1500;

int nowMs() { return (int)duration_cast<milliseconds>(clk.elapsed_time()).count(); }

void sendLine(const char *s) { pc.write(s, strlen(s)); }

void sendStatus() {
    // Integer tenths of a degree, so no float printf support is needed.
    char b[48];
    int p = (int)(pan * 10.0f + 0.5f), t = (int)(tilt * 10.0f + 0.5f);
    snprintf(b, sizeof b, "S,%s,%d.%d,%d.%d\n", NAMES[state], p / 10, p % 10, t / 10, t % 10);
    sendLine(b);
}

void setState(State s) {
    state = s;
    sendStatus();  // report immediately on every transition
}

void setLeds(float r, float g, float b) {
    ledR = r;
    ledG = g;
    ledB = b;
}

void updateLeds(int now) {
    switch (state) {
    case HALT:
        setLeds(1, 0, 0);
        break;
    case READY:
        setLeds(0, 1, 0);
        break;
    case LIVE: {
        float p = pan / 180.0f, t = tilt / 180.0f;  // squared to roughly match eye response
        setLeds(p * p, t * t, 0.1f);
        break;
    }
    case FIRING: {
        bool on = (((now - fireStartMs) / 150) % 2) == 0;
        setLeds(on, on, on);
        break;
    }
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
        pan = p;
        tilt = t;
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
        pan = tilt = HOME;
        setState(READY);
    } else if (state == READY) {
        lastAimMs = now;
        setState(LIVE);
    }
}

int main() {
    clk.start();
    ledR.period_us(1000);  // 1 kHz so low-duty PWM doesn't visibly flicker
    ledG.period_us(1000);
    ledB.period_us(1000);
    sendLine("E,BOOT\n");

    char buf[32];
    int n = 0, lastStatusMs = 0, lastGoMs = 0;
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

        // Watchdog
        if (state == LIVE && now - lastAimMs > WATCHDOG_MS) {
            sendLine("E,WATCHDOG\n");
            setState(HALT);
        }

        // Fire sequence finished
        if (state == FIRING && now - fireStartMs > FIRE_MS) {
            setState(HALT);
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
