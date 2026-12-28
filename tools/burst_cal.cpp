// burst_cal: measure how far each wheel turns in one burst, at several powers.
//
// Each burst is the same as GOPI::move_bot(direction, halt_time, power) (getball's turns):
// both PWM pins set to the same power, direction pins on for the burst time, then off.
// Wheel encoder edges are counted during the burst and while the wheel coasts to a stop.
// Bursts alternate forward and backward, so on the floor ROBU stays roughly in place.
//
//   make BURSTCAL
//   ./burst_cal.exe [burst_seconds] [repeats] [power ...]
//   defaults: 0.3 s, 2 repeats, powers 300 340 380 420 460 500 560 620 700 800 900 1024
//
// Do not run while RCBot3.exe (or anything else driving the motors) is running.
// Ctrl-C stops the motors and exits.

#include "../motor/gpio_pin.h"
#include <wiringPi.h>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <vector>

static const int PWM_RIGHT = 13, PWM_LEFT = 18;          // L298N enable pins
static const int R_FWD = RIGHT_FWD_PIN, R_BACK = RIGHT_BACK_PIN, L_FWD = LEFT_FWD_PIN, L_BACK = LEFT_BACK_PIN;
static const int LEFT_SENSOR = 5, RIGHT_SENSOR = 6;      // confirmed on the robot
static volatile bool stop_requested = false;

static void all_off() {
    digitalWrite(R_FWD, 0); digitalWrite(R_BACK, 0);
    digitalWrite(L_FWD, 0); digitalWrite(L_BACK, 0);
    pwmWrite(PWM_RIGHT, 0); pwmWrite(PWM_LEFT, 0);
}

static void on_signal(int) { stop_requested = true; }

// Count edges on both sensors until `until_us` (micros()).
static void count_edges(unsigned until_us, int& left, int& right, int& ls, int& rs) {
    while ((int)(until_us - micros()) > 0) {
        int l = digitalRead(LEFT_SENSOR), r = digitalRead(RIGHT_SENSOR);
        if (l != ls) { left++; ls = l; }
        if (r != rs) { right++; rs = r; }
        delayMicroseconds(50);
    }
}

// One burst. Returns edges during the burst and during the coast after it.
static void burst(bool forward, int power, double secs,
                  int& l_on, int& r_on, int& l_coast, int& r_coast) {
    l_on = r_on = l_coast = r_coast = 0;
    int ls = digitalRead(LEFT_SENSOR), rs = digitalRead(RIGHT_SENSOR);
    pwmWrite(PWM_RIGHT, power);
    pwmWrite(PWM_LEFT, power);
    if (forward) { digitalWrite(L_FWD, 1); digitalWrite(R_FWD, 1); }
    else         { digitalWrite(L_BACK, 1); digitalWrite(R_BACK, 1); }
    count_edges(micros() + (unsigned)(secs * 1e6), l_on, r_on, ls, rs);
    digitalWrite(R_FWD, 0); digitalWrite(R_BACK, 0);
    digitalWrite(L_FWD, 0); digitalWrite(L_BACK, 0);
    count_edges(micros() + 400000, l_coast, r_coast, ls, rs);   // coast to a stop
}

int main(int argc, char** argv) {
    double secs = argc > 1 ? atof(argv[1]) : 0.3;
    int repeats = argc > 2 ? atoi(argv[2]) : 2;
    std::vector<int> powers;
    for (int i = 3; i < argc; i++) powers.push_back(atoi(argv[i]));
    if (powers.empty()) powers = {300, 340, 380, 420, 460, 500, 560, 620, 700, 800, 900, 1024};

    if (wiringPiSetupGpio() == -1) { fprintf(stderr, "wiringPi setup failed\n"); return 1; }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    for (int p : {R_FWD, R_BACK, L_FWD, L_BACK}) { pinMode(p, OUTPUT); digitalWrite(p, 0); }
    pinMode(PWM_RIGHT, PWM_OUTPUT);       // same PWM set-up as GOPI
    pinMode(PWM_LEFT, PWM_OUTPUT);
    pinMode(LEFT_SENSOR, INPUT);
    pinMode(RIGHT_SENSOR, INPUT);
    all_off();

    printf("burst %.2f s, %d repeats; edges counted during burst + coast\n", secs, repeats);
    printf("%5s %3s | %9s %9s | %9s %9s\n", "power", "dir", "left on", "right on",
           "left all", "right all");
    for (int power : powers) {
        for (int rep = 0; rep < repeats && !stop_requested; rep++) {
            for (int fwd = 1; fwd >= 0 && !stop_requested; fwd--) {
                int lo, ro, lc, rc;
                burst(fwd, power, secs, lo, ro, lc, rc);
                printf("%5d %3s | %9d %9d | %9d %9d\n", power, fwd ? "fwd" : "bck",
                       lo, ro, lo + lc, ro + rc);
                fflush(stdout);
                delay(600);
            }
        }
        if (stop_requested) break;
    }
    all_off();
    printf(stop_requested ? "stopped\n" : "done\n");
    return 0;
}
