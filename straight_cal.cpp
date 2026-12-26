// straight_cal: measure ROBU's wheel power ratios for driving straight, and write wheel_cal.txt
// (wheel_lock.h), which RCBot3's straight lock starts from.
//
//  1. Starting power: both wheels' power rises slowly from 250 until each one turns (a few
//     edges), ahead and then back the same way; ROBU moves a few cm.
//  2. Ratios: at each power of the table up to 500 (350-500 every 25) ROBU drives ahead and back
//     exactly as far (so it ends where it started, and only ever reverses over floor it has just
//     crossed), ramping like RCBot3, with the straight lock holding it straight on the encoders.
//     Once the start is over (the caster has swung round) the power ratio the lock needed is the
//     ratio for that power and direction.
//  Repeated (default twice); the second round starts from the first one's table, so the lock has
//  less to do and its result shows how well the table already fits.
//
// Safety: the head is turned straight ahead and level, so the ultrasonic sensor looks where ROBU
// goes. Before driving ahead it needs the run's distance + SAFE_MARGIN_CM clear (median of 5
// readings), else the run is shortened or skipped, and while driving ahead a reading under
// STOP_CM stops the motors at once. There is no sensor behind: ROBU only backs over the ground it
// has just driven ahead on, and never further than it went. A wheel that does not turn stops it.
// ROBU's place and heading are kept from the encoders (all runs, coasting included): each drive
// steers out the heading the ones before it left, and after each ahead-and-back pair a short locked drive ahead
// or back puts it within HOLD_MM of its start. So it stays where it was put (on a carpet, say) over
// all the runs (tested 2026-12-26: the encoders' heading agreed with the camera's within ~2 deg). (The encoders do not see a wheel slipping: check its place now and then.)
// Ctrl-C stops the motors at once.
//
// edge_ratio (the wheels' sizes) is kept from the old file: it is set by hand after a drive along
// a tape line, which the encoders cannot tell.
//
//   make STRAIGHTCAL
//   ./straight_cal.exe [repeats] [max_cm] [-n] [-p power,power,...]
//   ./straight_cal.exe -spin <deg> [power]    turn on the spot, both wheels (+ left; 120 at most)
//   ./straight_cal.exe -look <pan> <tilt>    only turn the head (tilt 129 at most) and read the
//                                            ultrasonic sensor (to look at the floor with the camera)
//        repeats default 2; max_cm (each run) default 60; -n: do not write wheel_cal.txt;
//        -p: only these powers (they update the nearest table entries)
//
// Refuses to run while RCBot2/RCBot3/CRAZYBot/AUTOBot/GETBALL runs (they would fight over the pins).

#include "wheel_lock.h"
#include <wiringPi.h>
#include "GOPIFun.h"
#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <thread>
#include <vector>

static const int PWM_RIGHT = 13, PWM_LEFT = 18;          // L298N enable pins (as GOPI)
static const int R_FWD = 26, R_BACK = 12, L_FWD = 19, L_BACK = 16;
static const int TRIG = 23, ECHO = 24;                   // ultrasonic sensor (as GOPI)
static const double PWM_MIN = 300, RAMP_UP = 3000, RAMP_DOWN = 8000;   // as RCBot3
static const long PIVOT_EDGES = 15;       // a drive stops if the wheels' counts part by more than this (~33 deg)
static const int BRAKE_MS = 150;          // at the end of a drive both wheels brake together (less coasting)
static const int LOOP_MS = 10;
static const int STALL_MS = 800;
static const double STOP_CM = 30;         // driving ahead: a reading under this stops at once
static const double SAFE_MARGIN_CM = 45;  // clear room needed ahead beyond the run (stopping, coasting)
static const double MIN_RUN_CM = 25;      // shorter than this is not worth a run
static const double HOLD_MM = 30;         // put ROBU back if it ends further than this from its start
static const double DEG_PER_SPIN_EDGE = 4.4;   // turn for an edge of each wheel in opposite directions
static volatile bool stop_requested = false;
static double pos_mm = 0, heading_deg = 0;     // ROBU's place and heading from the encoders (+ ahead, + left)

static std::atomic<int> sonar_mm{-1};       // last reading (mm; -1 none, 5000 nothing in range)
static std::atomic<unsigned> sonar_n{0};    // readings so far
static std::atomic<bool> sonar_run{true};

static void all_off()
{
    digitalWrite(R_FWD, 0); digitalWrite(R_BACK, 0);
    digitalWrite(L_FWD, 0); digitalWrite(L_BACK, 0);
    pwmWrite(PWM_RIGHT, 0); pwmWrite(PWM_LEFT, 0);
}
static void pins(bool ahead)
{
    all_off();
    if (ahead) { digitalWrite(L_FWD, 1); digitalWrite(R_FWD, 1); }
    else       { digitalWrite(L_BACK, 1); digitalWrite(R_BACK, 1); }
}
// both wheels brake (L298N: both inputs high with the enable on), then all off
static void brake()
{
    digitalWrite(L_FWD, 1); digitalWrite(L_BACK, 1);
    digitalWrite(R_FWD, 1); digitalWrite(R_BACK, 1);
    pwmWrite(PWM_LEFT, 1024); pwmWrite(PWM_RIGHT, 1024);
    delay(BRAKE_MS);
    all_off();
}
static void on_signal(int) { stop_requested = true; }
void sig_handler(int sig) { on_signal(sig); }   // GOPIFunDef.cpp's look() expects the program to have one
static long edges_l() { return encoder_edges(LEFT_ENCODER_PIN); }
static long edges_r() { return encoder_edges(RIGHT_ENCODER_PIN); }

static void sonar_loop()
{
    while (sonar_run) {
        double cm = get_distance(TRIG, ECHO);
        sonar_mm = cm < 0 ? -1 : (int)(cm * 10);
        sonar_n++;
        delay(60);   // let the echoes die away
    }
}
// clear room ahead now (cm): the median of 5 fresh readings; -1: the sensor does not answer
static double room_ahead()
{
    std::vector<int> v;
    unsigned seen = sonar_n;
    unsigned t0 = millis();
    while (v.size() < 5 && millis() - t0 < 3000) {
        delay(10);
        if (sonar_n != seen) { seen = sonar_n; v.push_back(sonar_mm); }
    }
    if (v.size() < 3) return -1;
    std::sort(v.begin(), v.end());
    int m = v[v.size() / 2];
    return m < 0 ? -1 : m / 10.0;
}

// 1. the lowest power that starts each wheel (each direction's own edges); returns the edges moved
static long start_power(bool ahead, int& sl, int& sr, long max_edges)
{
    sl = sr = 0;
    pins(ahead);
    long l0 = edges_l(), r0 = edges_r();
    for (int p = 250; p <= 700 && !stop_requested && (!sl || !sr); p += 10) {
        pwmWrite(PWM_LEFT, p);    // both keep the same power (stopping the one that turns would pivot ROBU)
        pwmWrite(PWM_RIGHT, p);
        long a = edges_l(), b = edges_r();
        delay(150);
        if (!sl && edges_l() - a >= 2) sl = p;
        if (!sr && edges_r() - b >= 2) sr = p;
        if (ahead && sonar_mm >= 0 && sonar_mm < STOP_CM * 10) { printf("  something close ahead: stopped\n"); break; }
        if ((edges_l() - l0 + edges_r() - r0) / 2 > max_edges) break;
    }
    all_off();
    delay(500);
    return (edges_l() - l0 + edges_r() - r0) / 2;
}
// turn on the spot by about `deg` (+ left), at a low power, in steps: each step aims at half of
// what is left (ROBU coasts on, about 5 edges at 520 on a carpet), until within 3 degrees
static void spin(double deg, int power)
{
    double done = 0;
    for (int step = 0; step < 8 && !stop_requested && fabs(deg - done) > 3; step++) {
        double left_deg = deg - done;
        bool left = left_deg > 0;
        all_off();
        if (left) { digitalWrite(R_FWD, 1); digitalWrite(L_BACK, 1); }
        else      { digitalWrite(L_FWD, 1); digitalWrite(R_BACK, 1); }
        long l0 = edges_l(), r0 = edges_r();
        double want = std::max(1.0, fabs(left_deg) / DEG_PER_SPIN_EDGE / 2);
        pwmWrite(PWM_LEFT, power);
        pwmWrite(PWM_RIGHT, power);
        unsigned t0 = millis();
        while (!stop_requested && (edges_l() - l0 + edges_r() - r0) / 2.0 < want && millis() - t0 < 1500) delay(2);
        all_off();
        delay(400);
        double turned = (edges_l() - l0 + edges_r() - r0) / 2.0 * DEG_PER_SPIN_EDGE;
        if (turned < DEG_PER_SPIN_EDGE / 2) {   // the wheels did not turn (a carpet, a low battery): no more
            printf("  the turn did not happen (%.0f deg left to turn): stopping\n", left_deg);
            stop_requested = true;
        }
        done += left ? turned : -turned;
    }
    heading_deg += done;
}
// what a straight move of edges (l, r) did to the place and heading
static void moved(bool ahead, long l, long r)
{
    double s = ahead ? 1 : -1;
    pos_mm += s * (l + r) / 2.0 * WHEEL_LOCK_MM_EDGE;
    heading_deg += s * (r - l) * WHEEL_LOCK_DEG_EDGE;
}
struct Run { bool ok = false, stopped = false, stalled = false; double ratio = 1, residual = 0, peak = 0, end_err = 0;
             long el = 0, er = 0, powered = 0, coast_l = 0, coast_r = 0; double secs = 0; };

// 2. one straight drive with the lock at power `power`, ending after `max_edges` (both wheels
// averaged); the ratio it needed after the start
static Run drive(WheelLock& lock, bool ahead, int power, long max_edges)
{
    Run res;
    pins(ahead);
    unsigned t0 = millis(), now = t0, at_power = 0;
    long l0 = edges_l(), r0 = edges_r(), wl0 = -1, wr0 = -1;
    // steer out the heading earlier moves left (at most 5 edges, 11 degrees, in one drive)
    double e0 = (ahead ? -heading_deg : heading_deg) / WHEEL_LOCK_DEG_EDGE;
    if (e0 > 5) e0 = 5;
    if (e0 < -5) e0 = -5;
    lock.start(ahead ? 1 : 4, now, l0, r0, e0);
    double pwm = PWM_MIN, sum_log = 0, sum_t = 0;
    unsigned stall_t[2] = {t0, t0};
    long stall_e[2] = {l0, r0};
    while (!stop_requested) {
        delay(LOOP_MS);
        unsigned t = millis();
        double dt = (t - now) / 1000.0;
        now = t;
        long el = edges_l(), er = edges_r();
        if (ahead && sonar_mm >= 0 && sonar_mm < STOP_CM * 10) {
            all_off();
            printf("  something %d cm ahead: stopped\n", sonar_mm / 10);
            res.stopped = true;
            break;
        }
        if ((el - l0 + er - r0) / 2 >= max_edges || now - t0 >= 5000) break;
        if (pwm < power) { pwm += RAMP_UP * dt; if (pwm > power) pwm = power; }
        if (pwm >= power && !at_power) at_power = now;
        int l, r;
        lock.power(now, (int)pwm, 0, el, er, l, r);
        pwmWrite(PWM_LEFT, l);
        pwmWrite(PWM_RIGHT, r);
        // the steady part: at full power for 150 ms and past the start (caster swung round)
        bool past_start = el - l0 >= lock.start_edges && er - r0 >= lock.start_edges &&
                          now - t0 >= (unsigned)lock.start_ms;
        if (at_power && now - at_power >= 150 && past_start) {
            if (wl0 < 0) { wl0 = el; wr0 = er; }
            sum_log += log((double)r / l) * dt;
            sum_t += dt;
        }
        long e2[2] = {el, er};
        for (int i = 0; i < 2; i++) {
            if (e2[i] != stall_e[i]) { stall_e[i] = e2[i]; stall_t[i] = now; }
            if (now - stall_t[i] >= (unsigned)STALL_MS) {
                all_off();
                printf("  %s wheel does not turn at %d: stopped\n", i ? "right" : "left", power);
                res.stopped = true;
                res.stalled = true;
                if (power >= 600) stop_requested = true;   // at this power something is wrong: no more runs
            }
        }
        // one wheel not following the other (it does not start, it slips): stop before ROBU pivots
        if (labs((el - l0) - (er - r0)) > PIVOT_EDGES) {
            all_off();
            printf("  the wheels disagree by %ld edges (one is not turning): stopped\n", labs((el - l0) - (er - r0)));
            res.stopped = true;
            stop_requested = true;
        }
        if (res.stopped) break;
    }
    // the end: power ramps down under the lock (as RCBot3 does), then both wheels brake together
    while (!res.stopped && !stop_requested && pwm > PWM_MIN) {
        delay(LOOP_MS);
        unsigned t = millis();
        pwm -= RAMP_DOWN * (t - now) / 1000.0;
        now = t;
        if (pwm < PWM_MIN) pwm = PWM_MIN;
        int l, r;
        lock.power(now, (int)pwm, 0, edges_l(), edges_r(), l, r);
        pwmWrite(PWM_LEFT, l);
        pwmWrite(PWM_RIGHT, r);
    }
    if (res.stopped || stop_requested) all_off();
    else brake();
    long el = edges_l(), er = edges_r();
    res.powered = (el - l0 + er - r0) / 2;
    res.secs = (now - t0) / 1000.0;
    res.peak = lock.start_peak();
    res.end_err = lock.error_edges();
    lock.stop();
    if (!res.stopped && sum_t >= 0.15 && wl0 >= 0) {
        long wl = el - wl0, wr = er - wr0;
        res.ok = wl + wr >= 20;
        res.ratio = exp(sum_log / sum_t);
        // the lock may not have caught up: what is left of the speed difference, as power (speed
        // grows with the power above what starts the wheels: d ln v / d ln p = p / (p - start))
        if (wl > 0 && wr > 0) {
            double start = 0.9 * std::max(std::max(lock.cal.start_pwm[0][0], lock.cal.start_pwm[0][1]),
                                          std::max(lock.cal.start_pwm[1][0], lock.cal.start_pwm[1][1]));
            if (start < 200) start = 300;
            double k = power > start + 50 ? (power - start) / power : 50.0 / power;
            res.ratio *= pow((double)wl * lock.cal.edge_ratio / wr, k);
        }
        res.residual = wl + wr > 0 ? (double)(wl * lock.cal.edge_ratio - wr) / (wl + wr) : 0;
    }
    delay(700);   // whatever coasting is left
    res.el = edges_l() - l0;
    res.er = edges_r() - r0;
    res.coast_l = edges_l() - el;
    res.coast_r = edges_r() - er;
    return res;
}

// put ROBU back where it started, as the encoders tell it: a short drive with the lock (a creep at
// a fixed power pivoted ROBU 90 degrees on 2026-12-26 when one wheel did not start)
static void hold(WheelLock& lock, int sl, int sr)
{
    // the heading is not turned back on the spot (on a carpet that overshoots, or stalls when the
    // caster has to swing round): the next straight drive steers it out (drive())
    if (fabs(pos_mm) > HOLD_MM) {
        long e = (long)(fabs(pos_mm) / WHEEL_LOCK_MM_EDGE);
        printf("  %.0f mm %s its start: back there\n", fabs(pos_mm), pos_mm > 0 ? "ahead of" : "behind");
        long l0 = edges_l(), r0 = edges_r();
        bool ahead = pos_mm < 0;
        drive(lock, ahead, std::max(500, (int)(1.25 * std::max(sl, sr))), std::max(1L, e - 4));   // less ~4 edges of braking
        moved(ahead, edges_l() - l0, edges_r() - r0);
    }
}

int main(int argc, char** argv)
{
    int repeats = 2;
    double max_cm = 60;
    bool write = true;
    std::vector<int> only;
    int pos = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-n")) write = false;
        else if (!strcmp(argv[i], "-p") && i + 1 < argc) {
            for (char* t = strtok(argv[++i], ","); t; t = strtok(NULL, ",")) only.push_back(atoi(t));
        } else if (pos++ == 0) repeats = atoi(argv[i]);
        else max_cm = atof(argv[i]);
    }
    if (argc == 4 && !strcmp(argv[1], "-look")) {   // the head only: no motors, no GPIO
        CameraHead head;
        if (!head.open()) { fprintf(stderr, "cannot reach the head's servos (I2C)\n"); return 1; }
        double tilt = atof(argv[3]);
        if (tilt > 129) tilt = 129;   // as RCBot3's CAMERA_TILT_DOWN_MAX: the lowest the head may look
        head.move(atof(argv[2]), tilt);
        if (wiringPiSetupGpio() != -1) {   // and what the ultrasonic sensor reads that way
            pinMode(TRIG, OUTPUT);
            pinMode(ECHO, INPUT);
            delay(400);
            std::vector<double> v;
            for (int i = 0; i < 5; i++) { v.push_back(get_distance(TRIG, ECHO)); delay(60); }
            std::sort(v.begin(), v.end());
            printf("ultrasonic: %.0f cm (median of 5)\n", v[2]);
        }
        return 0;
    }
    if (repeats < 1) repeats = 1;
    if (max_cm > 150) max_cm = 150;
    if (system("pgrep -x 'RCBot2.exe|RCBot3.exe|CRAZYBot.exe|AUTOBot.exe|GETBALL.exe' >/dev/null") == 0) {
        fprintf(stderr, "A robot program is running (RCBot3, ...): stop it first. straight_cal not started.\n");
        return 1;
    }
    if (wiringPiSetupGpio() == -1) { fprintf(stderr, "wiringPi setup failed\n"); return 1; }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    for (int p : {R_FWD, R_BACK, L_FWD, L_BACK}) { pinMode(p, OUTPUT); digitalWrite(p, 0); }
    pinMode(PWM_RIGHT, PWM_OUTPUT);
    pinMode(PWM_LEFT, PWM_OUTPUT);
    pinMode(LEFT_ENCODER_PIN, INPUT);
    pinMode(RIGHT_ENCODER_PIN, INPUT);
    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);
    all_off();
    edges_l();   // sets up the encoder interrupts

    // the head straight ahead and level: the ultrasonic sensor looks where ROBU drives
    CameraHead head;
    if (!head.open()) { fprintf(stderr, "cannot reach the head's servos (I2C): the sensor may not look ahead\n"); return 1; }
    head.move(90, 90);
    delay(600);
    std::thread sonar(sonar_loop);
    auto finish = [&](int code) {
        all_off();
        sonar_run = false;
        sonar.join();
        return code;
    };
    if (argc >= 3 && !strcmp(argv[1], "-spin")) {   // turn on the spot (both wheels): + left
        double deg = atof(argv[2]);
        if (fabs(deg) > 120) deg = deg > 0 ? 120 : -120;
        int power = argc >= 4 ? atoi(argv[3]) : 520;
        long l0 = edges_l(), r0 = edges_r();
        spin(deg, power);
        printf("turned %+.0f deg by the encoders (edges left %ld, right %ld)\n", heading_deg, edges_l() - l0, edges_r() - r0);
        return finish(0);
    }
    double room = room_ahead();
    if (room < 0) { fprintf(stderr, "the ultrasonic sensor does not answer: not driving\n"); return finish(1); }

    WheelLock lock;
    lock.learning = false;
    bool had = lock.cal.load(WHEEL_CAL_FILE);
    printf("%s; edge_ratio %.3f; runs up to %.0f cm, %d rounds; %.0f cm clear ahead.\n",
           had ? "Starting from wheel_cal.txt" : "No wheel_cal.txt: starting from equal power", lock.cal.edge_ratio,
           max_cm, repeats, room);

    // 1. starting power, ahead then back the same way (all of it only if there is room)
    if (room >= 20 + SAFE_MARGIN_CM) {
        printf("\nStarting power (power rising until each wheel turns):\n");
        for (int k = 0; k < 2 && !stop_requested; k++) {
            int s[2][2];
            long l0 = edges_l(), r0 = edges_r();
            long went = start_power(true, s[0][0], s[0][1], 40);
            moved(true, edges_l() - l0, edges_r() - r0);
            l0 = edges_l(); r0 = edges_r();
            (void)went;
            start_power(false, s[1][0], s[1][1], 40);
            moved(false, edges_l() - l0, edges_r() - r0);
            hold(lock, std::max(s[1][0], s[0][0]), std::max(s[1][1], s[0][1]));
            for (int d = 0; d < 2; d++) {
                printf("  %s: left %d, right %d\n", d ? "back" : "ahead", s[d][0], s[d][1]);
                if (s[d][0] && s[d][1]) {
                    lock.cal.start_pwm[d][0] = std::max(k ? lock.cal.start_pwm[d][0] : 0, s[d][0]);
                    lock.cal.start_pwm[d][1] = std::max(k ? lock.cal.start_pwm[d][1] : 0, s[d][1]);
                }
            }
        }
    } else printf("Only %.0f cm clear ahead: starting power not measured\n", room);

    // 2. ratios
    std::vector<int> powers;
    for (int i = 0; i < WheelCal::NP; i++)
        if (lock.cal.pwm[i] <= WHEEL_MAX_SPEED) powers.push_back(lock.cal.pwm[i]);   // ROBU drives no faster
    if (!only.empty()) powers = only;
    double sums[2][WheelCal::NP] = {}, counts[2][WheelCal::NP] = {};
    for (int round = 0; round < repeats && !stop_requested; round++) {
        printf("\nRound %d: power dir | ratio (right/left) | steady imbalance | start peak, end (edges) | edges L/R, s | coast L/R\n",
               round + 1);
        for (int p : powers) {
            if (stop_requested) break;
            int i = lock.cal.nearest(p);
            int need = std::max(std::max(lock.cal.start_pwm[0][0], lock.cal.start_pwm[0][1]),
                                std::max(lock.cal.start_pwm[1][0], lock.cal.start_pwm[1][1]));
            if (p < need * 1.1) {
                printf("  %5d: below what starts the wheels here (%d + 10%%): skipped\n", p, need);
                continue;
            }
            room = room_ahead();
            double run_cm = std::min(max_cm, room - SAFE_MARGIN_CM);
            if (room < 0 || run_cm < MIN_RUN_CM) {
                printf("  %5d: only %.0f cm clear ahead: skipped\n", p, room);
                continue;
            }
            Run r[2];
            r[0] = drive(lock, true, p, (long)(run_cm * 10 / WHEEL_LOCK_MM_EDGE));
            moved(true, r[0].el, r[0].er);
            if (stop_requested || r[0].powered <= 0) {
                if (stop_requested) break;
                continue;
            }
            // back exactly as far as it went ahead (its coasting about cancels the coasting ahead)
            r[1] = drive(lock, false, p, r[0].powered);
            moved(false, r[1].el, r[1].er);
            for (int d = 0; d < 2; d++) {
                printf("  %5d %-5s | %s%.3f | %+5.1f%% | %+4.0f %+4.0f | %ld/%ld %.1f | %ld/%ld\n", p, d ? "back" : "ahead",
                       r[d].ok ? " " : "?", r[d].ratio, r[d].residual * 100, r[d].peak, r[d].end_err, r[d].el,
                       r[d].er, r[d].secs, r[d].coast_l, r[d].coast_r);
                if (r[d].ok) {
                    sums[d][i] += log(r[d].ratio);
                    counts[d][i]++;
                    lock.cal.ratio[d][i] = r[d].ratio;   // the next round starts from it
                }
            }
            printf("        now %+.0f mm, %+.0f deg from the start\n", pos_mm, heading_deg);
            hold(lock, std::max(lock.cal.start_pwm[0][0], lock.cal.start_pwm[1][0]),
                 std::max(lock.cal.start_pwm[0][1], lock.cal.start_pwm[1][1]));
            fflush(stdout);
        }
    }
    finish(0);
    printf("\nEnded %+.0f mm, %+.0f deg from the start (encoders)\n", pos_mm, heading_deg);
    if (stop_requested) { printf("\nStopped: wheel_cal.txt not written\n"); return 1; }

    printf("\nTable (mean of the rounds):\n");
    for (int d = 0; d < 2; d++) {
        printf("  %-5s", d ? "back" : "ahead");
        for (int i = 0; i < WheelCal::NP; i++) {
            if (counts[d][i] > 0) lock.cal.ratio[d][i] = exp(sums[d][i] / counts[d][i]);
            printf("  %d: %s%.3f", lock.cal.pwm[i], counts[d][i] > 0 ? "" : "(old) ", lock.cal.ratio[d][i]);
        }
        printf("\n");
    }
    printf("  start ahead L %d R %d, back L %d R %d\n", lock.cal.start_pwm[0][0], lock.cal.start_pwm[0][1],
           lock.cal.start_pwm[1][0], lock.cal.start_pwm[1][1]);
    if (write) {
        if (lock.cal.save(WHEEL_CAL_FILE, "straight_cal")) printf("Written to %s\n", WHEEL_CAL_FILE);
        else { printf("Cannot write %s\n", WHEEL_CAL_FILE); return 1; }
    } else printf("-n: not written\n");
    return 0;
}
