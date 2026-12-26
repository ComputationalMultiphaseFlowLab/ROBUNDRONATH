// wheel_lock_sim: try wheel_lock.h on the Mac before ROBU drives with it.
//
// A model of ROBU going straight from a stop, as RCBot3 drives it (10 ms loop, ramp from PWM 300
// at 3000/s): two motors with different strengths and starting powers, a lag, the front caster
// swinging round at the start (left or right) and loading one wheel, encoder edges every 5.1 mm.
// Part of the caster's push can be set to slip the wheels instead (the encoders do not see that).
// It prints the heading after 1 m with no help, with the old fixed trim, and with the lock.
//
//   make WHEELSIM && ./wheel_lock_sim.exe [slip 0-1] [drive_mm] [kp] [ki]
//   (defaults: no slip, 1000 mm, the gains in wheel_lock.h)

#include "../motor/wheel_lock.h"
#include <cstdlib>
#include <cstdio>
#include <cmath>
#include <random>

struct Bot {
    // motors: speed (mm/s) = gain * (pwm - dead), after a lag; a stopped wheel needs `start`
    double gain[2] = {0.30, 0.24}, dead[2] = {250, 262}, start[2] = {360, 380};
    double tau = 0.08, wheelbase = 133;
    double caster_push = 0.35;   // how much a crossways caster loads one wheel (fraction of speed)
    double caster_trail = 25;    // mm: the caster lines up over a few times this
    double slip = 0;             // share of the caster's push that turns ROBU without the wheels seeing it
    double v[2] = {0, 0}, dist[2] = {0, 0}, heading = 0, phi = 0;   // phi: caster angle off straight (rad)
    long edges(int w) const { return (long)(dist[w] / WHEEL_LOCK_MM_EDGE); }
    void step(double dt, int pl, int pr, bool ahead)
    {
        int p[2] = {pl, pr};
        double side = sin(phi);   // + : caster crossways to the left: holds the left wheel back
        for (int w = 0; w < 2; w++) {
            double want = p[w] > dead[w] ? gain[w] * (p[w] - dead[w]) : 0;
            if (v[w] < 1 && p[w] < start[w]) want = 0;   // static friction
            double load = (w == 0 ? 1 : -1) * caster_push * side * (1 - slip);
            want *= 1 - load;
            if (want < 0) want = 0;
            v[w] += (want - v[w]) * dt / tau;
        }
        double ds[2] = {v[0] * dt, v[1] * dt};
        dist[0] += ds[0];
        dist[1] += ds[1];
        double fwd = (ds[0] + ds[1]) / 2;
        // heading (deg, + left when ahead); slip turns ROBU on top of what the wheels say
        double turn = (ds[1] - ds[0]) / wheelbase + slip * caster_push * side * fwd / wheelbase;
        heading += (ahead ? 1 : -1) * turn * 180 / M_PI;
        // the caster trails: it lines up as ROBU rolls
        phi -= sin(phi) * fwd / caster_trail;
    }
};

// one drive of 1 m from a stop; mode 0: equal power, 1: fixed trim -10 (right +50 PWM, ~10% at 500; the old balance -2), 2: lock,
// 3: lock without a calibration (as before straight_cal has run)
static double DRIVE_MM = 1000, KP = -1, KI = -1;
static double drive(int mode, double phi0, double slip, int power, bool ahead, WheelLock& cal_lock, double* peak)
{
    WheelLock bare;
    if (KP >= 0) { bare.kp = cal_lock.kp = KP; }
    if (KI >= 0) { bare.ki = cal_lock.ki = KI; }
    WheelLock& lock = mode == 3 ? bare : cal_lock;
    if (mode == 3) mode = 2;
    Bot b;
    b.phi = phi0;
    b.slip = slip;
    unsigned now = 0;
    double pwm = 300;
    int dir = ahead ? 1 : 4;
    lock.learning = false;
    if (mode == 2) lock.start(dir, now, 0, 0);
    while ((b.dist[0] + b.dist[1]) / 2 < DRIVE_MM && now < 20000) {
        pwm += 3000 * 0.01;
        if (pwm > power) pwm = power;
        int l, r;
        if (mode == 2) lock.power(now, (int)pwm, 0, b.edges(0), b.edges(1), l, r);
        else lock.plain((int)pwm, mode == 1 ? -10 : 0, l, r);
        for (int k = 0; k < 10; k++) b.step(0.001, l, r, ahead);
        now += 10;
    }
    if (peak) *peak = mode == 2 ? lock.start_peak() : 0;
    return b.heading;
}

int main(int argc, char** argv)
{
    double slip = argc > 1 ? atof(argv[1]) : 0;
    if (argc > 2) DRIVE_MM = atof(argv[2]);
    if (argc > 3) KP = atof(argv[3]);
    if (argc > 4) KI = atof(argv[4]);
    WheelLock lock;
    // the calibration straight_cal would find for this model: right/left for equal speed
    {
        Bot b;
        for (int d = 0; d < 2; d++)
            for (int i = 0; i < WheelCal::NP; i++) {
                double p = lock.cal.pwm[i];
                double vl = b.gain[0] * (p - b.dead[0]);
                lock.cal.ratio[d][i] = (vl / b.gain[1] + b.dead[1]) / p;
            }
        lock.cal.start_pwm[0][0] = lock.cal.start_pwm[1][0] = 360;
        lock.cal.start_pwm[0][1] = lock.cal.start_pwm[1][1] = 380;
    }
    printf("slip %.2f; heading (deg, + left) after %.0f mm from a stop; caster starts at the angle given\n", slip, DRIVE_MM);
    printf("%5s %6s %6s | %8s %8s %8s %8s | %s\n", "power", "dir", "caster", "equal", "trim -10", "lock", "no cal", "start peak (edges)");
    double worst[4] = {0, 0, 0, 0};
    for (int power : {400, 450, 500})
        for (int ahead = 1; ahead >= 0; ahead--)
            for (double deg : {-150.0, -60.0, 0.0, 60.0, 150.0}) {
                double phi0 = deg * M_PI / 180, peak, p3, h[4];
                for (int m = 0; m < 4; m++) {
                    h[m] = drive(m, phi0, slip, power, ahead, lock, m == 2 ? &peak : &p3);
                    if (fabs(h[m]) > worst[m]) worst[m] = fabs(h[m]);
                }
                printf("%5d %6s %6.0f | %8.1f %8.1f %8.1f %8.1f | %+.1f\n", power, ahead ? "ahead" : "back", deg,
                       h[0], h[1], h[2], h[3], peak);
            }
    printf("worst |heading|: equal %.1f, trim -10 %.1f, lock %.1f, lock without calibration %.1f deg\n",
           worst[0], worst[1], worst[2], worst[3]);
    return 0;
}
