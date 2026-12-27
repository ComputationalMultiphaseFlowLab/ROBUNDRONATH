// wheel_lock.h: keep ROBU straight on the wheel encoders, ahead and back.
//
//  * WheelCal: the power ratio (right PWM / left PWM) that turns both wheels at the same speed,
//    for each direction at several powers, and the power each wheel needs to start turning.
//    straight_cal measures it on ROBU; WheelLock refines it while ROBU drives (learning); it is
//    kept in wheel_cal.txt.
//  * WheelLock: while ROBU drives straight, a PI controller on the difference in encoder edges
//    since the drive started. That difference is ROBU's heading (one edge between the wheels is
//    about 2.2 degrees: 5.1 mm per edge, wheels about 133 mm apart), so the lock gives back the
//    heading lost, not just evens out the speeds. This matters most at a start from a stop: the
//    front caster swings round and pushes ROBU aside, left or right depending on how it last moved
//    (the ride logs of 2026-12-25 show up to 7 edges either way in the first 0.6 s).
//    During the start it allows a bigger correction, and it boosts the lagging wheel instead of
//    cutting the leading one (cutting a wheel near the dead zone would stop it).
//    The wheel balance (D-pad, arrow keys; steps of 5 PWM) still steers: with the lock on it asks
//    for that ratio of wheel speeds, and the lock holds it.
//
// No hardware here: RCBot3 and straight_cal give it the edge counts and write the PWM values it
// returns; wheel_lock_sim tests it on the Mac.

#ifndef WHEEL_LOCK_H
#define WHEEL_LOCK_H

#include <cmath>
#include <cstdio>
#include <cstring>

static const char*  WHEEL_CAL_FILE      = "wheel_cal.txt";
static const int    WHEEL_LOCK_POINTS   = 5;      // as WHEEL_BALANCE_POINTS: one balance step, 5 PWM
static const double WHEEL_LOCK_MM_EDGE  = 5.1;    // 65 mm wheel, 40 edges a turn
static const double WHEEL_LOCK_DEG_EDGE = 2.2;    // heading change for one edge more on one wheel

struct WheelCal
{
    static const int NP = 8;
    int pwm[NP] = {350, 375, 400, 425, 450, 475, 500, 1024};   // straight_cal measures at these
                                 // powers up to 500 (ROBU drives at most 500 since 2026-12-26; the
                                 // ride logs resolve the ratio every 25 PWM there). An older file's
                                 // entries go to the nearest power.
    double ratio[2][NP];                         // [0 ahead, 1 back]: right PWM / left PWM, equal speeds
    int start_pwm[2][2] = {{0, 0}, {0, 0}};      // [ahead/back][left, right]: lowest PWM that starts
                                                 // the wheel turning (0: not measured)
    int top_pwm[2] = {0, 0};   // [ahead/back]: the power past which the weaker motor (the right one)
                               // gets no faster (0: none). The ride logs of 2026-12-26 show the
                               // right wheel stuck near 105 edges/s from about 520 ahead and 505
                               // back while the left one kept speeding up: more power there only
                               // turns ROBU. With the lock on, no wheel gets more than this; the
                               // other one comes down instead, so both still turn alike.
    double edge_ratio = 1.0;   // right edges per left edge when ROBU goes straight: 1 unless the
                               // wheels differ in size (set by hand after a drive along a tape line)
    bool loaded = false;

    WheelCal() { for (int d = 0; d < 2; d++) for (int i = 0; i < NP; i++) ratio[d][i] = 1.0; }

    // ratio at a power, interpolated (in log ratio), constant beyond the ends
    double at(int d, double p) const
    {
        if (p <= pwm[0]) return ratio[d][0];
        for (int i = 1; i < NP; i++)
            if (p <= pwm[i]) {
                double f = (p - pwm[i - 1]) / (pwm[i] - pwm[i - 1]);
                return exp((1 - f) * log(ratio[d][i - 1]) + f * log(ratio[d][i]));
            }
        return ratio[d][NP - 1];
    }
    // move the table toward ratio r at power p by weight w (0..1), the two nearest powers by
    // how near they are
    void learn(int d, double p, double r, double w)
    {
        if (w <= 0 || r <= 0) return;
        if (w > 1) w = 1;
        int i = 1;
        while (i < NP - 1 && p > pwm[i]) i++;
        double f = (p - pwm[i - 1]) / (pwm[i] - pwm[i - 1]);
        if (f < 0) f = 0;
        if (f > 1) f = 1;
        double lr = log(r);
        double& a = ratio[d][i - 1];
        double& b = ratio[d][i];
        a = exp(log(a) + w * (1 - f) * (lr - log(a)));
        b = exp(log(b) + w * f * (lr - log(b)));
    }
    int nearest(int p) const
    {
        int best = 0;
        for (int i = 1; i < NP; i++) if (abs(pwm[i] - p) < abs(pwm[best] - p)) best = i;
        return best;
    }
    bool load(const char* path = WHEEL_CAL_FILE)
    {
        FILE* f = fopen(path, "r");
        if (!f) return false;
        char line[200], word[16];
        while (fgets(line, sizeof(line), f)) {
            int p, l, r;
            double v;
            if (sscanf(line, "edge_ratio %lf", &v) == 1 && v > 0.8 && v < 1.25) edge_ratio = v;
            else if (sscanf(line, "top %15s %d", word, &p) == 2)
                top_pwm[strcmp(word, "back") == 0 ? 1 : 0] = p > 0 ? p : 0;
            else if (sscanf(line, "start %15s %d %d", word, &l, &r) == 3) {
                int d = strcmp(word, "back") == 0 ? 1 : 0;
                start_pwm[d][0] = l;
                start_pwm[d][1] = r;
            } else if (sscanf(line, "%15s %d %lf", word, &p, &v) == 3 && v > 0.4 && v < 2.5 &&
                       (strcmp(word, "ahead") == 0 || strcmp(word, "back") == 0))
                ratio[strcmp(word, "back") == 0 ? 1 : 0][nearest(p)] = v;
        }
        fclose(f);
        loaded = true;
        return true;
    }
    bool save(const char* path = WHEEL_CAL_FILE, const char* by = "WheelLock") const
    {
        FILE* f = fopen(path, "w");
        if (!f) return false;
        fprintf(f, "# wheel_cal.txt (written by %s): wheel power ratios for driving straight (wheel_lock.h)\n", by);
        fprintf(f, "# <ahead|back> <pwm> <right pwm / left pwm for equal wheel speeds>\n");
        fprintf(f, "# start <ahead|back> <left> <right>: lowest pwm that starts each wheel\n");
        fprintf(f, "# top <ahead|back> <pwm>: no wheel gets more with the lock on (0: no limit)\n");
        fprintf(f, "# edge_ratio: right edges per left edge going straight (wheel sizes; by hand)\n");
        fprintf(f, "edge_ratio %.3f\n", edge_ratio);
        for (int d = 0; d < 2; d++)
            fprintf(f, "start %s %d %d\n", d ? "back" : "ahead", start_pwm[d][0], start_pwm[d][1]);
        for (int d = 0; d < 2; d++) fprintf(f, "top %s %d\n", d ? "back" : "ahead", top_pwm[d]);
        for (int d = 0; d < 2; d++)
            for (int i = 0; i < NP; i++) fprintf(f, "%s %d %.4f\n", d ? "back" : "ahead", pwm[i], ratio[d][i]);
        fclose(f);
        return true;
    }
};

class WheelLock
{
public:
    WheelCal cal;
    // tuning (wheel_lock_sim)
    double kp        = 0.08;   // correction (log ratio) per edge of heading error
    double ki        = 0.5;    // per edge-second (wheel_lock_sim, 40 cm drives, wheels 25% apart:
                               // 0.03/0.05 left 3 deg on average, this 0.2; on ROBU 2026-12-26 the
                               // old gains left 10-16 edges at 600-800 PWM)
    double i_max     = 0.30;   // the integral's share at most
    double cap_start = 0.45;   // the most correction during a start (exp: 57%)
    double cap_run   = 0.35;   // after it (42%: uncalibrated, ROBU's wheels differ by up to ~25%,
                               // measured on a carpet 2026-12-26; 15% was not enough)
    int start_edges  = 30;     // a start lasts until both wheels have turned this far (15 cm)...
    int start_ms     = 300;    // ...and at least this long
    bool learning    = true;   // refine cal while driving steadily
    double learn_s   = 8;      // learning's time constant: seconds of steady driving
    int max_pwm      = 1024;
    double start_margin = 1.1;   // a wheel's least power: its starting power x this

    // A straight drive begins (dir 1 ahead, 4 back): the heading from here on is held.
    // heading_edges: start this far off already (edges, + the right wheel behind), so the drive
    // also steers out what an earlier one left (ahead: -heading/WHEEL_LOCK_DEG_EDGE, back: +)
    void start(int dir, unsigned now, long el, long er, double heading_edges = 0)
    {
        d_ = dir == 4 ? 1 : 0;
        on_ = dir == 1 || dir == 4;
        t0_ = last_t_ = now;
        el0_ = last_el_ = el;
        er0_ = last_er_ = er;
        e_ = heading_edges;
        integ_ = u_ = 0;
        peak_start_ = 0;
        steady_base_ = -1;
        steady_since_ = now;
        learned_ = false;
        held_ = true;
    }
    void stop() { on_ = false; }
    bool active() const { return on_; }

    // The two PWM values for power `base` (from the ramp) and wheel balance `balance` (steps of
    // 5 PWM, + = left faster; 0 = straight), from the edge counts now.
    void power(unsigned now, int base, int balance, long el, long er, int& left, int& right)
    {
        if (!on_ || base <= 0) {
            plain(base, balance, left, right);
            last_el_ = el; last_er_ = er; last_t_ = now;
            return;
        }
        long dl = el - last_el_, dr = er - last_er_;
        double dt = (now - last_t_) / 1000.0;
        last_el_ = el; last_er_ = er; last_t_ = now;
        double want = cal.edge_ratio * steer_ratio(base, balance);   // right edges per left edge
        e_ += want * dl - dr;   // + : the right wheel is behind
        bool starting = in_start(now, el, er);
        if (starting && fabs(e_) > fabs(peak_start_)) peak_start_ = e_;
        if (dl + dr > 0) {      // integrate only while the wheels turn
            integ_ += ki * e_ * dt;
            if (integ_ > i_max) integ_ = i_max;
            if (integ_ < -i_max) integ_ = -i_max;
        }
        double cap = starting ? cap_start : cap_run;
        u_ = kp * e_ + integ_;
        if (u_ > cap) u_ = cap;
        if (u_ < -cap) u_ = -cap;

        // learning: on steady straight driving, move the integral's share into the table
        if (base != steady_base_) { steady_base_ = base; steady_since_ = now; }
        // not below the table's lowest power, nor while a wheel is held at what starts it (or capped): the ratio
        // asked for then is not what the wheels get, and the table learned nonsense (2026-12-27: driving at 270-345,
        // the 350 entry went from 1.17 to 1.65 and each drive pulled away to the left)
        bool fair = base >= cal.pwm[0] && !held_;
        if (learning && fair && balance == 0 && !starting && now - steady_since_ >= 300 && fabs(e_) < 3 && dt > 0) {
            double before = cal.at(d_, base);
            cal.learn(d_, base, before * exp(integ_), dt / learn_s);
            integ_ -= log(cal.at(d_, base) / before);
            learned_ = true;
        }

        double r = cal.at(d_, base) * steer_ratio(base, balance) * exp(u_);
        split(base, r, left, right);
        // a powered wheel gets at least what starts it, and a margin (both then start together;
        // a carpet or a low battery needs more than the measurement)
        const int* sp = cal.start_pwm[d_];
        int fl = (int)(sp[0] * start_margin), fr = (int)(sp[1] * start_margin);
        held_ = (sp[0] > 0 && left < fl) || (sp[1] > 0 && right < fr) || left > max_pwm || right > max_pwm;
        if (sp[0] > 0 && left < fl) left = fl;
        if (sp[1] > 0 && right < fr) right = fr;
        if (left > max_pwm) left = max_pwm;
        if (right > max_pwm) right = max_pwm;
    }

    // the right/left ratio a balance asks for at power base: +n gives the left n x 5 PWM more
    static double steer_ratio(int base, int balance)
    {
        if (base <= 0 || balance == 0) return 1;
        double diff = (balance < 0 ? -balance : balance) * WHEEL_LOCK_POINTS;
        return balance > 0 ? base / (base + diff) : (base + diff) / base;
    }
    // as GOPI::wheel_pwm: without the lock (balance only)
    void plain(int base, int balance, int& left, int& right) const
    {
        int diff = (balance < 0 ? -balance : balance) * WHEEL_LOCK_POINTS;
        double strong = base + diff, weak = base;
        if (base <= 0) strong = weak = 0;
        else if (strong > max_pwm) { strong = max_pwm; weak = max_pwm - diff > 0 ? max_pwm - diff : 0; }
        left = (int)(balance >= 0 ? strong : weak);
        right = (int)(balance >= 0 ? weak : strong);
    }

    // what it is doing, for telemetry and the remote
    double error_edges() const { return e_; }                         // + : right wheel behind
    double heading_deg() const { return -e_ * WHEEL_LOCK_DEG_EDGE; }   // + : turned left (ahead)
    double correction() const { return exp(u_); }                     // right/left on top of cal
    double start_peak() const { return peak_start_; }                 // largest error in the start
    bool learned() const { return learned_; }                         // cal changed since start()
    int dir_index() const { return d_; }

private:
    bool on_ = false, learned_ = false, held_ = true;   // held_: a wheel was held at its least (or most) power
    int d_ = 0, steady_base_ = -1;
    unsigned t0_ = 0, last_t_ = 0, steady_since_ = 0;
    long el0_ = 0, er0_ = 0, last_el_ = 0, last_er_ = 0;
    double e_ = 0, integ_ = 0, u_ = 0, peak_start_ = 0;

    bool in_start(unsigned now, long el, long er) const
    {
        return now - t0_ < (unsigned)start_ms || (el - el0_) < start_edges || (er - er0_) < start_edges;
    }
    // ratio r = right / left; the weaker side gets `base`, the stronger more; if that passes
    // the top power (cal.top_pwm, else full power), both come down keeping the ratio
    void split(int base, double r, int& left, int& right) const
    {
        double l = base, rr = base;
        if (r >= 1) rr = base * r;
        else l = base / r;
        double most = l > rr ? l : rr;
        double limit = cal.top_pwm[d_] > 0 && cal.top_pwm[d_] < max_pwm ? cal.top_pwm[d_] : max_pwm;
        if (most > limit) { l *= limit / most; rr *= limit / most; }
        left = (int)(l + 0.5);
        right = (int)(rr + 0.5);
    }
};

#endif
