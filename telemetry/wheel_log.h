// wheel_log.h: rc_remote3 keeps every wheel sample RCBot3 sends (ROBU3W packets), on this
// computer only (never on ROBU), to learn how each wheel's speed follows its power: what makes
// ROBU go straight (wheel_learn.py reads these files; straight_cal and the straight lock use what
// it finds).
//
// RCBot3 samples about every 10 ms while ROBU drives and for a second after it stops (coasting),
// and sends them about ten at a time:
//   "ROBU3W <t0_ms> <el0> <er0> <dt>,<dir>,<base>,<pwm_l>,<pwm_r>,<del>,<der>,<balance>,<flags> ..."
//   t0_ms: ROBU's millis() of the first sample; el0, er0: its encoder edges (counted since RCBot3
//   started); per sample dt ms after t0, the direction (0 stop, 1 ahead, 2 left, 3 right, 4 back),
//   the power from the ramp, the PWM written to each wheel, the edges since el0 / er0, the wheel
//   balance, flags: bit 0-1 the straight lock (0 off, 1 on, 2 holding), bit 2 obstacle avoidance
//   (its balance is in 5% steps; the remote's in 5 PWM steps).
//
// One file per remote session: ~/ROBU_runs/rides/wheels_<date>_<time>.csv, a line per sample:
//   mac_ms (SDL ticks when the packet came), robu_ms, dir, base, pwm_left, pwm_right,
//   edges_left, edges_right (since RCBot3 started), balance, lock, auto
// Encoder edges: 40 a wheel turn, 5.1 mm of travel each; one edge more on one wheel turns ROBU
// about 2.2 degrees.
#ifndef WHEEL_LOG_H
#define WHEEL_LOG_H

#include <sys/stat.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>

class WheelLog {
public:
    explicit WheelLog(const std::string& base) : base_(base) {}
    ~WheelLog() { if (f_) fclose(f_); }
    WheelLog(const WheelLog&) = delete;
    WheelLog& operator=(const WheelLog&) = delete;

    const std::string& path() const { return path_; }
    long samples() const { return n_; }

    // a ROBU3W packet; false if it was not one
    bool packet(const char* buf, unsigned mac_ms)
    {
        unsigned t0;
        long el0, er0;
        int used = 0;
        if (sscanf(buf, "ROBU3W %u %ld %ld%n", &t0, &el0, &er0, &used) != 3) return false;
        if (!open_file()) return true;
        const char* p = buf + used;
        while (*p) {
            unsigned dt;
            int dir, base, pl, pr, bal, flags, k = 0;
            long dl, dr;
            if (sscanf(p, " %u,%d,%d,%d,%d,%ld,%ld,%d,%d%n", &dt, &dir, &base, &pl, &pr, &dl, &dr, &bal, &flags, &k) != 9) break;
            p += k;
            fprintf(f_, "%u,%u,%d,%d,%d,%d,%ld,%ld,%d,%d,%d\n", mac_ms, t0 + dt, dir, base, pl, pr, el0 + dl, er0 + dr, bal,
                    flags & 3, (flags >> 2) & 1);
            n_++;
        }
        if (++packets_ % 10 == 0) fflush(f_);   // about once a second
        return true;
    }

private:
    std::string base_, path_;
    FILE* f_ = nullptr;
    bool failed_ = false;
    long n_ = 0, packets_ = 0;

    bool open_file()
    {
        if (f_) return true;
        if (failed_) return false;
        mkdir(base_.c_str(), 0755);
        char name[64];
        time_t t = time(nullptr);
        strftime(name, sizeof(name), "/wheels_%Y%m%d_%H%M%S.csv", localtime(&t));
        path_ = base_ + name;
        f_ = fopen(path_.c_str(), "w");
        if (!f_) {
            failed_ = true;
            printf("Wheel log: cannot write %s\n", path_.c_str());
            return false;
        }
        fprintf(f_, "mac_ms,robu_ms,dir,base,pwm_left,pwm_right,edges_left,edges_right,balance,lock,auto\n");
        printf("Wheel log: %s (power and encoder edges of each wheel, every ~10 ms of driving)\n", path_.c_str());
        fflush(stdout);
        return true;
    }
};

#endif
