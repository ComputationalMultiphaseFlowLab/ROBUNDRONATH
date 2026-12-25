// Obstacle avoidance for ROBU, run on the remote's computer (rc_remote3): the decisions are
// made here; ROBU (RCBot3) carries out each motion step with its own encoders and ultrasonic
// sensor (ROBU3B: turn so many edges, back up so far, drive and stop when something is close)
// and sends its readings as they arrive (ROBU3T). Times are ROBU's millis(), from its telemetry,
// so settling and ping times stay exact whatever the Wi-Fi does.
#ifndef AVOIDER_H
#define AVOIDER_H
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <string>

// Obstacle avoidance, calibrated on ROBU (robu_cal, 2026-12-25, on the floor, battery in):
//   the wheels start turning at PWM 360-380; encoder edges/s left/right at PWM 350: 37/13,
//   450: 85/68, 550: 120/109, 700: 121/108 (the motors top out near 550); an edge = 5.1 mm of
//   wheel travel; the left wheel runs 10-20% faster than the right at the same PWM; after a stop
//   from ~120 edges/s the wheels coast 30/11 edges; spinning in place turns ROBU about 4.4 degrees
//   per edge (both wheels averaged, coasting included: a wheel track of about 13 cm); the sensor
//   reads within 0.5 cm, and its readings are right about 60 ms after the head stops moving.
static const int    AUTO_MIN_POWER    = 420;   // driving with little room (just above where the wheels start)
static const int    AUTO_MAX_POWER    = 540;   // driving in the open (more barely goes faster)
static const double AUTO_SLOW_CM      = 40;    // this much room ahead or less: AUTO_MIN_POWER
static const double AUTO_FAST_CM      = 120;   // this much or more: AUTO_MAX_POWER
static const double AUTO_STOP_CM      = 18;    // stop this far from an obstacle, plus the distance covered in
static const double AUTO_REACT_S      = 0.3;   // ... this time (sensor delay and coasting) at the present speed
static const double AUTO_FAR_CM       = 250;   // longer readings, and nothing in range, count as this
static const double AUTO_MM_PER_EDGE  = 5.1;   // 65 mm wheel, 40 edges a turn
static const double AUTO_DEG_PER_EDGE = 4.4;   // ROBU's turn per edge of both wheels in opposite directions
static const int    AUTO_TURN_POWER   = 440;   // spinning in place
static const double AUTO_TURN_COAST_S = 0.08;  // a spin coasts on this many seconds of its speed (learned)
static const int    AUTO_SCAN_STEP    = 18;    // degrees between scan readings (the beam is about 24 degrees wide);
static_assert(90 % AUTO_SCAN_STEP == 0, "a scan must read straight ahead");   // 11 readings, about 2 s
static const int    AUTO_HEAD_SETTLE_MS = 60;  // a reading counts from this long after the head stops
static const double AUTO_BEAM_DEG     = 12;    // the sensor hears echoes from this far either side of its aim
static const double AUTO_HALF_WIDTH_CM = 15;   // half ROBU's width plus a margin: the corridor it wants,
static const double AUTO_TIGHT_HALF_WIDTH_CM = 10;   // ... and, when nothing else is open, makes do with
static const double AUTO_AHEAD_BIAS   = 0.25;  // a direction 90 degrees aside needs this much more room to win
static const double AUTO_MIN_TURN_DEG = 20;    // the best way is closer to ahead than this: steer, no stop
static const double AUTO_BOXED_CM     = 35;    // no way with more room than this: back up and turn round
static const double AUTO_CHECK_CM     = 40;    // after a turn, a quick look ahead (5 readings) needs this much
                                               // room ahead, or ROBU scans again from where it is now
static const int    AUTO_MAX_SCANS    = 4;     // scans in a row without driving 20 cm: back up and turn round
static const int    AUTO_GLANCE_MS    = 700;   // while driving with room ahead, glance aside this often,
static const int    AUTO_GLANCE_DEG   = 50;    // ... this far,
static const double AUTO_GLANCE_MIN_CM = 45;   // ... only with at least this much room ahead
static const double AUTO_SIDE_CM      = 35;    // a glance finds a wall closer than this (about 27 cm to the side): steer away
static const double AUTO_SIDE_TURN_DEG = 15;   // ... by this much
static const double AUTO_SIDE_STOP_CM = 20;    // a glance finds something closer than this: stop and scan
static const int    AUTO_STEER        = 4;     // wheel balance steps to steer with (1.05^4: 22% faster on one side)
static const int    AUTO_TRIM_MS      = 250;   // straightness check from the encoders this often
static const double AUTO_TRIM_TOL     = 0.03;  // (left - right) / (left + right) edges beyond this: trim a step
static const int    AUTO_TRIM_INIT    = -2;    // right wheel 10% stronger: straight (calibration, and the user's
                                                  // own driving 2026-12-25: balance -2 gave even encoder counts)
static const int    AUTO_TRIM_RANGE   = 4;     // the trim stays within INIT +- this (it ran off to -9 on a carpet)
static const int    AUTO_TRIM_SETTLE_MS = 500; // no trimming this soon after a drive starts: the left wheel starts
                                                  // at less power (360 vs 380) and leads at first
static const double AUTO_BACKUP_MM    = 100;   // backing up (there is no sensor behind)
static const int    AUTO_BACKUP_POWER = 450;
static const int    AUTO_REST_MS      = 100;   // no encoder edge for this long: ROBU is at rest
static const int    AUTO_STUCK_MS     = 500;   // driving with no encoder edge this long: stuck
static const int    AUTO_SENSOR_FAILS = 5;     // readings in a row without an echo: stop
// the camera's floor distances (rc_remote3 finds where the floor ends in each frame: ROBU3V)
static const int    VISION_STILL_MS   = 350;   // used only if the head (and ROBU, from turning) was still this long
static const int    AUTO_VISION_SIDE  = 54;    // a scan holds the head at 90 and 90 +- this for a camera view
static_assert(AUTO_VISION_SIDE % AUTO_SCAN_STEP == 0, "camera views on scan angles");
static const int    AUTO_VISION_WAIT_MS = 1000; // ... at most this long
static const int    AUTO_VISION_MS    = 2000;  // camera distances arrived this recently: wait for them
static const double AUTO_VISION_LAG_S = 0.3;   // a camera view is this old when it arrives (video, analysis)
static const int    AUTO_VISION_POINTS = 4 * 32;
static const int    AUTO_LINK_MS      = 1500;  // no telemetry this long: obstacle avoidance ends

// ---- obstacle avoidance: a state machine stepped every loop (nothing waits). It sets the
// direction, speed, wheel balance and head angle; the control loop's ramping and servo code do
// the rest. The loop:
//   SCAN   stopped, the head sweeps 0-180 degrees in AUTO_SCAN_STEP steps: a distance map
//   decide each direction's room = how far a corridor as wide as ROBU is free that way (echoes
//          from anywhere in the sensor's beam count), scored with a bias for ahead (and for the side it last turned to, so it does
//          not swing back and forth); the best direction wins
//   TURN   spin toward it, measured by the encoders, stopping early by the coasting it expects
//          (learned from each spin); a way within AUTO_MIN_TURN_DEG of ahead is steered to instead
//   CHECK  after a turn, a quick look ahead (5 readings, +-36 degrees): what was behind or beside
//          ROBU, outside the scan, may be in the way now; if so, scan again
//   DRIVE  forward, speed rising with the room ahead (AUTO_SLOW_CM..AUTO_FAST_CM); the wheels
//          kept even by the encoders (trim); with room ahead it glances aside every
//          AUTO_GLANCE_MS and steers away from a close wall; stops before an obstacle (the
//          distance it needs grows with speed), then scans again
//   BACKUP when stuck (no encoder edges, or the distance not changing while the wheels turn),
//          boxed in, or after AUTO_MAX_SCANS scans without getting anywhere: back up, turn round
// Distances: cm, 500 = nothing in range, -1 = no echo. Encoders count edges in either direction;
// the direction ROBU is driven in gives them their sign. ----
class Avoider {
public:
    int dir = 0, speed = 0, pan = 90, balance = AUTO_TRIM_INIT;   // what ROBU should do now
    // ROBU carries out each motion step itself (RCBot3's ROBU3B command), faster than a round trip
    // to the remote: goal numbers the step; a turn or a back-up ends after limit_edges encoder edges
    // (both wheels averaged; for a turn less the coasting expected from coast_ms of its speed);
    // driving ahead, ROBU stops by itself when a reading straight ahead is under stop_cm
    int goal = 1, coast_ms = 0;
    double limit_edges = 0, stop_cm = 0;
    std::function<void(const char*)> log;   // each message, also printed
    // ROBU ended step g by itself: why 1 its edge limit, 2 something close ahead
    void robu_done(int g, int why, unsigned now)
    {
        if (g != goal) return;
        if (st == TURN) {
            turned_at_stop = fabs(heading - turn_from);
            rate_at_stop = rate_edges * AUTO_DEG_PER_EDGE;
            rest(N_TURNED, now);
        } else if (st == BACKUP) {
            rest(N_BACKED, now);
        } else if (st == DRIVE && why == 2) {
            say("ROBU stopped by itself: something close ahead\n");
            rest(N_SCAN, now);
        }
    }
    bool on() const { return st != OFF; }
    // for the remote: 0 off, 1 driving, 2 stopping, 3 scanning, 4 turning, 5 backing up
    int code() const
    {
        switch (st) {
        case OFF: return 0;
        case DRIVE: return 1;
        case SCAN: return 3;
        case TURN: return 4;
        case BACKUP: return 5;
        default: return 2;
        }
    }
    void start(unsigned now)
    {
        say("Obstacle avoidance on (wheel trim %d)\n", trim);
        fails = 0;
        scans_in_row = 0;
        last_side = 0;
        rest(N_SCAN, now);
    }
    void stop(const char* why)
    {
        if (st == OFF) return;
        say("Obstacle avoidance off: %s\n", why);
        st = OFF;
        dir = 0;
        pan = 90;
    }
    // a camera floor message arrived (used or not): camera views are worth waiting for in scans
    void vision_seen(unsigned now) { vision_link = now; }
    // camera floor distances from a still head at head_pan: angle (degrees from the camera's
    // axis, left +) and range (cm) of the nearest thing on the floor in each strip of the picture
    void vision(unsigned now, double head_pan, const double* ang, const double* rng, int n)
    {
        vision_link = now;
        vis_view_t = now;
        vis_view_pan = head_pan;
        if (st == SCAN) {
            for (int i = 0; i < n && scan_vis_n < AUTO_VISION_POINTS; i++)
                if (rng[i] > 0) scan_vis[scan_vis_n++] = {head_pan - 90 + ang[i], rng[i]};
        } else if (st == DRIVE && fabs(head_pan - 90) < 1.5) {
            drive_vision(now, ang, rng, n);
        }
    }
    // fresh: a new reading (cm) arrived since the last step, its ping sent at ping_t;
    // el, er: encoder edges so far; head: where the head is now (degrees); motor_dir: the
    // direction the motors are really running in (the control loop's cur_dir), which lags dir
    void step(unsigned now, bool fresh, double cm, unsigned ping_t, long el, long er, double head,
              int motor_dir)
    {
        odometry(now, el, er, motor_dir);
        if (st == OFF) return;
        if (fresh && cm == -1) {
            if (++fails >= AUTO_SENSOR_FAILS) { stop("the ultrasonic sensor is not answering"); return; }
        } else if (fresh) {
            fails = 0;
        }
        unsigned in_state = now - since;
        switch (st) {
        case OFF:
            break;
        case REST:   // stopped: wait for the wheels to stop coasting
            dir = 0;
            if ((in_state >= 100 && now - last_edge >= (unsigned)AUTO_REST_MS) || in_state >= 1500)
                rested(now);
            break;
        case SCAN:
            do_scan(now, fresh, cm, ping_t, head);
            break;
        case TURN: {
            dir = turn_goal > 0 ? 2 : 3;
            speed = AUTO_TURN_POWER;
            pan = 90;
            double turned = fabs(heading - turn_from), rate = rate_edges * AUTO_DEG_PER_EDGE;
            if (turned + coast_k * rate >= fabs(turn_goal)) {
                turned_at_stop = turned;
                rate_at_stop = rate;
                rest(N_TURNED, now);
            } else if (in_state >= 300 && now - last_edge >= (unsigned)AUTO_STUCK_MS) {
                say("Stuck while turning: backing up\n");
                backup(false, now);
            } else if (in_state >= 3000) {
                say("Turn took too long: scanning again\n");
                rest(N_SCAN, now);
            }
            break;
        }
        case DRIVE:
            do_drive(now, fresh, cm, ping_t, el, er, head);
            break;
        case BACKUP:
            dir = 4;
            speed = AUTO_BACKUP_POWER;
            pan = 90;
            balance = trim;
            if (backup_from - travel >= AUTO_BACKUP_MM || in_state >= 1200) rest(N_BACKED, now);
            break;
        }
    }
private:
    enum State { OFF, REST, SCAN, TURN, DRIVE, BACKUP };
    enum Next { N_SCAN, N_DRIVE, N_TURNED, N_BACKED };
    static const int SCAN_N = 180 / AUTO_SCAN_STEP + 1;
    State st = OFF;
    Next next = N_SCAN;
    unsigned since = 0;
    int fails = 0;
    // odometry
    long prev_el = -1, prev_er = -1, rate_e = 0;
    unsigned last_edge = 0, rate_t = 0;
    int motion = 1;                          // the direction the motors last ran in
    double heading = 0, travel = 0;          // degrees (left +), mm forward
    double rate_edges = 0;                   // edges/s, both wheels averaged
    // scan
    double profile[SCAN_N];
    int scan_i = 0, scans_in_row = 0, last_side = 0, scan_list[SCAN_N], scan_count = 0;
    bool scan_up = true, checking = false, have_reading = false;
    // camera: views gathered during this scan (angle from ahead, left +; cm), and while driving
    struct VisionPoint { double ang, range; };
    VisionPoint scan_vis[AUTO_VISION_POINTS];
    int scan_vis_n = 0;
    unsigned vision_link = 0, vis_view_t = 0, vis_front_t = 0;
    double vis_view_pan = -1, vis_front = -1;
    unsigned arrived = 0;
    // turning
    double turn_goal = 0, turn_from = 0, turned_at_stop = 0, rate_at_stop = 0;
    double coast_k = AUTO_TURN_COAST_S;
    bool scan_after_turn = false;
    // backing up
    double backup_from = 0;
    bool escape = false;
    int escape_side = 1;
    // driving
    double recent[3] = {-1, -1, -1}, still_cm = -1, drive_from = 0, still_travel = 0;
    int recent_n = 0, trim = AUTO_TRIM_INIT, steer = 0, glance = 0, last_glance_side = 1;
    unsigned still_since = 0, last_trim = 0, last_glance = 0, front_from = 0;
    long trim_el = 0, trim_er = 0;
    double arc_goal = 0, arc_from = 0, front = -1;
    bool arcing = false;

    void enter(State s, unsigned now)   // each state is a new motion step for ROBU
    {
        st = s;
        since = now;
        goal++;
        limit_edges = 0;
        coast_ms = 0;
        stop_cm = 0;
    }
    void say(const char* fmt, ...) const
    {
        char text[600];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(text, sizeof(text), fmt, ap);
        va_end(ap);
        fputs(text, stdout);
        fflush(stdout);
        if (log) log(text);
    }
    void rest(Next n, unsigned now) { next = n; dir = 0; enter(REST, now); }

    // The encoders count edges either way: the sign comes from the direction the motors run in.
    // Not from dir: when dir changes, the motors keep their old direction until the control
    // loop has ramped down, and the wheels coast on after that; counting those edges with the
    // new direction's sign made a back-up after driving end at once, before ROBU reversed.
    void odometry(unsigned now, long el, long er, int motor_dir)
    {
        // first, or RCBot3 restarted (its counts start again from 0)
        if (prev_el < 0 || el < prev_el || er < prev_er) { prev_el = el; prev_er = er; rate_e = el + er; rate_t = now; last_edge = now; }
        long dl = el - prev_el, dr = er - prev_er;
        prev_el = el;
        prev_er = er;
        if (motor_dir) motion = motor_dir;   // stopped: coasting goes on the way it went
        int sl = (motion == 2 || motion == 4) ? -1 : 1, sr = (motion == 3 || motion == 4) ? -1 : 1;
        heading += AUTO_DEG_PER_EDGE / 2 * (sr * dr - sl * dl);
        travel += AUTO_MM_PER_EDGE / 2 * (sl * dl + sr * dr);
        if (dl || dr) last_edge = now;
        if (now - rate_t >= 50) {
            rate_edges = (el + er - rate_e) / 2.0 / ((now - rate_t) / 1000.0);
            rate_e = el + er;
            rate_t = now;
        }
    }

    void rested(unsigned now)
    {
        switch (next) {
        case N_SCAN:
            begin_scan(now);
            break;
        case N_DRIVE:
            begin_drive(now);
            break;
        case N_TURNED: {   // learn how far a spin coasts, from how far this one did
            double turned = fabs(heading - turn_from), coast = turned - turned_at_stop;
            if (rate_at_stop > 30) {
                double k = coast / rate_at_stop;
                k = k < 0.02 ? 0.02 : k > 0.25 ? 0.25 : k;
                coast_k = 0.7 * coast_k + 0.3 * k;
            }
            say("Turned %.0f degrees (asked %.0f; coasting %.0f, now expecting %.2f s of speed)\n",
                   turned, fabs(turn_goal), coast, coast_k);
            begin_scan(now, !scan_after_turn);   // turned round: a full scan; else a look ahead
            break;
        }
        case N_BACKED:
            if (escape) turn(escape_side * 180.0, true, now);
            else begin_scan(now);
            break;
        }
    }

    // ---- scan: the head sweeps, one reading per angle once it has settled ----
    void begin_scan(unsigned now, bool check = false)
    {
        checking = check;
        scan_up = !scan_up;   // sweep from where the head was left last time
        scan_count = 0;
        if (check) {
            for (int i = 0; i < SCAN_N; i++) profile[i] = AUTO_FAR_CM;   // not looked at: not in the way
            for (int i = SCAN_N / 2 - 2; i <= SCAN_N / 2 + 2; i++) scan_list[scan_count++] = i;
        } else {
            for (int i = 0; i < SCAN_N; i++) scan_list[scan_count++] = i;
        }
        if (!scan_up) std::reverse(scan_list, scan_list + scan_count);
        scan_i = 0;
        arrived = 0;
        scan_vis_n = 0;
        enter(SCAN, now);
    }
    int scan_angle(int i) const { return scan_list[i] * AUTO_SCAN_STEP; }
    // how far a corridor as wide as ROBU is free toward index i. An echo heard at angle j may come
    // from anywhere in the beam, so take the beam's edge nearest to i
    double room_toward(int i, double half_width = AUTO_HALF_WIDTH_CM) const
    {
        double room = AUTO_FAR_CM;
        for (int j = 0; j < SCAN_N; j++) {
            double off = fabs((double)(j - i) * AUTO_SCAN_STEP) - AUTO_BEAM_DEG;
            off = (off < 0 ? 0 : off) * M_PI / 180;
            if (off >= M_PI / 2 || profile[j] * sin(off) >= half_width) continue;
            room = std::min(room, profile[j] * cos(off));
        }
        // the camera's points are where things are, not a beam: no widening
        double dir_deg = i * AUTO_SCAN_STEP - 90.0;
        for (int j = 0; j < scan_vis_n; j++) {
            double off = fabs(scan_vis[j].ang - dir_deg) * M_PI / 180;
            if (off >= M_PI / 2 || scan_vis[j].range * sin(off) >= half_width) continue;
            room = std::min(room, scan_vis[j].range * cos(off));
        }
        return room;
    }
    // a camera view wanted at this scan angle: the camera's distances are arriving, and this is
    // one of the angles its three views (about 54 degrees wide each) cover the scan from
    bool view_wanted(int a, unsigned now) const
    {
        return now - vision_link < (unsigned)AUTO_VISION_MS &&
               (a == 90 || a == 90 - AUTO_VISION_SIDE || a == 90 + AUTO_VISION_SIDE);
    }
    // while driving: the camera's room straight ahead (and a little to each side, to steer to)
    double vision_room(const double* ang, const double* rng, int n, double heading_deg) const
    {
        double room = AUTO_FAR_CM;
        for (int i = 0; i < n; i++) {
            if (rng[i] <= 0) continue;
            double off = fabs(ang[i] - heading_deg) * M_PI / 180;
            if (off >= M_PI / 2 || rng[i] * sin(off) >= AUTO_HALF_WIDTH_CM) continue;
            room = std::min(room, rng[i] * cos(off));
        }
        return room;
    }
    void drive_vision(unsigned now, const double* ang, const double* rng, int n)
    {
        double speed_cm_s = rate_edges * AUTO_MM_PER_EDGE / 10;
        double lag = speed_cm_s * AUTO_VISION_LAG_S;   // ROBU has come closer since the frame
        double room = vision_room(ang, rng, n, 0) - lag;
        vis_front = room;
        vis_front_t = now;
        double stop_cm = AUTO_STOP_CM + AUTO_REACT_S * speed_cm_s;
        if (room < stop_cm) {
            say("Camera: obstacle %.0f cm ahead: stopping\n", room);
            rest(N_SCAN, now);
            return;
        }
        // the floor is more open a little to one side: steer there, without stopping
        if (arcing || room >= AUTO_FAST_CM) return;
        double best = room, best_h = 0;
        for (double h = -20; h <= 20; h += 10) {
            if (h == 0) continue;
            double r = vision_room(ang, rng, n, h) - lag;
            if (r > best) { best = r; best_h = h; }
        }
        if (best_h != 0 && best >= room + 30 && best >= 1.3 * room) {
            say("Camera: more room %.0f degrees %s (%.0f cm, ahead %.0f cm): steering\n", fabs(best_h),
                   best_h > 0 ? "left" : "right", best, room);
            start_arc(best_h);
        }
    }
    void do_scan(unsigned now, bool fresh, double cm, unsigned ping_t, double head)
    {
        dir = 0;
        int a = scan_angle(scan_i);
        pan = a;
        if (fabs(head - a) > 1) { arrived = 0; return; }
        if (!arrived) { arrived = now ? now : 1; have_reading = false; }
        if (!have_reading) {
            if (!fresh || cm == -1 || (int)(ping_t - arrived) < AUTO_HEAD_SETTLE_MS) return;
            profile[a / AUTO_SCAN_STEP] = cm > AUTO_FAR_CM ? AUTO_FAR_CM : cm;
            have_reading = true;
        }
        // hold the head for a camera view from here (it needs the head still: VISION_STILL_MS)
        bool viewed = (int)(vis_view_t - arrived) >= 0 && fabs(vis_view_pan - a) < 2;
        if (view_wanted(a, now) && !viewed && now - arrived < (unsigned)AUTO_VISION_WAIT_MS) return;
        arrived = 0;
        if (++scan_i < scan_count) return;
        if (!checking) {
            decide(now);
        } else if (room_toward(SCAN_N / 2, AUTO_TIGHT_HALF_WIDTH_CM) >= AUTO_CHECK_CM) {
            begin_drive(now);
        } else {
            say("Only %.0f cm of room ahead after the turn: scanning again\n",
                   room_toward(SCAN_N / 2, AUTO_TIGHT_HALF_WIDTH_CM));
            begin_scan(now);
        }
    }
    void decide(unsigned now)
    {
        double half[2] = {0, 0};
        char line[512];
        int n = snprintf(line, sizeof(line), "Scan (right to left):");
        for (int i = 0; i < SCAN_N; i++) {
            int side = i * AUTO_SCAN_STEP > 90 ? 1 : i * AUTO_SCAN_STEP < 90 ? -1 : 0;
            if (side) half[side > 0] += profile[i];
            n += snprintf(line + n, sizeof(line) - n, " %.0f", profile[i]);
        }
        escape_side = half[1] >= half[0] ? 1 : -1;
        double room;
        int best = best_way(AUTO_HALF_WIDTH_CM, room);
        bool tight = false;
        if (room < AUTO_BOXED_CM) {   // nothing open at a comfortable width: will a squeeze do?
            double r;
            int b = best_way(AUTO_TIGHT_HALF_WIDTH_CM, r);
            if (r >= AUTO_BOXED_CM) { best = b; room = r; tight = true; }
        }
        double h = best * AUTO_SCAN_STEP - 90.0;
        say("%s%s -> best %+.0f degrees (room %.0f cm%s)\n", line,
               scan_vis_n ? (" + camera " + std::to_string(scan_vis_n) + " points").c_str() : "", h, room,
               tight ? ", a tight gap" : "");
        if (room < AUTO_BOXED_CM || ++scans_in_row > AUTO_MAX_SCANS) {
            say("%s: backing up and turning round\n", room < AUTO_BOXED_CM ? "Boxed in" : "Not getting anywhere");
            scans_in_row = 0;
            backup(true, now);
        } else if (fabs(h) < AUTO_MIN_TURN_DEG) {
            begin_drive(now);
            if (h != 0) start_arc(h);
        } else {
            turn(h, false, now);
        }
    }
    // the direction with the best score: room (for a corridor this wide), less for being aside;
    // a little more on the side ROBU last turned to, so it does not swing back and forth
    int best_way(double half_width, double& room) const
    {
        double best_score = -1;
        int best = SCAN_N / 2;
        room = 0;
        for (int i = 0; i < SCAN_N; i++) {
            double r = room_toward(i, half_width);
            int side = i * AUTO_SCAN_STEP > 90 ? 1 : i * AUTO_SCAN_STEP < 90 ? -1 : 0;
            double score = r / (1 + AUTO_AHEAD_BIAS * fabs(i * AUTO_SCAN_STEP - 90.0) / 90.0);
            if (side && side == last_side) score *= 1.1;
            if (score > best_score) { best_score = score; best = i; room = r; }
        }
        return best;
    }

    void turn(double deg, bool then_scan, unsigned now)
    {
        turn_goal = deg;
        turn_from = heading;
        scan_after_turn = then_scan;
        last_side = deg > 0 ? 1 : -1;
        balance = 0;   // both wheels the same in a spin
        enter(TURN, now);
        limit_edges = fabs(deg) / AUTO_DEG_PER_EDGE;
        coast_ms = (int)lround(coast_k * 1000);
    }
    void backup(bool turn_round, unsigned now)
    {
        escape = turn_round;
        backup_from = travel;
        enter(BACKUP, now);
        limit_edges = AUTO_BACKUP_MM / AUTO_MM_PER_EDGE;
    }

    // ---- driving ----
    void begin_drive(unsigned now)
    {
        recent_n = 0;
        front = -1;
        still_cm = -1;
        still_since = now;
        drive_from = travel;
        steer = 0;
        arcing = false;
        glance = 0;
        last_glance = now;
        front_from = 0;     // readings count once the head is ahead (after a scan it may be aside)
        vis_front = -1;
        last_trim = now;
        trim_el = prev_el;
        trim_er = prev_er;
        speed = AUTO_MIN_POWER;
        enter(DRIVE, now);
    }
    void start_arc(double deg)
    {
        arc_goal = deg;
        arc_from = heading;
        arcing = true;
        steer = deg > 0 ? -AUTO_STEER : AUTO_STEER;   // left: the right wheel stronger
        last_side = deg > 0 ? 1 : -1;
    }
    void do_drive(unsigned now, bool fresh, double cm, unsigned ping_t, long el, long er, double head)
    {
        dir = 1;
        // ROBU's own stop at the full stopping distance, on a single reading, without the round trip
        // (the regular stop below waits for the median of three readings and a packet each way; in
        // the simulator, at 0.8 of the distance and 100 ms each way, ROBU coasted into walls)
        stop_cm = AUTO_STOP_CM + AUTO_REACT_S * rate_edges * AUTO_MM_PER_EDGE / 10;
        if (travel - drive_from >= 200) scans_in_row = 0;
        // stuck: powered but the wheels do not turn
        if (now - since >= 400 && now - last_edge >= (unsigned)AUTO_STUCK_MS) {
            say("Stuck (the wheels do not turn): backing up\n");
            backup(false, now);
            return;
        }
        // wheels: steer an arc, or keep them even
        if (now - last_trim >= (unsigned)AUTO_TRIM_MS) {
            long wl = el - trim_el, wr = er - trim_er;
            if (arcing) {
                double left = arc_goal - (heading - arc_from);
                if (left * arc_goal <= 0 || fabs(left) < 3) { arcing = false; steer = 0; }
            } else if (now - since >= (unsigned)AUTO_TRIM_SETTLE_MS && wl + wr >= 20) {
                double err = (double)(wl - wr) / (wl + wr);
                if (err > AUTO_TRIM_TOL && trim > AUTO_TRIM_INIT - AUTO_TRIM_RANGE) trim--;
                else if (err < -AUTO_TRIM_TOL && trim < AUTO_TRIM_INIT + AUTO_TRIM_RANGE) trim++;
            }
            trim_el = el;
            trim_er = er;
            last_trim = now;
        }
        balance = trim + steer;
        // glance aside now and then while there is room ahead
        if (!glance && !arcing && front >= AUTO_GLANCE_MIN_CM && now - last_glance >= (unsigned)AUTO_GLANCE_MS) {
            glance = last_glance_side = -last_glance_side;
            arrived = 0;
        }
        if (glance) {
            int a = 90 + glance * AUTO_GLANCE_DEG;
            pan = a;
            if (fabs(head - a) > 1) return;
            if (!arrived) arrived = now ? now : 1;
            if (!fresh || cm == -1 || (int)(ping_t - arrived) < AUTO_HEAD_SETTLE_MS) return;
            double side = cm > AUTO_FAR_CM ? AUTO_FAR_CM : cm;
            if (side < AUTO_SIDE_STOP_CM) {
                say("Something %.0f cm to the %s: stopping to scan\n", side, glance > 0 ? "left" : "right");
                glance = 0;
                rest(N_SCAN, now);
                return;
            }
            if (side < AUTO_SIDE_CM) {
                say("Wall %.0f cm to the %s: steering away\n", side, glance > 0 ? "left" : "right");
                start_arc(-glance * AUTO_SIDE_TURN_DEG);
            }
            glance = 0;
            last_glance = now;
            front_from = 0;   // the head goes back ahead: readings count once it is there
            return;
        }
        pan = 90;
        if (!front_from) {
            if (fabs(head - 90) > 1) return;
            front_from = now + AUTO_HEAD_SETTLE_MS;
            recent_n = 0;
        }
        if (!fresh || cm == -1 || (int)(ping_t - front_from) < 0) return;
        recent[recent_n % 3] = cm > AUTO_FAR_CM ? AUTO_FAR_CM : cm;
        recent_n++;
        int k = recent_n < 3 ? recent_n : 3;
        double v[3];
        std::copy(recent, recent + k, v);
        std::sort(v, v + k);
        front = k == 3 ? v[1] : v[0];   // the median; the least until there are three
        double speed_cm_s = rate_edges * AUTO_MM_PER_EDGE / 10;
        double stop_cm = AUTO_STOP_CM + AUTO_REACT_S * speed_cm_s;
        if (front < stop_cm) {
            say("Obstacle %.0f cm ahead (stopping distance %.0f cm at %.0f cm/s)\n", front, stop_cm, speed_cm_s);
            rest(N_SCAN, now);
            return;
        }
        double room = front;   // the camera's room ahead too, if it is recent
        if (vis_front >= 0 && now - vis_front_t < 500) room = std::min(room, vis_front);
        double f = (room - AUTO_SLOW_CM) / (AUTO_FAST_CM - AUTO_SLOW_CM);
        f = f < 0 ? 0 : f > 1 ? 1 : f;
        speed = (int)(AUTO_MIN_POWER + f * (AUTO_MAX_POWER - AUTO_MIN_POWER));
        // stuck against something soft: the wheels turn but the distance does not change
        bool in_range = front < AUTO_FAR_CM;
        if (in_range && (still_cm < 0 || fabs(front - still_cm) >= 1.5)) {
            still_cm = front;
            still_since = now;
            still_travel = travel;
        } else if (in_range && now - still_since >= 800 && travel - still_travel >= 100) {
            say("Stuck (the distance does not change): backing up\n");
            backup(false, now);
        }
    }
};

#endif
