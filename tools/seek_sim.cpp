// Offline test of Find Mickey as it runs now: mickey_seeker.h and avoider.h (the decisions, on the remote's
// computer) and follow_target.h (Follow Mickey: the head's tracking, the doll's distance from its box), all
// unchanged, driving a simulated ROBU in a simulated flat. ROBU carries out each step like RCBot3 (ROBU3B: edge
// limits, its own sonar stop, the straight lock, the head at 400 degrees a second), with Wi-Fi delays between,
// and the camera's frames reach the remote late (as on ROBU) with the Mickey model's boxes made up from what
// the camera would see.
//
// The models are ROBU's own (2026-12-26, ~/ROBU_runs/sims/model: extract_model.py, detect_model.py over the ride
// logs): the wheels' edges/s by PWM on the floor, spins of ~290 degrees a second at PWM 440, Find Mickey's
// turns ending 9 (left) / 15 (right) degrees past what was asked, telemetry every ~28 ms, Wi-Fi 9 ms median
// extra (20 ms p90), sonar within 0.5 cm, the Mickey model's hit rate, scores, box shape and jitter by the
// doll's size in the picture (from running it on ROBU's frames, without the run with another Mickey toy on a
// shelf). Assumed (not measurable from the
// logs): spins really turn 1 +- 5% of what the encoders say, the heading wanders 3 degrees a metre driving,
// a doll is not recognised in a frame blurred by a spin (and seldom with the head moving fast), false boxes
// in 0.3% of frames. From ride 20261227_102818: decoys the Mickey model takes for the doll now and then (an air
// purifier, a vacuum cleaner; SIM_DECOYS, default 2 a flat), the general model's teddy bears over the doll by its
// size (VERIFY; SIM_VERIFY=0: every box verified, as before), the turn check's success per still moment.
// OLD_CODE (the comparison with the committed code, its headers in another folder): without what came after.
//
//   make SEEK_SIM && ./seek_sim.exe <scenario.txt> <seed> <out.json> [max seconds 480] [detector scale 1]
//   ./seek_sim.exe --spin-cal          the simulated ROBU's turns past the asked angle, to compare with ROBU's
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <array>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include "../vision/yolox_detector.h"
#define private public   // the simulator reads the seeker's map of looked-at directions, for the animation
#include "../vision/follow_target.h"
#include "../main/mickey_seeker.h"
#include "../vision/turn_check.h"
static const double TURN_MATCH_MOTION_CM = 15;   // as turn_match.h (which needs OpenCV's features)
#undef private
using namespace std;

// ---------------- the flat ----------------
struct Seg { double x1, y1, x2, y2; bool thin = false; };   // thin: a leg or post (a box 6 cm or less a side)
struct Room { string name; double x0, y0, x1, y1; };
vector<Seg> walls;
vector<Room> rooms;
double mx = 0, my = 0;                       // Mickey (on the floor)
const double SPECULAR_DEG = 40;              // the sonar hears a wall only within this of square on (or its corners)
const double THIN_HEARD_CM = 25;             // ... and a thin leg only this close
double ray(double x, double y, double a, bool sonar) {
    double best = 1e9, dx = cos(a), dy = sin(a);
    for (auto& s : walls) {
        double ex = s.x2 - s.x1, ey = s.y2 - s.y1, den = dx * ey - dy * ex;
        if (fabs(den) < 1e-12) continue;
        double t = ((s.x1 - x) * ey - (s.y1 - y) * ex) / den, u = ((s.x1 - x) * dy - (s.y1 - y) * dx) / den;
        if (!(t > 0 && u >= 0 && u <= 1) || t >= best) continue;
        if (sonar && s.thin && t > THIN_HEARD_CM) continue;   // thin legs: the sonar misses them (the aquarium stand, 1445 s)
        if (sonar) {
            double len = hypot(ex, ey), inc = acos(min(1.0, fabs(dx * ey - dy * ex) / len)) * 180 / M_PI;
            double from_end = min(u, 1 - u) * len;
            if (inc > SPECULAR_DEG && from_end > 3) { best = min(best, 1e8); continue; }   // blocks, no echo
        }
        best = t;
    }
    return best >= 1e8 ? 1e9 : best;
}
// the floor camera (floor_vision.h on the remote): FLOOR_STRIPS strips across the view, each the range along the floor
// to the nearest thing standing on it (-1 none within FLOOR_MAX_CM); the floor ends at the picture's bottom about
// FLOOR_MIN_CM out. Ride 20261227_115203: calibrated and valid nearly always; nearest over the strips 24/29/108 cm
// (p10/50/90), usually nearer than the sonar (it sees legs and walls met at a slant). Now and then a strip misses
// (FLOOR_MISS) or finds a flat edge on the floor (a rug, a seam: FLOOR_FALSE)
const int FLOOR_STRIPS = 32;
const double FLOOR_HALF_DEG = 24.8, FLOOR_MAX_CM = 250, FLOOR_MIN_CM = 14, FLOOR_NOISE = 0.05;
double FLOOR_MISS = 0.05, FLOOR_FALSE = 0.01;
std::mt19937 frng;   // its own, so the rest of the run stays as it was
int floor_view(double x, double y, double look, double* ang, double* rng_out) {
    uniform_real_distribution<double> u(0, 1);
    normal_distribution<double> nd(0, 1);
    for (int i = 0; i < FLOOR_STRIPS; i++) {
        double a = -FLOOR_HALF_DEG + (i + 0.5) * 2 * FLOOR_HALF_DEG / FLOOR_STRIPS, w = FLOOR_HALF_DEG / FLOOR_STRIPS;
        double d = 1e9;
        for (double o = -w * 0.8; o <= w * 0.81; o += w * 0.8) {
            double b = look + (a + o) * M_PI / 180, r = ray(x, y, b, false);
            d = min(d, r * cos((a + o) * M_PI / 180) / cos(a * M_PI / 180));
        }
        double r = d > FLOOR_MAX_CM ? -1 : max(FLOOR_MIN_CM, d * (1 + FLOOR_NOISE * nd(frng)));
        if (u(frng) < FLOOR_MISS) r = -1;
        if (u(frng) < FLOOR_FALSE) { double f = 30 + 170 * u(frng); if (r < 0 || f < r) r = f; }
        ang[i] = a;
        rng_out[i] = r;
    }
    return FLOOR_STRIPS;
}
bool blocked(double x0, double y0, double x1, double y1) {   // a wall or furniture between two points
    for (auto& s : walls) {
        double d1x = x1 - x0, d1y = y1 - y0, d2x = s.x2 - s.x1, d2y = s.y2 - s.y1, den = d1x * d2y - d1y * d2x;
        if (fabs(den) < 1e-12) continue;
        double t = ((s.x1 - x0) * d2y - (s.y1 - y0) * d2x) / den, u = ((s.x1 - x0) * d1y - (s.y1 - y0) * d1x) / den;
        if (t > 1e-6 && t < 1 - 1e-6 && u >= 0 && u <= 1) return true;
    }
    return false;
}
double seg_dist(double px, double py, const Seg& s) {
    double ex = s.x2 - s.x1, ey = s.y2 - s.y1, t = ((px - s.x1) * ex + (py - s.y1) * ey) / (ex * ex + ey * ey);
    t = max(0.0, min(1.0, t));
    return hypot(px - s.x1 - t * ex, py - s.y1 - t * ey);
}
string room_of(double x, double y) {
    for (auto& r : rooms) if (x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1) return r.name;
    return "?";
}

// ---------------- ROBU's wheels (measured: extract_model.py) ----------------
// edges/s by PWM on the floor, driving ahead: the left wheel is the stronger
double curve(double pwm, bool left) {
    static const double P[] = {340, 360, 380, 400, 420, 440, 460, 480, 500, 700};
    static const double L[] = {0, 24, 46, 79, 86, 95, 108, 121, 125, 125};
    static const double R[] = {21, 31, 45, 57, 67, 78, 87, 99, 107, 110};
    const double* v = left ? L : R;
    if (pwm < 335) return 0;
    if (pwm <= P[0]) return v[0];
    for (int i = 0; i < 9; i++) if (pwm <= P[i + 1]) return v[i] + (v[i + 1] - v[i]) * (pwm - P[i]) / (P[i + 1] - P[i]);
    return v[9];
}
double SPIN_FACTOR = 0.75;                   // spinning, the wheels scrub: 0.75 of the driving speed (290 deg/s at 440)
double TAU_ON = 0.08, TAU_OFF_L = 0.25, TAU_OFF_R = 0.09;
double TAU_SPIN_OFF[2] = {0.13, 0.158};   // a spin coasting (left, right): tuned by --spin-cal to ROBU's turns
const double TRACK = 14.6, MMPE = 0.51,   // (14.6: 4.0 degrees an edge in a spin, as measured)
             R_BOT = 10, DT = 0.002;

std::mt19937 rng;
double U() { return uniform_real_distribution<double>(0, 1)(rng); }
double N(double sd) { return normal_distribution<double>(0, sd)(rng); }

struct Step { unsigned at; int goal, dir, speed, balance, pan, tilt, coast, flags; double limit, stop; };
struct Tele { unsigned at, ms, pings, ping_t; double cm; long el, er; int pan, tilt, dir, done, why; };

// ROBU: the plant (wheels, head, sonar) and RCBot3's step handling
// SIM_ODO_DEBUG=1: the heading error each kind of motion adds (the true turn less what the seeker's
// odometry makes of the same wheel motion), summed per motion; printed at the end
double odo_err2[5] = {0}, odo_err_seg = 0; int odo_n[5] = {0}, odo_cls = -1;
const char* ODO_NAME[5] = {"spin", "coast after a spin", "drive", "coast after a drive", "against a wall"};
struct Robu {
    double x = 0, y = 0, th = 0;             // cm, rad
    double vl = 0, vr = 0, accl = 0, accr = 0, cam = 90, tilt = 90, cur_pwm = 0;
    long el = 0, er = 0;
    int cur_dir = 0;
    double spin_k = 1;                       // this spin: how far ROBU really turns per encoder degree
    double coast_k = 0.5;                    // a stop after a straight drive: the share of the wheels' unequal
                                             // coasting that turns ROBU (the video: about half, 2026-12-26)
    int last_dir = 0;
    int spin_dir_seen = 0;
    // sonar
    unsigned pings = 0, ping_t = 0, next_ping = 0, ping_done = 0, ping_start = 0, head_still_since = 0;
    double sample = 500, ping_val = 0, still_pan = -1, still_tilt = -1;
    bool ping_busy = false;
    // RCBot3's brain step
    Step cmd = {0, -1, 0, 0, 0, 90, 90, 0, 0, 0, 0};
    bool brain_on = false, counting = false, ended = false;
    int goal = -1, done_goal = -1, done_why = 0;
    long gel = 0, ger = 0, rate_e = 0;
    unsigned rate_t = 0, brain_rx = 0;
    double edge_rate = 0;
    unsigned last_contact = 0, last_contact_end = 0;
    int hits = 0, doll_touches = 0; bool was_hit = false, was_doll = false; double travelled = 0;
    std::function<void(const char*)> on_hit;   // a collision: what was hit
    double body_rate = 0, head_rate = 0;     // deg/s now (for the camera's blur)

    void receive(const Step& s, unsigned now) {
        brain_rx = now;
        if (s.goal < 0) { brain_on = false; return; }
        brain_on = true;
        if (s.goal != goal) { goal = s.goal; counting = false; ended = false; }
        cmd = s;
    }
    double sonar_now(double& dl) {   // a ping's reading now (cm; 500 nothing in range)
        double a = th + (cam - 90) * M_PI / 180, d = 1e9;
        for (double o = -12; o <= 12; o += 1) d = min(d, ray(x, y, a + o * M_PI / 180, true) / cos(o * M_PI / 180 * 0.5));
        // the doll is soft: an echo only close, and only now and then
        double md = hypot(mx - x, my - y), mb = fabs(remainder(atan2(my - y, mx - x) - a, 2 * M_PI)) * 180 / M_PI;
        if (md < 45 && mb < 14 && U() < 0.5) d = min(d, md - 5);
        dl = d;
        return d > 400 ? 500 : d + N(0.5);
    }
    // one 2 ms tick; returns true when ROBU wants to send telemetry now
    bool tick(unsigned now, bool& fresh) {
        if (brain_on && now - brain_rx > 300) brain_on = false;   // RCBot3's watchdog
        if (!ping_busy && now >= next_ping) {
            ping_busy = true; ping_start = now;
            double d;
            ping_val = sonar_now(d);
            ping_done = now + (unsigned)(d > 400 ? 30 : d * 0.058) + 1;
        }
        fresh = false;
        if (ping_busy && now >= ping_done) { ping_busy = false; sample = ping_val; ping_t = ping_start; pings++; next_ping = now + 40; fresh = true; }
        if (now - rate_t >= 50) { if (rate_t) edge_rate = (el + er - rate_e) / 2.0 / ((now - rate_t) / 1000.0); rate_e = el + er; rate_t = now; }
        bool tele_now = fresh && brain_on;
        if (brain_on && !ended && cmd.dir) {
            if (!counting && cur_dir == cmd.dir) { counting = true; gel = el; ger = er; }
            double done = counting ? ((el - gel) + (er - ger)) / 2.0 : 0;
            int why = 0;
            bool loose = cmd.flags & 2;
            if (cmd.limit > 0 && counting && done + edge_rate * cmd.coast / 1000.0 >= cmd.limit) why = 1;
            else if (cmd.stop > 0 && cmd.dir == 1 && fresh && sample >= 0 && sample < 500 &&
                     (loose ? fabs(cam - 90) < 12 : fabs(cam - 90) < 2 && (int)(ping_t - head_still_since) >= 60) &&
                     sample < cmd.stop) why = 2;
            if (why) { ended = true; done_goal = goal; done_why = why; tele_now = true; }
        }
        int tdir = brain_on ? (ended ? 0 : cmd.dir) : 0, tspeed = cmd.speed, tbal = brain_on ? cmd.balance : 0;
        double tpan = brain_on ? cmd.pan : cam, ttilt = brain_on ? cmd.tilt : tilt;
        // head: straight there at 400 degrees a second (RCBot3's BRAIN_HEAD_DEG_PER_S)
        double hstep = 400 * DT, dp = tpan - cam, dtl = ttilt - tilt, p0 = cam, t0 = tilt;
        cam += dp > hstep ? hstep : dp < -hstep ? -hstep : dp;
        tilt += dtl > hstep ? hstep : dtl < -hstep ? -hstep : dtl;
        head_rate = max(fabs(cam - p0), fabs(tilt - t0)) / DT;
        if (fabs(cam - still_pan) > 0.05 || fabs(tilt - still_tilt) > 0.05) { still_pan = cam; still_tilt = tilt; head_still_since = now; }
        // motors, ramping as RCBot3 (3000 PWM/s up, 8000 down, 300 to start)
        double want = tdir ? tspeed : 0;
        if (cur_dir != tdir) {
            if (cur_pwm > 300) cur_pwm -= 8000 * DT;
            else { cur_pwm = 0; if (tdir) cur_pwm = min(want, 300.0); cur_dir = tdir; }
        } else if (cur_dir) {
            if (cur_pwm < want) cur_pwm = min(want, cur_pwm + 3000 * DT); else cur_pwm = max(want, cur_pwm - 8000 * DT);
        }
        int sl = (cur_dir == 2 || cur_dir == 4) ? -1 : 1, sr = (cur_dir == 3 || cur_dir == 4) ? -1 : 1;
        double tl, tr;
        bool lock = (cmd.flags & 1) && (cur_dir == 1 || cur_dir == 4) && brain_on;
        double k = pow(1.05, abs(tbal));   // the balance in steps of 5% (RCBot3's balance_percent)
        if (lock) {   // the straight lock: both wheels at the same speed, the balance steering by its ratio
            double base = (curve(cur_pwm, true) + curve(cur_pwm, false)) / 2;
            tl = base * (tbal > 0 ? k : 1); tr = base * (tbal < 0 ? k : 1);
        } else {
            double pl = tbal > 0 ? cur_pwm * k : cur_pwm, pr = tbal < 0 ? cur_pwm * k : cur_pwm;
            tl = curve(pl, true); tr = curve(pr, false);
        }
        tl = cur_dir ? sl * tl : 0; tr = cur_dir ? sr * tr : 0;
        bool spinning = cur_dir == 2 || cur_dir == 3;
        if (spinning) { tl *= SPIN_FACTOR; tr *= SPIN_FACTOR; }
        if (spinning && spin_dir_seen != cur_dir) spin_k = 1 + N(0.05);   // a new spin: its own slip
        if (!cur_dir && (last_dir == 1 || last_dir == 4)) coast_k = std::max(0.1, 0.5 + N(0.15));   // a stop: its own
        last_dir = cur_dir;
        if (cur_dir) spin_dir_seen = cur_dir;
        bool was_spin = spin_dir_seen == 2 || spin_dir_seen == 3;
        double ts = TAU_SPIN_OFF[spin_dir_seen == 3];
        double taul = cur_dir ? TAU_ON : was_spin ? ts : TAU_OFF_L, taur = cur_dir ? TAU_ON : was_spin ? ts : TAU_OFF_R;
        vl += (tl - vl) * (1 - exp(-DT / taul)); vr += (tr - vr) * (1 - exp(-DT / taur));
        if (!cur_dir && fabs(vl) < 8) vl = 0;
        if (!cur_dir && fabs(vr) < 8) vr = 0;
        if (!cur_dir && !vl && !vr) spin_dir_seen = 0;
        double dl = vl * DT * MMPE, dr = vr * DT * MMPE, ds = (dl + dr) / 2;
        bool spin_motion = fabs(dr - dl) > fabs(dl + dr);
        double dth = (dr - dl) / TRACK * (spin_motion ? spin_k : !cur_dir ? coast_k : 1) + N(0.052 * sqrt(fabs(ds) / 100 + 1e-12));
        double nx = x + ds * cos(th), ny = y + ds * sin(th);
        bool hit = false, doll = hypot(nx - mx, ny - my) < R_BOT + 6;   // the doll itself (soft: a touch)
        for (auto& s : walls) if (seg_dist(nx, ny, s) < R_BOT) hit = true;
        if (hit) last_contact = now;
        if (hit && !was_hit && now - last_contact_end > 1500) {   // a new collision (not the same one again)
            hits++;
            if (on_hit) on_hit(cur_dir == 1 ? "driving ahead" : cur_dir == 4 ? "backing up" : cur_dir ? "spinning" : "coasting");
        }
        if (doll && !was_doll) doll_touches++;
        if (!hit && was_hit) last_contact_end = now;
        was_hit = hit; was_doll = doll;
        hit = hit || doll;
        if (!hit) { x = nx; y = ny; travelled += fabs(ds); }
        {   // the odometry's view of this step (as mickey_seeker.h's odometry())
            int cls = hit ? 4 : spinning ? 0 : (cur_dir == 1 || cur_dir == 4) ? 2 : (vl || vr) ? (was_spin ? 1 : 3) : -1;
            double est = AUTO_DEG_PER_EDGE / 2 * (vr - vl) * DT * (cls == 3 ? SEEK_COAST_TURN_SHARE : 1);
            if (cls != odo_cls) {
                if (odo_cls >= 0) { odo_err2[odo_cls] += odo_err_seg * odo_err_seg; odo_n[odo_cls]++; }
                odo_cls = cls; odo_err_seg = 0;
            }
            if (cls >= 0) odo_err_seg += dth * 180 / M_PI - est;
        }
        th += dth;
        body_rate = fabs(dth) / DT * 180 / M_PI;
        accl += fabs(vl * DT); accr += fabs(vr * DT);
        while (accl >= 1) { accl -= 1; el++; }
        while (accr >= 1) { accr -= 1; er++; }
        return brain_on && tele_now;
    }
};

// ---------------- the camera and the Mickey model (measured: detect_model.py) ----------------
const double F = 692, W = 640, H = 480, CAM_PITCH = 11.5, CAM_H = 3.6, DOLL_W = 15.2, DOLL_H = 25.4;
double DET_SCALE = 1;
// hit rate on the whole frame by box height (px); a magnified tile sees a box twice as big
double p_hit(double h) {
    static const double HB[] = {0, 20, 25, 35, 50, 70, 100, 140, 200, 300, 2000};
    static const double PB[] = {0, 0.15, 0.45, 0.7, 0.9, 0.93, 0.92, 0.87, 0.94, 0.99, 0.99};
    for (int i = 0; i < 10; i++) if (h < HB[i + 1]) return PB[i] + (PB[i + 1] - PB[i]) * (h - HB[i]) / (HB[i + 1] - HB[i]);
    return 0.99;
}
double score_med(double h) { return h < 35 ? 0.5 : h < 50 ? 0.5 : h < 70 ? 0.78 : 0.82; }   // ~4 m: 0.49
struct Pose { unsigned t; double x, y, th, pan, tilt, body_rate, head_rate; };

// what the camera shows of the doll in a frame taken at pose p: the doll's box, or none.
// truth_visible: in the view and not hidden (for the record), whatever the detector makes of it
bool doll_box(const Pose& p, const cv::Rect* zoom, cv::Rect& box, float& score, bool& truth_visible, cv::Rect* shown_box = nullptr) {
    truth_visible = false;
    double d = hypot(mx - p.x, my - p.y);
    if (d < 5) return false;
    double yaw = p.th + (p.pan - 90) * M_PI / 180;
    double rel = remainder(atan2(my - p.y, mx - p.x) - yaw, 2 * M_PI);
    if (fabs(rel) > 80 * M_PI / 180) return false;
    double axis_up = (90 - p.tilt) + CAM_PITCH;                            // degrees above level
    double up = atan((DOLL_H / 2 - CAM_H) / d) * 180 / M_PI - axis_up;     // the doll's middle against the axis
    double cx = W / 2 - F * tan(rel), cy = H / 2 - F * tan(up * M_PI / 180);
    double bh = F * DOLL_H / d, bw = F * DOLL_W / d;
    // hidden? rays to its left edge, middle and right edge (at the camera's height: furniture is solid)
    double nx = -(my - p.y) / d, ny = (mx - p.x) / d;
    int seen = 0; bool left_ok = false, right_ok = false;
    for (int k = -1; k <= 1; k++) {
        double tx = mx + k * nx * DOLL_W / 2 * 0.9, ty = my + k * ny * DOLL_W / 2 * 0.9;
        bool ok = !blocked(p.x, p.y, tx, ty);
        seen += ok;
        if (k == -1) right_ok = ok; else if (k == 1) left_ok = ok;
    }
    if (seen == 0) return false;
    double x0 = cx - bw / 2, x1 = cx + bw / 2, y0 = cy - bh / 2, y1 = cy + bh / 2;
    if (seen < 3) {   // one side hidden: the box covers the rest
        if (!left_ok) x0 = cx; else if (!right_ok) x1 = cx;
    }
    double vx0 = max(0.0, x0), vx1 = min(W, x1), vy0 = max(0.0, y0), vy1 = min(H, y1);
    if (vx1 - vx0 < 4 || vy1 - vy0 < 4) return false;
    double shown = (vx1 - vx0) * (vy1 - vy0) / ((x1 - x0) * (y1 - y0));
    bool overfills = bh > H * 0.9;
    if (shown < 0.45 && !overfills) return false;   // mostly out of the frame
    truth_visible = true;
    if (shown_box) *shown_box = cv::Rect((int)lround(vx0), (int)lround(vy0), (int)lround(vx1 - vx0), (int)lround(vy1 - vy0));
    // the detector: by size; a tile magnifies 2x (where the box is in it); blur from a spin or a fast head
    double h = vy1 - vy0, p_ = p_hit(bh);
    bool in_zoom = zoom && cx > zoom->x && cx < zoom->x + zoom->width && cy > zoom->y && cy < zoom->y + zoom->height;
    if (zoom) p_ = in_zoom ? (bh < 150 ? p_hit(2 * bh) : 0.5 * p_hit(bh)) : 0;   // a zoom frame looks only there
    if (seen < 3) p_ *= seen == 2 ? 0.7 : 0.3;
    if (p.body_rate > 60) p_ *= 0.1;
    if (p.head_rate > 150) p_ *= 0.4;
    p_ *= DET_SCALE;
    if (d > 650) p_ = 0;
    if (U() >= p_) return false;
    // the box as the model draws it: wider than the doll (height 1.4 x width, measured), jitter
    double hh = h * (1 + N(0.03)), ww = min(hh, bh) / max(0.9, 1.4 + N(0.15));
    if (vx0 <= 0 || vx1 >= W || seen < 3) ww = vx1 - vx0;   // cut or half hidden: as shown
    double ccx = (vx0 + vx1) / 2 + N(0.04 * ww), ccy = (vy0 + vy1) / 2 + N(0.04 * hh);
    int bx = (int)lround(max(0.0, ccx - ww / 2)), by = (int)lround(max(0.0, ccy - hh / 2));
    box = cv::Rect(bx, by, (int)lround(min(W - bx, ww)), (int)lround(min(H - by, hh)));
    score = (float)max(0.25, min(0.97, score_med(bh) + N(0.09)));
    return box.width > 2 && box.height > 2;
}

// ---------------- what fools the Mickey model, and the general model (ride 20261227_102818) ----------------
// Decoys: things the Mickey model takes for the doll now and then (an air purifier's grille, a vacuum cleaner):
// on that ride their boxes came in runs while ROBU faced them, scores 0.25-0.85 (median ~0.45, a fifth 0.6 or
// more), shaped 1.3-2 x as tall as wide, at all sizes up to overfilling the view from 33 cm. Here each a solid
// 24 cm box whose front shows as a doll-like box (DECOY_H_CM tall at DECOY_MID_CM up) in DECOY_P of the frames
// it is in view (on the ride's first search 0.7% of all frames had such a box). The general model (VERIFY in follow_target.h) never saw a teddy bear on them (0 of 66 near
// boxes); over the doll it did by the box's height: 0 below 48 px, 10% to 80, 69% to 120, 80% to 200, 87%
// above; boxes cut by one frame edge 27%, overfilling 14%. All drawn from their own random numbers (the rest
// of a run is the same without decoys).
struct Decoy { double x, y; };
vector<Decoy> decoys;
const double DECOY_SIZE = 24, DECOY_H_CM = 22, DECOY_MID_CM = 15;
double DECOY_P = 0.12;   // SIM_DECOY_P (0.76% of the frames then have a decoy box: 0.7% on the ride)
std::mt19937 drng;
double dU() { return uniform_real_distribution<double>(0, 1)(drng); }
double dN(double sd) { return normal_distribution<double>(0, sd)(drng); }
double p_general(double h, int cut_sides) {
    if (cut_sides >= 2) return 0.14;
    if (cut_sides == 1) return 0.27;
    static const double HB[] = {0, 48, 80, 120, 200, 2000};
    static const double PB[] = {0, 0.10, 0.69, 0.80, 0.87};
    for (int i = 0; i < 5; i++) if (h < HB[i + 1]) return PB[i];
    return 0.87;
}
// the Mickey model's box on a decoy in this frame, if any
bool decoy_box(const Pose& p, const Decoy& dc, const cv::Rect* zoom, cv::Rect& box, float& score) {
    double d = hypot(dc.x - p.x, dc.y - p.y) - DECOY_SIZE / 2;
    if (d < 15 || d > 450) return false;
    double yaw = p.th + (p.pan - 90) * M_PI / 180;
    double rel = remainder(atan2(dc.y - p.y, dc.x - p.x) - yaw, 2 * M_PI);
    if (fabs(rel) > 70 * M_PI / 180) return false;
    double fx = dc.x - (DECOY_SIZE / 2 + 1) * cos(atan2(dc.y - p.y, dc.x - p.x)), fy = dc.y - (DECOY_SIZE / 2 + 1) * sin(atan2(dc.y - p.y, dc.x - p.x));
    if (blocked(p.x, p.y, fx, fy)) return false;
    double axis_up = (90 - p.tilt) + CAM_PITCH;
    double up = atan((DECOY_MID_CM - CAM_H) / d) * 180 / M_PI - axis_up;
    double cx = W / 2 - F * tan(rel), cy = H / 2 - F * tan(up * M_PI / 180);
    double bh = F * DECOY_H_CM / d, bw = bh / (1.5 + dN(0.15));
    if (cx < 0 || cx > W || cy + bh / 2 < 0 || cy - bh / 2 > H) return false;
    double pp = DECOY_P;
    if (zoom) pp = (cx > zoom->x && cx < zoom->x + zoom->width && cy > zoom->y && cy < zoom->y + zoom->height) ? 1.5 * DECOY_P : 0;
    if (p.body_rate > 60) pp *= 0.1;
    if (dU() >= pp) return false;
    double x0 = max(0.0, cx - bw / 2), x1 = min(W, cx + bw / 2), y0 = max(0.0, cy - bh / 2), y1 = min(H, cy + bh / 2);
    if (x1 - x0 < 4 || y1 - y0 < 4) return false;
    box = cv::Rect((int)lround(x0), (int)lround(y0), (int)lround(x1 - x0), (int)lround(y1 - y0));
    score = (float)max(0.25, min(0.85, 0.47 + dN(0.12)));
    return true;
}

// ---------------- the simulation ----------------
struct Ev { double t; string text; };
string esc(const string& s) {
    string o;
    for (char c : s) { if (c == '"' || c == '\\') o += '\\'; if (c == '\n') continue; o += c; }
    return o;
}

int spin_cal() {   // ROBU's spins on their own: how far past the asked angle they end (encoders)
    for (int side = 2; side <= 3; side++) {
        double sum = 0; int n = 0;
        for (double asked : {25.0, 40.0, 55.0, 70.0, 85.0}) for (int rep = 0; rep < 6; rep++) {
            Robu r; walls.clear(); mx = my = 1e5;
            unsigned now = 2;
            Step s = {0, 1, side, AUTO_TURN_POWER, 0, 90, 90, (int)lround(AUTO_TURN_COAST_S * 1000), 0, asked / AUTO_DEG_PER_EDGE, 0};
            for (; now < 4000; now += 2) {
                if (now % 20 == 0) r.receive(s, now);
                bool f; r.tick(now, f);
            }
            double turned = (r.el + r.er) / 2.0 * AUTO_DEG_PER_EDGE;
            sum += turned - asked; n++;
        }
        printf("%s: turned %.1f degrees past the asked angle on average (ROBU, Find Mickey's turns: left 9.4, right 14.8)\n",
               side == 2 ? "left" : "right", sum / n);
    }
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 1 && !strcmp(argv[1], "--spin-cal")) {
        if (argc > 3) { TAU_SPIN_OFF[0] = atof(argv[2]); TAU_SPIN_OFF[1] = atof(argv[3]); }
        return spin_cal();
    }
    if (argc < 4) { fprintf(stderr, "seek_sim.exe <scenario.txt> <seed> <out.json> [max s] [detector scale]\n"); return 1; }
    int seed = atoi(argv[2]);
    double T = argc > 4 ? atof(argv[4]) : 480;
    DET_SCALE = argc > 5 ? atof(argv[5]) : 1;
    rng.seed(seed * 7919 + 17);
    Robu robu;
    double start_h = 0;
    {
        ifstream in(argv[1]);
        string line;
        while (getline(in, line)) {
            istringstream ss(line); string k; ss >> k;
            if (k == "wall") { Seg s; ss >> s.x1 >> s.y1 >> s.x2 >> s.y2; walls.push_back(s); }
            else if (k == "box") { double x, y, w, h; ss >> x >> y >> w >> h;
                bool th = w <= 6 && h <= 6;
                walls.push_back({x, y, x + w, y, th}); walls.push_back({x + w, y, x + w, y + h, th});
                walls.push_back({x + w, y + h, x, y + h, th}); walls.push_back({x, y + h, x, y, th}); }
            else if (k == "room") { Room r; ss >> r.name >> r.x0 >> r.y0 >> r.x1 >> r.y1; rooms.push_back(r); }
            else if (k == "robu") { ss >> robu.x >> robu.y >> start_h; }
            else if (k == "mickey") { ss >> mx >> my; }
            else if (k == "decoy") { Decoy d; ss >> d.x >> d.y; decoys.push_back(d); }
        }
    }
    // each run its own start: a little off the scenario's place and heading
    robu.x += N(8); robu.y += N(8); start_h += N(10);
    robu.th = start_h * M_PI / 180;
    mx += N(5); my += N(5);
    // decoys (SIM_DECOYS, default 2): the scenario's, else at random on open floor in its rooms, away from the
    // doll and the start; each a solid box
    drng.seed(seed * 15485863 + 11);
    frng.seed(seed * 2654435761u + 5);
    if (getenv("SIM_FLOOR_MISS")) FLOOR_MISS = atof(getenv("SIM_FLOOR_MISS"));
    if (getenv("SIM_FLOOR_FALSE")) FLOOR_FALSE = atof(getenv("SIM_FLOOR_FALSE"));
    if (getenv("SIM_DECOY_P")) DECOY_P = atof(getenv("SIM_DECOY_P"));
    int n_decoys = getenv("SIM_DECOYS") ? atoi(getenv("SIM_DECOYS")) : 2;
    if ((int)decoys.size() > n_decoys) decoys.resize(n_decoys);
    for (int tries = 0; (int)decoys.size() < n_decoys && tries < 5000 && !rooms.empty(); tries++) {
        const Room& r = rooms[(size_t)(dU() * rooms.size()) % rooms.size()];
        Decoy d{r.x0 + 30 + dU() * max(1.0, r.x1 - r.x0 - 60), r.y0 + 30 + dU() * max(1.0, r.y1 - r.y0 - 60)};
        if (hypot(d.x - mx, d.y - my) < 120 || hypot(d.x - robu.x, d.y - robu.y) < 80) continue;
        bool ok = true;
        for (auto& w : walls) if (seg_dist(d.x, d.y, w) < DECOY_SIZE / 2 + 25) { ok = false; break; }
        for (auto& o : decoys) if (hypot(d.x - o.x, d.y - o.y) < 100) ok = false;
        if (ok) decoys.push_back(d);
    }
    for (auto& d : decoys) {
        double x = d.x - DECOY_SIZE / 2, y = d.y - DECOY_SIZE / 2, w = DECOY_SIZE;
        walls.push_back({x, y, x + w, y}); walls.push_back({x + w, y, x + w, y + w});
        walls.push_back({x + w, y + w, x, y + w}); walls.push_back({x, y + w, x, y});
    }
    bool verify_on = !getenv("SIM_VERIFY") || atoi(getenv("SIM_VERIFY")) != 0;
#ifndef OLD_CODE
    // the exit-finding and wall-crash knobs (the headers' defaults unless set)
    auto envi = [](const char* k, long d) { const char* v = getenv(k); return v ? atol(v) : d; };
    MAP_SEEN_KEEP_MS = (unsigned)envi("SIM_SEEN_KEEP_S", MAP_SEEN_KEEP_MS / 1000) * 1000;
    MAP_OCC_KEEP_MS = (unsigned)envi("SIM_OCC_KEEP_S", MAP_OCC_KEEP_MS / 1000) * 1000;
    MAP_GOAL_GAIN = envi("SIM_GOAL_GAIN", MAP_GOAL_GAIN) != 0;
    SEEK_GOAL_COMMIT = envi("SIM_GOAL_COMMIT", SEEK_GOAL_COMMIT) != 0;
    SEEK_FLOOR_MAP = envi("SIM_FLOOR_MAP", SEEK_FLOOR_MAP) != 0;
    SEEK_CAM_STOP = envi("SIM_CAM_STOP", SEEK_CAM_STOP) != 0;
    MAP_FLOOR_HIT = (int)envi("SIM_FLOOR_HIT", MAP_FLOOR_HIT);
#endif

    // the remote
    Avoider avoider;
    MickeySeeker seeker(avoider);
    FollowTarget follow;
#ifndef OLD_CODE
    follow.verify_on = verify_on;
#endif
    vector<Ev> events;
    unsigned now = 2;
    const unsigned MAC0 = 1000, ROBU0 = 7000;   // the two clocks differ (as they do)
    auto mac = [&](unsigned t) { return t + MAC0; };
    robu.on_hit = [&](const char* how) {
        char m[200];
        snprintf(m, sizeof(m), "SIM: COLLISION %s at (%.0f, %.0f), phase \"%s\", avoider %d, sonar %.0f cm, head %.0f", how, robu.x, robu.y,
                 MickeySeeker::text(seeker.code()), avoider.code(), robu.sample, robu.cam);
        events.push_back({now / 1000.0, m});
    };
    auto truth_ahead = [&]() {   // the true room ahead in ROBU's corridor (cm from its centre), for the log
        double best = 1e9;
        for (double side = -16; side <= 16.1; side += 4) {
            double ox = robu.x - side * sin(robu.th), oy = robu.y + side * cos(robu.th);
            best = min(best, ray(ox, oy, robu.th, false));
        }
        return best;
    };
    seeker.log = [&](const char* text) { string t(text); while (!t.empty() && t.back() == '\n') t.pop_back();
        if (t.find("floor camera") != string::npos || t.find("map just ahead") != string::npos) t += " [SIM: truly " + to_string((int)truth_ahead()) + " cm]";
        events.push_back({now / 1000.0, t}); };
    avoider.log = [&](const char* text) { string t(text); while (!t.empty() && t.back() == '\n') t.pop_back(); events.push_back({now / 1000.0, "avoider: " + t}); };
    deque<Step> to_robu; deque<Tele> to_mac;
    exponential_distribution<double> wifi(1.0 / 7);
    auto delay = [&]() { return (unsigned)lround(3 + wifi(rng) + (U() < 0.01 ? 150 : 0)); };
    double rpan = 90, rtilt = 90;                 // the remote's head angles (Follow Mickey's aim)
    unsigned search_seen = 0, reject_seen = 0, mac_pings = 0, last_tele_sent = 0, next_frame = 40;
    int last_done = -1;
    bool started = false, zoom_pending = false; cv::Rect zoom_roi; unsigned mickey_turn = 0;
    unsigned body_moved_mac = 0;
    int oracle = getenv("SIM_ORACLE") ? atoi(getenv("SIM_ORACLE")) : 0;   // the remote: ROBU last turned or backed up (its telemetry's dir)
    bool floor_on = !getenv("SIM_FLOOR") || atoi(getenv("SIM_FLOOR")) != 0;
    long floor_frames = 0;
    deque<Pose> hist;
    // the turn check (turn_check.h), as the remote does it with ORB on the pictures: here the true camera
    // pose, its sideways shift as the spin swings it round (TC_CAM cm ahead of the wheels' axle) against the
    // wall it looks at, some noise, and a share of failed matches (bare walls, blur). Its own random numbers:
    // the rest of the run is the same with it off (SIM_TURN_CHECK=0)
    struct SimFeat { double psi, cx, cy; };
    TurnCheck<SimFeat> tc;
    const char* tce = getenv("SIM_TURN_CHECK");
    bool tc_on = !tce || atoi(tce) != 0;
    double TC_CAM = getenv("SIM_TC_CAM_CM") ? atof(getenv("SIM_TC_CAM_CM")) : 6,
           TC_NOISE = getenv("SIM_TC_NOISE") ? atof(getenv("SIM_TC_NOISE")) : 1.0,
           // failed pairs of views: with these the committed code (OLD_CODE) gets, as on ride 20261227_102818, a match
           // in half the still moments with a same-spot try and in 4% of those with a keyframe across a drive (the first
           // matches' errors ~3.5 / 8 / 13 degrees median / p75 / p90; on the ride 2.2 / 6.5 / 11.9)
           TC_FAIL = getenv("SIM_TC_FAIL") ? atof(getenv("SIM_TC_FAIL")) : 0.46,
           TC_FAIL_MOVED = getenv("SIM_TC_FAIL_MOVED") ? atof(getenv("SIM_TC_FAIL_MOVED")) : 0.96,   // 1: no checks across drives
           TC_NOISE_MOVED = getenv("SIM_TC_NOISE_MOVED") ? atof(getenv("SIM_TC_NOISE_MOVED")) : 2.0;
    std::mt19937 tc_rng(seed * 104729 + 3);
    auto tcU = [&]() { return uniform_real_distribution<double>(0, 1)(tc_rng); };
    auto tcN = [&](double sd) { return normal_distribution<double>(0, sd)(tc_rng); };
    // rests held for a still picture when the turn check would use one (SIM_STILL_HOLD=1; off, as in rc_remote3)
    bool hold_on = tc_on && getenv("SIM_STILL_HOLD") && atoi(getenv("SIM_STILL_HOLD")) != 0;
#ifndef OLD_CODE
    if (hold_on) seeker.still_wanted = [&](double h, double x, double y, double pan) { return tc.wants(h, x, y, pan); };
#endif
    // the turn check's tries, for its still moments (tries less than 300 ms apart), as on the ride
    struct TcTry { unsigned t; bool moved, matched; double err; };
    vector<TcTry> tc_tries;
    map<array<long, 6>, pair<bool, double>> tc_pairs;   // each pair of views tried: matched, its error
    tc.on_try = [&](unsigned, double mv, double pr, bool ok, double ms, bool, double) {
        tc_tries.push_back({now, mv >= TURN_MATCH_MOTION_CM, ok, ok ? pr - ms : 0});
    };
    // the record
    struct Rec { double t, x, y, th; int pan, tilt, code, av; bool vis, seen; double sonar, dist; };
    vector<Rec> rec;
    struct MapSnap { double t, offset; vector<int> stale; vector<int> room; };
    vector<MapSnap> maps;
    // Find Mickey's floor map (explore_map.h) every 5 s: cells as k * 16 + bits (1 seen lately, 2 blocked,
    // 4 free, 8 driven over), ROBU's place on it and the goal; frame: the true start place and the turn
    // from the map's frame to the world's (its encoder heading at the start)
    struct FloorSnap { double t, x, y, h; bool ok; double gx, gy, wx, wy; vector<int> cells; };
    vector<FloorSnap> fsnaps;
    double f_x0 = 0, f_y0 = 0, f_rot = 0, last_fsnap = -10;
    vector<double> pose_err, head_err;
    double t_first_seen = -1, t_first_confirm = -1, t_arrive = -1, arrive_true_dist = -1;
    int false_confirms = 0; bool truth_vis_now = false, was_confirmed = false;
    int false_arrivals = 0, decoy_frames = 0, rejects_doll = 0; bool was_arrived = false;
    unsigned last_false_t = 0; double last_false_x = 1e9, last_false_y = 1e9;
    unsigned arrived_since = 0;
    vector<pair<double, string>> room_path;
    map<int, double> time_in;
    int detected_frames = 0, visible_frames = 0;
    double last_rec = -1, last_map = -1;
    bool finished = false;

    for (; now < T * 1000 && !finished; now += 2) {
        // ---- ROBU ----
        while (!to_robu.empty() && to_robu.front().at <= now) { robu.receive(to_robu.front(), now); to_robu.pop_front(); }
        bool fresh;
        bool tele_now = robu.tick(now, fresh);
        if (!started && now >= 20) tele_now = true;   // the first telemetry wakes the remote
        if (tele_now || (robu.brain_on && now - last_tele_sent >= 20)) {
            last_tele_sent = now;
            to_mac.push_back({now + delay(), now + ROBU0, robu.pings, robu.ping_t + ROBU0, robu.sample, robu.el, robu.er,
                              (int)lround(robu.cam), (int)lround(robu.tilt), robu.cur_dir, robu.done_goal, robu.done_why});
        }
        hist.push_back({now, robu.x, robu.y, robu.th, robu.cam, robu.tilt, robu.body_rate, robu.head_rate});
        while (hist.size() > 300) hist.pop_front();
        // ---- the remote: telemetry (its net thread) ----
        while (!to_mac.empty() && to_mac.front().at <= now) {
            Tele t = to_mac.front(); to_mac.pop_front();
            unsigned mnow = mac(now);
            follow.head(mnow, t.pan, t.tilt);
            if (!started) {
                started = true; last_done = t.done; mac_pings = t.pings;
                follow.toggle(mnow);   // Follow Mickey on (Find Mickey uses it)
                seeker.start(mnow, t.ms);
                f_x0 = robu.x; f_y0 = robu.y; f_rot = robu.th * 180 / M_PI - seeker.heading_;
            }
            if (t.dir >= 2) body_moved_mac = mnow;
            bool f = t.pings != mac_pings; mac_pings = t.pings;
            if (t.done >= 0 && t.done != last_done) { last_done = t.done; seeker.robu_done(t.done, t.why, mnow, t.ms); }
            if (oracle && started) {   // SIM_ORACLE: the seeker told its true heading (1) or place too (2)
                seeker.heading_ = robu.th * 180 / M_PI - f_rot;
                if (oracle >= 2) {
                    double r = -f_rot * M_PI / 180, dx = robu.x - f_x0, dy = robu.y - f_y0;
                    seeker.x_ = dx * cos(r) - dy * sin(r); seeker.y_ = dx * sin(r) + dy * cos(r);
                }
            }
            seeker.step(mnow, t.ms, f, t.cm, t.ping_t, t.el, t.er, t.pan, t.dir);
            bool seek = seeker.on();
            to_robu.push_back({now + delay(), seek ? seeker.goal : -1, seeker.dir, seeker.speed, seeker.balance, seeker.pan, seeker.tilt,
                               seeker.coast_ms, (seeker.lock ? 1 : 0) | (seeker.loose_stop ? 2 : 0), seeker.limit_edges, seeker.stop_cm});
        }
        // ---- the remote: a video frame (28 a second), taken ~150 ms ago, analysed ----
        if (started && now >= next_frame) {
            next_frame = now + 36;
            unsigned mnow = mac(now);
            const Pose* p = nullptr;
            for (auto& h : hist) if (h.t + 150 >= now) { p = &h; break; }
            vector<Detection> found;
            bool use_zoom = zoom_pending && (mickey_turn++ & 1);   // the worker: a zoom look every other frame
            cv::Rect box; float sc; bool vis = false;
            cv::Rect shown;
            if (p && doll_box(*p, use_zoom ? &zoom_roi : nullptr, box, sc, vis, &shown)) found.push_back({0, 77, sc, box});
            vector<Detection> general;   // the general model on the whole frame: its teddy bears (VERIFY)
            if (p && vis) {
                int cuts = (shown.x <= 2) + (shown.x + shown.width >= W - 2), cutv = (shown.y <= 2) + (shown.y + shown.height >= H - 2);
                int sides = (cuts == 2 || cutv == 2) ? 2 : (cuts + cutv > 0 ? 1 : 0);
                double pg = p_general(shown.height, sides);
                if (p->body_rate > 60) pg *= 0.1;
                if (p->head_rate > 150) pg *= 0.4;
                if (dU() < pg) {
                    double j = 0.05;
                    cv::Rect g((int)lround(shown.x + dN(j * shown.width)), (int)lround(shown.y + dN(j * shown.height)),
                               (int)lround(shown.width * (1 + dN(j))), (int)lround(shown.height * (1 + dN(j))));
                    general.push_back({0, 77, 0.6f, g & cv::Rect(0, 0, (int)W, (int)H)});
                }
            }
            if (p) for (auto& dc : decoys) {
                cv::Rect db; float ds;
                if (decoy_box(*p, dc, use_zoom ? &zoom_roi : nullptr, db, ds)) {
                    found.push_back({0, 77, ds, db});
                    decoy_frames++;
                    if (dU() < 0.005) general.push_back({0, 77, 0.4f, db});
                }
            }
            if (U() < 0.003) {   // a false box now and then
                double h = 20 + 100 * U(), w = h / (0.8 + 0.8 * U());
                found.push_back({0, 77, (float)(0.25 + 0.35 * U()), cv::Rect((int)(U() * (W - w)), (int)(U() * (H - h)), (int)w, (int)h)});
            }
            if (vis) visible_frames++; if (vis && !found.empty()) detected_frames++;
            truth_vis_now = vis;
            if (seeker.search_req != search_seen) { search_seen = seeker.search_req; follow.restart_search(mnow); }
#ifndef OLD_CODE
            if (seeker.reject_req != reject_seen) {
                reject_seen = seeker.reject_req;
                follow.reject();
                if (hypot(mx - robu.x, my - robu.y) < 100 && vis) {
                    rejects_doll++;
                    events.push_back({now / 1000.0, "SIM: set aside the real doll"});
                }
            }
            follow.general(general, mnow);
#endif
            follow.max_height_cm = SEEK_MAX_HEIGHT_CM;
            follow.update(found, (int)W, (int)H, F, mnow, rpan, rtilt, SEEK_TILT_MAX);
            zoom_pending = follow.zoom(mnow, (int)W, (int)H, F, zoom_roi);
            DollView v;
            v.at = mnow;
            v.seen = follow.seen(mnow, SEEK_SEEN_MS);
            v.count = follow.seen_count(mnow, 1000);
            v.dist = follow.distance_cm();
            v.fill = follow.fill((int)W, (int)H, v.cut);
            v.head_pan = rpan; v.head_tilt = rtilt;
            v.passes = follow.search_passes();
            follow.last_sighting(v.meas_t, v.meas_pan, v.meas_tilt);
            follow.last_hint(v.hint_t, v.hint_pan, v.hint_dist);
#ifndef OLD_CODE
            v.verified = follow.verified();
            v.doubted = follow.doubted();
            v.rejected = follow.rejected();
#endif
            seeker.view(v);
            if (seeker.on() && seeker.owns_head()) { rpan = seeker.pan; rtilt = seeker.tilt; }
            // the floor camera, as the remote: calibrated; to obstacle avoidance (and Find Mickey) only from a head
            // held level and still VISION_STILL_MS, ROBU not turning or backing up meanwhile
            if (floor_on && p) {
                unsigned rnow = now + ROBU0;
                avoider.camera_learning(rnow, false);
                bool level = fabs(robu.tilt - 90) <= 1;
                bool still = now - robu.head_still_since >= (unsigned)VISION_STILL_MS && mnow - body_moved_mac >= (unsigned)VISION_STILL_MS;
                double fa[64], fr[64];
                int nf = 0;
                if (level && still) nf = floor_view(p->x, p->y, p->th + (p->pan - 90) * M_PI / 180, fa, fr);
                if (avoider.on()) {
                    avoider.vision_seen(rnow);
                    if (nf) avoider.vision(rnow, robu.cam, fa, fr, nf);
                }
#ifndef OLD_CODE
                if (nf) seeker.camera_floor(mnow, robu.cam, fa, fr, nf);
#endif
                if (nf) floor_frames++;
            }
            if (tc_on && seeker.on() && p && seeker.wheels_still_ms(mnow) >= TURN_CHECK_STILL_MS) {
                bool st = true;   // the body and the head still the last TURN_CHECK_STILL_MS before the picture
                for (auto& h : hist)
                    if (h.t <= p->t && h.t + TURN_CHECK_STILL_MS >= p->t && (h.body_rate > 0.5 || h.head_rate > 0.5)) st = false;
                if (st) {
                    SimFeat nf{p->th * 180 / M_PI + p->pan - 90, p->x + TC_CAM * cos(p->th), p->y + TC_CAM * sin(p->th)};
                    auto feat = [&]() { return nf; };
                    // a pair of views matches or not, and with the same error, each time it is tried (ORB on the
                    // same two scenes: on the ride a failed pair kept failing, a matched one agreed to 0.1 degree)
                    auto match = [&](const SimFeat& a, const SimFeat& b, double moved_cm, double, double& meas) {
                        bool moved = moved_cm >= TURN_MATCH_MOTION_CM;
                        double va = b.psi * M_PI / 180, D = ray(b.cx, b.cy, va, false);
                        if (D < 30) return false;
                        array<long, 6> k{lround(a.cx * 10), lround(a.cy * 10), lround(a.psi * 100), lround(b.cx), lround(b.cy), lround(b.psi)};
                        auto it = tc_pairs.find(k);
                        if (it == tc_pairs.end()) {
                            // across a drive the views' motion is solved only with the drive along the view (ride
                            // 20261227_102818: within 20 degrees good matches, 20-40 mostly wrong ones, beyond none)
                            double off = 0;
                            if (moved) {
                                off = fabs(remainder(atan2(b.cy - a.cy, b.cx - a.cx) * 180 / M_PI - b.psi, 360.0));
                                off = min(off, 180 - off);
                            }
                            bool ok = tcU() >= (moved ? TC_FAIL_MOVED : TC_FAIL) && off <= 40;
                            double sd = moved ? (off > 20 ? 8.0 : TC_NOISE_MOVED) : TC_NOISE;
                            it = tc_pairs.emplace(k, make_pair(ok, tcN(sd))).first;
                        }
                        if (!it->second.first) return false;
                        if (moved) {   // the two views' motion solved: the rotation, with its own noise
                            meas = remainder(b.psi - a.psi, 360.0) + it->second.second;
                            return true;
                        }
                        double lat = -(b.cx - a.cx) * sin(va) + (b.cy - a.cy) * cos(va);   // the camera moved left
                        meas = remainder(b.psi - a.psi, 360.0) + atan2(lat, D) * 180 / M_PI + it->second.second;
                        return true;
                    };
                    double corr;
                    if (tc.still(mnow, seeker.heading_, seeker.x_, seeker.y_, p->pan, feat, match, corr)) seeker.correct_heading(corr);
                }
            }
            bool conf = v.seen && v.count >= SEEK_CONFIRM;
            double td = hypot(mx - robu.x, my - robu.y);
            if (v.seen && t_first_seen < 0 && vis) t_first_seen = now / 1000.0;
            if (conf && !was_confirmed) {
                if (vis || td < 40) { if (t_first_confirm < 0) t_first_confirm = now / 1000.0; }
                else { false_confirms++; events.push_back({now / 1000.0, "SIM: confirmed a doll that is not in view (false sighting)"}); }
            }
            was_confirmed = conf;
        }
        // ---- the record ----
        if (started) {
            int code = seeker.code();
            time_in[code] += 0.002;
            if (code == 7) { if (!arrived_since) arrived_since = now; } else arrived_since = 0;
            if (code == 7 && !was_arrived) {   // an arrival: at the doll, or a false one (a decoy, a false sighting)
                double ad = hypot(mx - robu.x, my - robu.y) - R_BOT;
                if (ad < 60) { if (t_arrive < 0) { t_arrive = now / 1000.0; arrive_true_dist = ad; } }
                else {   // (again at the same place within 30 s: the same one)
                    if (now - last_false_t > 30000 || hypot(robu.x - last_false_x, robu.y - last_false_y) > 60) false_arrivals++;
                    last_false_t = now; last_false_x = robu.x; last_false_y = robu.y;
                    events.push_back({now / 1000.0, "SIM: FALSE ARRIVAL " + to_string((int)ad) + " cm from the doll"});
                }
            }
            was_arrived = code == 7;
            if (arrived_since && now - arrived_since > 4000 && hypot(mx - robu.x, my - robu.y) < 90) finished = true;
            string rm = room_of(robu.x, robu.y);
            if (room_path.empty() || room_path.back().second != rm) room_path.push_back({now / 1000.0, rm});
            if (now / 1000.0 - last_rec >= 0.1) {
                last_rec = now / 1000.0;
                if (started) {   // the seeker's place, in the world: how far off it has drifted (and its heading)
                    double r = f_rot * M_PI / 180, ex = f_x0 + seeker.x_ * cos(r) - seeker.y_ * sin(r), ey = f_y0 + seeker.x_ * sin(r) + seeker.y_ * cos(r);
                    pose_err.push_back(hypot(ex - robu.x, ey - robu.y));
                    head_err.push_back(fabs(remainder(robu.th * 180 / M_PI - f_rot - seeker.heading_, 360.0)));
                }
                rec.push_back({now / 1000.0, robu.x, robu.y, robu.th * 180 / M_PI, (int)lround(robu.cam), (int)lround(robu.tilt), code,
                               avoider.code(), truth_vis_now, follow.seen(mac(now), SEEK_SEEN_MS), robu.sample, follow.distance_cm()});
            }
            if (now / 1000.0 - last_fsnap >= 5) {
                last_fsnap = now / 1000.0;
                unsigned mn = mac(now);
                const ExploreMap& fm = seeker.map_;
                FloorSnap f{now / 1000.0, seeker.x_, seeker.y_, seeker.heading_, seeker.plan_.ok, seeker.plan_.gx, seeker.plan_.gy,
                            seeker.plan_.wx, seeker.plan_.wy, {}};
                for (int k = 0; k < MAP_N * MAP_N; k++) {
                    int b = (fm.seen[k] && mn - fm.seen[k] < MAP_SEEN_KEEP_MS ? 1 : 0) | (fm.occ[k] >= MAP_OCC_BLOCKED ? 2 : 0) |
                            (fm.occ[k] < 0 ? 4 : 0) | (fm.visited[k] ? 8 : 0);
                    if (b) f.cells.push_back(k * 16 + b);
                }
                fsnaps.push_back(f);
            }
            if (now / 1000.0 - last_map >= 0.5) {
                last_map = now / 1000.0;
                MapSnap m; m.t = now / 1000.0;
                m.offset = robu.th * 180 / M_PI - seeker.heading_;   // the seeker's encoder heading -> the world
                unsigned mn = mac(now);
                for (int i = 0; i < MickeySeeker::SEEK_BINS; i++) {
                    unsigned s = seeker.seen_at_[i];
                    m.stale.push_back(s ? (int)min(300.0, (mn - s) / 1000.0) : 300);
                    unsigned ra = seeker.room_at_[i];
                    m.room.push_back(ra && mn - ra < SEEK_ROOM_KEEP_MS ? (int)lround(min(500.0, seeker.room_cm_[i])) : -1);
                }
                maps.push_back(m);
            }
        }
    }
    // ---- the result ----
    bool found_it = t_arrive >= 0 && arrive_true_dist < 60;
#ifndef OLD_CODE
    const int REJECTS = seeker.reject_n_;
#else
    const int REJECTS = 0;
#endif
    // the turn check's still moments: with a same-spot try / a match, across a drive / a match; first-match errors
    int ms_same = 0, ms_same_ok = 0, ms_moved = 0, ms_moved_ok = 0;
    vector<double> first_err;
    for (size_t i = 0; i < tc_tries.size();) {
        size_t j = i;
        while (j + 1 < tc_tries.size() && tc_tries[j + 1].t - tc_tries[j].t <= 300) j++;
        bool s = false, so = false, m = false, mo = false, firstm = false;
        for (size_t k = i; k <= j; k++) {
            auto& q = tc_tries[k];
            if (q.moved) { m = true; mo |= q.matched; } else { s = true; so |= q.matched; }
            if (q.matched && !q.moved && !firstm) { firstm = true; first_err.push_back(fabs(q.err)); }
        }
        ms_same += s; ms_same_ok += so; ms_moved += m; ms_moved_ok += mo;
        i = j + 1;
    }
    sort(first_err.begin(), first_err.end());
    auto pct = [&](double q) { return first_err.empty() ? -1.0 : first_err[min(first_err.size() - 1, (size_t)(q * first_err.size()))]; };
    auto qv = [](vector<double> v, double q) { if (v.empty()) return -1.0; sort(v.begin(), v.end()); return v[min(v.size() - 1, (size_t)(q * v.size()))]; };
    FILE* o = fopen(argv[3], "w");
    fprintf(o, "{\"scenario\":\"%s\",\"seed\":%d,\"max_s\":%.0f,\"detector_scale\":%.2f,\n", esc(argv[1]).c_str(), seed, T, DET_SCALE);
    fprintf(o, "\"result\":{\"found\":%s,\"t_first_seen\":%.1f,\"t_first_confirm\":%.1f,\"t_arrive\":%.1f,\"arrive_dist_cm\":%.0f,"
               "\"collisions\":%d,\"doll_touches\":%d,\"false_sightings\":%d,\"travelled_m\":%.1f,\"sim_s\":%.1f,\"detect_rate\":%.3f,\"explore_legs\":%d,\"look_behind\":%d,\"turn_checks\":%d,\"turn_fixes\":%d,"
               "\"false_arrivals\":%d,\"rejects\":%d,\"rejects_doll\":%d,\"decoys\":%d,\"decoy_frames\":%d,"
               "\"tc_moments_same\":%d,\"tc_moments_same_ok\":%d,\"tc_moments_moved\":%d,\"tc_moments_moved_ok\":%d,"
               "\"tc_first_err\":[%.1f,%.1f,%.1f],\"floor_frames\":%ld,\"pose_err\":[%.0f,%.0f],\"head_err\":[%.0f,%.0f]},\n",
            found_it ? "true" : "false", t_first_seen, t_first_confirm, t_arrive, arrive_true_dist, robu.hits, robu.doll_touches, false_confirms,
            robu.travelled / 100, now / 1000.0, visible_frames ? (double)detected_frames / visible_frames : 0.0,
            (int)count_if(events.begin(), events.end(), [](const Ev& e) { return e.text.find("exploring") != string::npos; }),
            (int)count_if(events.begin(), events.end(), [](const Ev& e) { return e.text.find("look behind") != string::npos; }), tc.tried, tc.fixed,
            false_arrivals, REJECTS, rejects_doll, (int)decoys.size(), decoy_frames, ms_same, ms_same_ok, ms_moved, ms_moved_ok,
            pct(0.5), pct(0.75), pct(0.9), floor_frames, qv(pose_err, 0.5), qv(pose_err, 0.9), qv(head_err, 0.5), qv(head_err, 0.9));
    fprintf(o, "\"time_in\":{");
    bool first = true;
    for (auto& kv : time_in) { fprintf(o, "%s\"%s\":%.1f", first ? "" : ",", MickeySeeker::text(kv.first), kv.second); first = false; }
    fprintf(o, "},\n\"rooms\":[");
    for (size_t i = 0; i < room_path.size(); i++) fprintf(o, "%s[%.1f,\"%s\"]", i ? "," : "", room_path[i].first, room_path[i].second.c_str());
    fprintf(o, "],\n\"mickey\":[%.1f,%.1f],\n\"events\":[", mx, my);
    for (size_t i = 0; i < events.size(); i++) fprintf(o, "%s\n[%.2f,\"%s\"]", i ? "," : "", events[i].t, esc(events[i].text).c_str());
    fprintf(o, "],\n\"trace_cols\":[\"t\",\"x\",\"y\",\"heading\",\"pan\",\"tilt\",\"phase\",\"avoider\",\"doll_in_view\",\"doll_seen\",\"sonar_cm\",\"doll_dist_est\"],\n\"trace\":[");
    for (size_t i = 0; i < rec.size(); i++) {
        auto& r = rec[i];
        fprintf(o, "%s\n[%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%.0f,%.0f]", i ? "," : "", r.t, r.x, r.y, r.th, r.pan, r.tilt, r.code, r.av,
                r.vis, r.seen, r.sonar, r.dist);
    }
    fprintf(o, "],\n\"maps\":[");
    for (size_t i = 0; i < maps.size(); i++) {
        auto& m = maps[i];
        fprintf(o, "%s\n[%.1f,%.1f,[", i ? "," : "", m.t, m.offset);
        for (size_t j = 0; j < m.stale.size(); j++) fprintf(o, "%s%d", j ? "," : "", m.stale[j]);
        fprintf(o, "],[");
        for (size_t j = 0; j < m.room.size(); j++) fprintf(o, "%s%d", j ? "," : "", m.room[j]);
        fprintf(o, "]]");
    }
    fprintf(o, "],\n\"fmap\":{\"frame\":[%.1f,%.1f,%.2f],\"cell\":%.0f,\"n\":%d,\"snaps\":[", f_x0, f_y0, f_rot, MAP_CELL_CM, MAP_N);
    for (size_t i = 0; i < fsnaps.size(); i++) {
        auto& f = fsnaps[i];
        fprintf(o, "%s\n[%.1f,%.1f,%.1f,%.1f,%d,%.0f,%.0f,%.0f,%.0f,[", i ? "," : "", f.t, f.x, f.y, f.h, f.ok ? 1 : 0, f.gx, f.gy, f.wx, f.wy);
        for (size_t j = 0; j < f.cells.size(); j++) fprintf(o, "%s%d", j ? "," : "", f.cells[j]);
        fprintf(o, "]]");
    }
    fprintf(o, "]}}\n");
    fclose(o);
    if (getenv("SIM_ODO_DEBUG"))
        for (int i = 0; i < 5; i++) fprintf(stderr, "ODO %s %d %.1f\n", ODO_NAME[i], odo_n[i], odo_err2[i]);
    printf("%s seed %d: %s in %.1f s (first sighting %.1f s), %.1f m, collisions %d, false sightings %d, false arrivals %d, set aside %d, rooms",
           argv[1], seed, found_it ? "FOUND" : "not found", found_it ? t_arrive : now / 1000.0, t_first_confirm, robu.travelled / 100,
           robu.hits, false_confirms, false_arrivals, REJECTS);
    for (auto& r : room_path) printf(" %s", r.second.c_str());
    printf("\n");
    return 0;
}
