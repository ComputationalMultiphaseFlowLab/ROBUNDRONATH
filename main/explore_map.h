// explore_map.h: Find Mickey's map of the floor (mickey_seeker.h), in ROBU's own encoder frame
// (x, y in cm from where Find Mickey was switched on; heading 0 = ROBU's heading then, left +).
//
// A grid of MAP_CELL_CM cells holds, for each:
//   occ      what the sonar says: free (rays passed through it) or blocked (an echo came from it),
//            as a small log-odds count (an echo counts more than a pass: thin chair legs)
//   seen     when the camera last looked at it from within MAP_VIEW_CM with nothing in between:
//            the doll there would have been seen (0: never)
//   visited  ROBU has driven over it
// plan() finds where to look next: the nearest floor not seen lately (frontier exploration,
// Yamauchi 1997, with "seen by the camera" as the goal instead of "seen by the sensor"), and the
// way there on the grid (Dijkstra; cells next to blocked ones avoided). The encoders drift (spins
// slip a few percent), so seen cells count only for MAP_SEEN_KEEP_MS and the map is coarse.
// render() draws it (the remote's map, the ride recording's map images).
#ifndef EXPLORE_MAP_H
#define EXPLORE_MAP_H
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <queue>
#include <string>
#include <vector>

static const int      MAP_N          = 128;     // cells a side (25.6 m), Find Mickey's start in the middle at first
static const double   MAP_CELL_CM    = 20;
// ROBU this near the map's edge: the map moves along, ROBU in its middle again (what is then over 12.8 m behind is
// forgotten). Ride 20261230_144156: ROBU at the edge, 12.8 m from its start, took it for a wall, 44 s, Mickey in view
static bool           MAP_SLIDE      = true;    // (false: as before, the edge a wall; not const: seek_sim)
static const double   MAP_SLIDE_CM   = 500;
static const int      MAP_OCC_FREE   = -1;      // a sonar ray through a cell
static const int      MAP_OCC_HIT    = 4;       // an echo from it
static const int      MAP_OCC_MIN    = -20, MAP_OCC_MAX = 12;   // (a low top: a doorway filled by doorpost echoes clears)
static const int      MAP_OCC_BLOCKED = 3;      // this or more: blocked
static bool           MAP_VIEW_STOP_ANY = false; // the camera's view stops at any sign of a wall (as before; simulator knob)
static const double   MAP_CONE_DEG   = 7;       // the sonar cone's half width counted (HC-SR04: about 15)
static const double   MAP_SONAR_FAR_CM = 250;   // rays mark free up to this (beyond: too wide a cone)
static const double   MAP_NO_ECHO_CM = 60;      // no echo (open, or a wall met at a slant: the sound glances off):
                                                // free only this far
static const double   MAP_NO_ECHO_VIEW_CM = 120;   // ... and the camera's look counts this far
static const double   MAP_BUMP_HALF_CM = 14;    // the map's bumper, and a leg's corridor: half ROBU's width (10 cm) and a margin
static const double   MAP_ROOMY_HALF_CM = 26;   // ... a leg with room either side, preferred
static const double   MAP_VIEW_CM    = 250;     // ROBU still: the doll is recognised this far (the Mickey model
                                                // on ROBU's frames: 87-99% from 3.5 m in)
static const double   MAP_VIEW_DRIVE_CM = 150;  // driving (blur, fewer looks)
static unsigned       MAP_SEEN_KEEP_MS = 300000;   // a seen cell counts this long (the encoders drift)
static unsigned       MAP_OCC_KEEP_MS = 120000;    // what the sonar said of a cell counts this long: the encoders'
                                                   // heading drifts (spins slip; 31 turns in 12 min on 2026-12-26),
                                                   // and an old wall, put in the wrong place, would block a way that
                                                   // is open or open one that is not. Longer (900 s and 600 s) found
                                                   // less in seek_sim (ROBU's heading there drifts 28-37 degrees,
                                                   // median, over a search); not const: seek_sim tries others
static const int      MAP_GOAL_MIN_UNSEEN = 6;  // a goal: an unseen cell with this many unseen in its 5 x 5
static const double   MAP_PLAN_MAX_CM = 2000;   // goals searched this far along the way
static const double   MAP_LEG_MAX_CM  = 150;    // one straight drive toward a goal at most this long
static const double   MAP_UNKNOWN_COST = 2.5;   // unknown cells cost this much more than known free ones
static const int      MAP_UNKNOWN_STEPS = 2;    // a way may cross at most this many unknown cells (frontier exploration:
                                                // to the edge of the floor known free, not through walls not yet heard)
static const unsigned MAP_RETRY_MS    = 120000; // a goal gone to but not seen (in the way): not again this long
// the floor camera (floor_vision.h, a head held level and still): each strip free to the nearest thing on the floor,
// that thing blocked; it sees what the sonar misses (thin legs, walls met at a slant: ride 20261227_115203)
static int            MAP_FLOOR_HIT  = 2;       // the thing a strip ends at (less sure than an echo; not const: seek_sim)
static const double   MAP_FLOOR_FAR_CM = 200;   // strips count this far (beyond, the floor's rows are a few pixels)
static const double   MAP_FLOOR_OPEN_CM = 150;  // a strip with nothing on it: free this far
// goals (not const: seek_sim tries others): the nearest floor not seen (MAP_GOAL_GAIN false), or the best of the
// floor not seen within MAP_PLAN_MAX_CM by what a look from there would show not seen yet (rays to MAP_GAIN_CM, a
// wall stopping them) for the way there: gain / (way + MAP_GAIN_COST0_CM). Nearest-first kept ROBU in the pockets
// of its room (ride 20261227_115203: at the open doorway at 797 s, back to a corner after)
static bool           MAP_GOAL_GAIN  = true;    // (seek_sim, door scenarios: found 120/240 runs, nearest-first 105)
static const double   MAP_GAIN_CM    = 160;
static const double   MAP_GAIN_COST0_CM = 100;
static double         MAP_TURN_CM_DEG = 0;      // a goal's way costs this much more per degree ROBU must first turn to it
static double         MAP_LEG_SHORT_CM = 0;     // a roomy leg shorter than this: the longest clear one instead

struct ExploreMap {
    int8_t occ[MAP_N * MAP_N];
    uint32_t heard[MAP_N * MAP_N];   // when the sonar (or ROBU's wheels) last said anything of the cell
    uint32_t now_ = 1;               // the map's clock: the latest time it was given
    uint32_t seen[MAP_N * MAP_N];
    uint8_t visited[MAP_N * MAP_N];
    uint32_t tried[MAP_N * MAP_N];   // a goal gone to (or looked at) and still not seen: when (not again soon)
    uint32_t hit[MAP_N * MAP_N];     // when something (the sonar's echo, the floor camera) last put a wall in the cell
    uint8_t by[MAP_N * MAP_N];       // ... and what: 1 the sonar's echo, 2 the side of its cone, 3 the floor camera

    int oi_ = 0, oj_ = 0;            // how many cells the map has moved along (slide)

    ExploreMap() { clear(); }
    void clear() {
        oi_ = oj_ = 0;
        memset(occ, 0, sizeof(occ));
        memset(heard, 0, sizeof(heard));
        now_ = 1;
        memset(seen, 0, sizeof(seen));
        memset(visited, 0, sizeof(visited));
        memset(tried, 0, sizeof(tried));
        memset(hit, 0, sizeof(hit));
        memset(by, 0, sizeof(by));
    }
    // the goal at i, j (and the cells round it) was gone to: not a goal again for MAP_RETRY_MS unless seen
    void mark_tried(int i, int j, unsigned now) {
        for (int dj = -1; dj <= 1; dj++)
            for (int di = -1; di <= 1; di++)
                if (i + di >= 0 && j + dj >= 0 && i + di < MAP_N && j + dj < MAP_N) tried[at(i + di, j + dj)] = now ? now : 1;
    }
    // the floor within r cm of x, y not a goal for keep_ms (at most MAP_RETRY_MS): a goal the way to which keeps failing
    void set_aside(double x, double y, double r, unsigned now, unsigned keep_ms) {
        int ci, cj;
        if (!cell(x, y, ci, cj)) return;
        int n = (int)std::ceil(r / MAP_CELL_CM);
        uint32_t t = now - (MAP_RETRY_MS - std::min(keep_ms, MAP_RETRY_MS));   // was_tried for keep_ms from now
        for (int dj = -n; dj <= n; dj++)
            for (int di = -n; di <= n; di++) {
                int i = ci + di, j = cj + dj;
                if (i >= 0 && j >= 0 && i < MAP_N && j < MAP_N && hypot(di, dj) * MAP_CELL_CM <= r) tried[at(i, j)] = t ? t : 1;
            }
    }
    bool was_tried(int i, int j, unsigned now) const {
        uint32_t t = tried[at(i, j)];
        return t && now - t < MAP_RETRY_MS;
    }
    // the cell at x, y (cm); false off the map
    bool cell(double x, double y, int& i, int& j) const {
        i = (int)floor(x / MAP_CELL_CM) + MAP_N / 2 - oi_;
        j = (int)floor(y / MAP_CELL_CM) + MAP_N / 2 - oj_;
        return i >= 0 && j >= 0 && i < MAP_N && j < MAP_N;
    }
    double cx(int i) const { return (i - MAP_N / 2 + oi_ + 0.5) * MAP_CELL_CM; }
    double cy(int j) const { return (j - MAP_N / 2 + oj_ + 0.5) * MAP_CELL_CM; }
    static int at(int i, int j) { return j * MAP_N + i; }
    // what the sonar says of cell k now: nothing once it is MAP_OCC_KEEP_MS old
    int o(int k) const { return heard[k] && now_ - heard[k] < MAP_OCC_KEEP_MS ? occ[k] : 0; }
    // a cell about to be told something new: an old count is dropped first
    int8_t& fresh(int k) {
        if (!(heard[k] && now_ - heard[k] < MAP_OCC_KEEP_MS)) occ[k] = 0;
        heard[k] = now_;
        return occ[k];
    }
    void tick(unsigned now) { if (now) now_ = now; }
    bool blocked(int i, int j) const { return o(at(i, j)) >= MAP_OCC_BLOCKED; }
    bool known_free(int i, int j) const { return o(at(i, j)) < 0; }
    bool is_seen(int i, int j, unsigned now) const {
        uint32_t s = seen[at(i, j)];
        return s && now - s < MAP_SEEN_KEEP_MS;
    }

    void visit(double x, double y) {
        int i, j;
        if (!cell(x, y, i, j)) return;
        visited[at(i, j)] = 1;
        int8_t& c = fresh(at(i, j));
        c = (int8_t)std::max(MAP_OCC_MIN, std::min((int)c, -4));   // ROBU stood there: free
    }
    // a sonar reading cm (no echo: >= 450) from x, y toward world_deg
    void sonar(double x, double y, double world_deg, double cm) {
        if (cm <= 0) return;
        bool echo = cm < 450;
        double free_to = echo ? std::min(cm - MAP_CELL_CM / 2, MAP_SONAR_FAR_CM) : MAP_NO_ECHO_CM;
        double a = world_deg * M_PI / 180;
        // nothing in the cone came nearer than the echo: free along its middle and either side (a doorway
        // narrower than the cone gets its echo from a doorpost, put in the doorway: passes clear it again)
        int marked[96], nm = 0;
        for (int d = -1; d <= 1; d++) {
            double b = a + d * MAP_CONE_DEG * M_PI / 180, c = cos(b), s = sin(b);
            for (double r = 12; r <= free_to; r += MAP_CELL_CM / 2) {
                int i, j;
                if (!cell(x + r * c, y + r * s, i, j)) break;
                int k = at(i, j);
                bool dup = false;
                for (int m = 0; m < nm && !dup; m++) dup = marked[m] == k;
                if (dup) continue;
                if (nm < 96) marked[nm++] = k;
                if (!echo && o(k) > 0) continue;   // no echo (often a wall met at a slant): a wall heard stays
                int8_t& c = fresh(k);
                c = (int8_t)std::max(MAP_OCC_MIN, c + MAP_OCC_FREE);
            }
        }
        if (!echo || cm > MAP_SONAR_FAR_CM) return;
        for (int d = -1; d <= 1; d++) {   // the echo's place, and either side within the cone
            double b = a + d * MAP_CONE_DEG * M_PI / 180;
            int i, j;
            if (!cell(x + cm * cos(b), y + cm * sin(b), i, j)) continue;
            int8_t& c = fresh(at(i, j));
            c = (int8_t)std::min(MAP_OCC_MAX, c + (d ? 1 : MAP_OCC_HIT));   // the cone's sides: less sure
            hit[at(i, j)] = now_;
            by[at(i, j)] = d ? 2 : 1;
        }
    }
    // the floor camera from x, y, its axis toward world_deg: per strip, ang (degrees, left +) and the range (cm) to the
    // nearest thing on the floor (-1: none seen)
    void camera(double x, double y, double world_deg, const double* ang, const double* rng, int n) {
        static thread_local std::vector<uint32_t> stamp;   // a cell told once per view
        static thread_local uint32_t view_n = 0;
        if (stamp.empty()) stamp.assign(MAP_N * MAP_N, 0);
        view_n++;
        for (int s = 0; s < n; s++) {
            double r_obj = rng[s] > 0 && rng[s] <= MAP_FLOOR_FAR_CM ? rng[s] : -1;
            double free_to = r_obj > 0 ? r_obj - MAP_CELL_CM / 2 : (rng[s] > 0 ? MAP_FLOOR_FAR_CM : MAP_FLOOR_OPEN_CM);
            double a = (world_deg + ang[s]) * M_PI / 180, c = cos(a), sn = sin(a);
            for (double r = 12; r <= free_to; r += MAP_CELL_CM / 2) {
                int i, j;
                if (!cell(x + r * c, y + r * sn, i, j)) break;
                int k = at(i, j);
                if (stamp[k] == view_n) continue;
                stamp[k] = view_n;
                int8_t& v = fresh(k);
                v = (int8_t)std::max(MAP_OCC_MIN, v + MAP_OCC_FREE);
            }
            int i, j;
            if (r_obj > 0 && cell(x + r_obj * c, y + r_obj * sn, i, j)) {
                int k = at(i, j);
                stamp[k] = view_n;
                int8_t& v = fresh(k);
                v = (int8_t)std::min(MAP_OCC_MAX, v + MAP_FLOOR_HIT);
                hit[k] = now_;
                by[k] = 3;
            }
        }
    }
    // the camera looked toward world_deg (+- half_deg) from x, y: cells out to range_cm, up to the
    // first blocked one, are seen
    void view(double x, double y, double world_deg, double half_deg, double range_cm, unsigned now) {
        tick(now);
        uint32_t t = now ? now : 1;
        for (double d = -half_deg; d <= half_deg + 0.01; d += 3) {
            double a = (world_deg + d) * M_PI / 180, c = cos(a), s = sin(a);
            for (double r = 0; r <= range_cm; r += MAP_CELL_CM / 2) {
                int i, j;
                if (!cell(x + r * c, y + r * s, i, j)) break;
                seen[at(i, j)] = t;
                if (o(at(i, j)) >= (MAP_VIEW_STOP_ANY ? 1 : MAP_OCC_BLOCKED)) break;   // a wall: what is behind it is not seen (one stray echo
                                                           // stopped every look there: ride 20261227_135715, 14 looks)
            }
        }
    }

    // a wall on the map within cm ahead of x, y going world_deg, in a corridor ROBU's width: a bumper from the map,
    // for drives the sonar can miss (a wall met at a slant gives no echo)
    // which of ROBU's three lanes (1 right, 2 middle, 4 left: MAP_BUMP_HALF_CM apart) has a wall within cm ahead
    // recent_ms: only walls put there this recently (0: any; the encoders' drift moves old walls onto open floor)
    int lanes_blocked(double x, double y, double world_deg, double cm, unsigned recent_ms = 0) const {
        double a = world_deg * M_PI / 180, c = cos(a), s = sin(a);
        int m = 0, bit = 1;
        for (double side = -MAP_BUMP_HALF_CM; side <= MAP_BUMP_HALF_CM + 0.1; side += MAP_BUMP_HALF_CM, bit <<= 1)
            for (double r = 12; r <= cm; r += MAP_CELL_CM / 2) {
                int i, j;
                if (!cell(x + r * c - side * s, y + r * s + side * c, i, j)) { if (!MAP_SLIDE) m |= bit; break; }   // (the edge: no wall)
                if (blocked(i, j) && (!recent_ms || (hit[at(i, j)] && now_ - hit[at(i, j)] < recent_ms))) { m |= bit; break; }
            }
        return m;
    }
    // a lane's walls (l: 0 right, 1 middle, 2 left) within cm ahead taken off the map: looked at, nothing there
    void clear_lane(int l, double x, double y, double world_deg, double cm) {
        double a = world_deg * M_PI / 180, c = cos(a), s = sin(a), side = (l - 1) * MAP_BUMP_HALF_CM;
        for (double r = 12; r <= cm; r += MAP_CELL_CM / 2) {
            int i, j;
            if (cell(x + r * c - side * s, y + r * s + side * c, i, j) && blocked(i, j)) fresh(at(i, j)) = MAP_OCC_FREE;
        }
    }
    // what lanes_blocked found, in words (for the ride's record): each lane's nearest wall, what put it there and when
    std::string lanes_why(double x, double y, double world_deg, double cm, unsigned recent_ms = 0) const {
        static const char* LANE[3] = {"right", "middle", "left"};
        static const char* BY[4] = {"?", "sonar", "sonar's side", "floor camera"};
        double a = world_deg * M_PI / 180, c = cos(a), s = sin(a);
        std::string out;
        for (int l = 0; l < 3; l++) {
            double side = (l - 1) * MAP_BUMP_HALF_CM;
            for (double r = 12; r <= cm; r += MAP_CELL_CM / 2) {
                int i, j;
                char t[96];
                if (!cell(x + r * c - side * s, y + r * s + side * c, i, j)) {
                    if (MAP_SLIDE) break;
                    snprintf(t, sizeof(t), "%s %.0f cm: the map's edge", LANE[l], r);
                } else if (blocked(i, j) && (!recent_ms || (hit[at(i, j)] && now_ - hit[at(i, j)] < recent_ms)))
                    snprintf(t, sizeof(t), "%s %.0f cm: %s %.1f s ago, count %d", LANE[l], r, BY[by[at(i, j)] & 3],
                             (now_ - hit[at(i, j)]) / 1000.0, o(at(i, j)));
                else continue;
                out += (out.empty() ? "" : "; ") + std::string(t);
                break;
            }
        }
        return out;
    }
    // sides_only: the middle lane left out (the sonar has just read clear along it)
    bool wall_ahead(double x, double y, double world_deg, double cm, bool sides_only = false) const {
        double a = world_deg * M_PI / 180, c = cos(a), s = sin(a);
        for (double side = -MAP_BUMP_HALF_CM; side <= MAP_BUMP_HALF_CM + 0.1; side += MAP_BUMP_HALF_CM) {   // ROBU's width
            if (sides_only && fabs(side) < 1) continue;
            for (double r = 12; r <= cm; r += MAP_CELL_CM / 2) {
                int i, j;
                if (!cell(x + r * c - side * s, y + r * s + side * c, i, j)) return true;
                if (blocked(i, j)) return true;
            }
        }
        return false;
    }

    // ROBU at x, y: near the edge (MAP_SLIDE_CM), the map moves along. p: a plan made on it, its way (cells) moved too
    // (places in cm stay as they are)
    struct Plan;
    bool slide(double x, double y, Plan* p = nullptr);
    template <class T> static void slide_cells(T* a, int di, int dj) {
        std::vector<T> old(a, a + MAP_N * MAP_N);
        for (int j = 0; j < MAP_N; j++)
            for (int i = 0; i < MAP_N; i++) {
                int i0 = i + di, j0 = j + dj;
                a[at(i, j)] = i0 >= 0 && j0 >= 0 && i0 < MAP_N && j0 < MAP_N ? old[at(i0, j0)] : T(0);
            }
    }

    // passable for ROBU (10 cm round, a cell is 20): not blocked (next to blocked costs more: near())
    bool passable(int i, int j) const {
        if (i < 1 || j < 1 || i >= MAP_N - 1 || j >= MAP_N - 1) return false;
        return !blocked(i, j);
    }
    bool near(int i, int j) const {   // a blocked cell next to it
        for (int dj = -1; dj <= 1; dj++)
            for (int di = -1; di <= 1; di++)
                if ((di || dj) && blocked(i + di, j + dj)) return true;
        return false;
    }
    // nothing blocked in a corridor ROBU's width along the straight line between two points (cm); roomy: a wider one
    // either (past the first 30 cm: ROBU may start beside something)
    bool clear_line(double x0, double y0, double x1, double y1, bool roomy = false) const {
        double L = hypot(x1 - x0, y1 - y0);
        if (L < 1) return true;
        double ux = (x1 - x0) / L, uy = (y1 - y0) / L;
        double half = roomy ? MAP_ROOMY_HALF_CM : MAP_BUMP_HALF_CM;   // a corridor ROBU's width (or roomier)
        for (double r = 0; r <= L; r += MAP_CELL_CM / 2)
            for (double side = -half; side <= half + 0.1; side += half) {
                int i, j;
                if (!cell(x0 + ux * r - uy * side, y0 + uy * r + ux * side, i, j)) return false;
                if (r > MAP_CELL_CM && !passable(i, j)) return false;
            }
        return true;
    }

    struct Plan {
        bool ok = false;
        double gx = 0, gy = 0;      // the goal (an unseen cell, or the place asked for)
        double wx = 0, wy = 0;      // where to drive first: the furthest point of the way there in a
                                    // straight, clear line, at most MAP_LEG_MAX_CM
        double path_cm = 0;         // the way's length
        bool look_only = false;     // the goal is in view range in a clear line: turn to it and look
        int unseen = 0;             // unseen cells around the goal
        std::vector<int> path;      // cells, from ROBU to the goal
    };
    // the nearest floor not seen lately (goal_x < -1e8), or the cell at goal_x, goal_y, and the way
    // heading_deg: ROBU's (turning costs: MAP_TURN_CM_DEG); -1e9: any way as good
    Plan plan(double x, double y, unsigned now, double goal_x = -1e9, double goal_y = 0, double heading_deg = -1e9) const {
        Plan p;
        int si, sj, ti = -1, tj = -1;
        if (!cell(x, y, si, sj)) return p;
        bool to_place = goal_x > -1e8;
        if (to_place && !cell(goal_x, goal_y, ti, tj)) return p;
        static thread_local std::vector<float> dist;
        static thread_local std::vector<int> from;
        static thread_local std::vector<uint8_t> unk;   // unknown cells crossed on the way to each
        dist.assign(MAP_N * MAP_N, 1e9f);
        from.assign(MAP_N * MAP_N, -1);
        unk.assign(MAP_N * MAP_N, 0);
        static thread_local std::vector<int> via;       // the way's first cell about 60 cm off (the turn it starts with)
        via.assign(MAP_N * MAP_N, -1);
        typedef std::pair<float, int> Q;
        std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
        dist[at(si, sj)] = 0;
        q.push({0.f, at(si, sj)});
        int goal = -1;
        double best_u = -1;
        while (!q.empty()) {
            Q top = q.top();
            q.pop();
            int c = top.second;
            if (top.first > dist[c]) continue;
            int i = c % MAP_N, j = c / MAP_N;
            double here_cm = top.first * MAP_CELL_CM;
            if (here_cm > MAP_PLAN_MAX_CM) break;
            if (to_place ? (abs(i - ti) <= 1 && abs(j - tj) <= 1)
                         : (here_cm >= MAP_CELL_CM * 1.5 && !is_seen(i, j, now) && !was_tried(i, j, now) &&
                            unseen_around(i, j, now) >= MAP_GOAL_MIN_UNSEEN)) {
                if (to_place || !MAP_GOAL_GAIN) { goal = c; break; }
                double turn = 0;
                if (MAP_TURN_CM_DEG > 0 && heading_deg > -1e8 && via[c] >= 0) {
                    turn = atan2(cy(via[c] / MAP_N) - y, cx(via[c] % MAP_N) - x) * 180 / M_PI - heading_deg;
                    turn = fabs(remainder(turn, 360.0));
                }
                double u = gain(i, j, now) / (here_cm + MAP_GAIN_COST0_CM + MAP_TURN_CM_DEG * turn);
                if (u > best_u) { best_u = u; goal = c; }
            }
            for (int dj = -1; dj <= 1; dj++)
                for (int di = -1; di <= 1; di++) {
                    if (!di && !dj) continue;
                    int ni = i + di, nj = j + dj;
                    if (!passable(ni, nj) && !(ni == si && nj == sj)) continue;
                    int n = at(ni, nj);
                    bool known = known_free(ni, nj) || visited[n];
                    int u = unk[c] + (known ? 0 : 1);
                    if (u > MAP_UNKNOWN_STEPS && !to_place) continue;
                    float w = (di && dj ? 1.414f : 1.f) * (known ? 1.f : (float)MAP_UNKNOWN_COST) +
                              (near(ni, nj) ? 2.f : 0.f);   // keep off walls where there is room
                    if (dist[c] + w < dist[n]) { dist[n] = dist[c] + w; from[n] = c; via[n] = here_cm < 60 ? n : via[c]; unk[n] = (uint8_t)std::min(u, 255); q.push({dist[n], n}); }
                }
        }
        if (goal < 0) return p;
        for (int c = goal; c >= 0; c = from[c]) p.path.push_back(c);
        std::reverse(p.path.begin(), p.path.end());
        p.ok = true;
        p.gx = cx(goal % MAP_N);
        p.gy = cy(goal / MAP_N);
        p.path_cm = dist[goal] * MAP_CELL_CM;
        p.unseen = to_place ? 0 : unseen_around(goal % MAP_N, goal / MAP_N, now);
        // the leg: the furthest path point in a clear straight line, within MAP_LEG_MAX_CM: one with room
        // round the line and its end (nothing blocked next to them) if there is one, else any clear one
        p.wx = cx(p.path.size() > 1 ? p.path[1] % MAP_N : si);
        p.wy = cy(p.path.size() > 1 ? p.path[1] / MAP_N : sj);
        bool roomy_found = false;
        for (int pass = 0; pass < 2 && (!roomy_found || hypot(p.wx - x, p.wy - y) < MAP_LEG_SHORT_CM); pass++) {
            bool roomy = pass == 0;
            for (size_t k = 1; k < p.path.size(); k++) {
                int pi2 = p.path[k] % MAP_N, pj2 = p.path[k] / MAP_N;
                double px = cx(pi2), py = cy(pj2);
                if (hypot(px - x, py - y) > MAP_LEG_MAX_CM) break;
                if (!clear_line(x, y, px, py, roomy)) break;
                if (roomy && near(pi2, pj2)) continue;   // an end beside something: look further on
                p.wx = px;
                p.wy = py;
                if (roomy) roomy_found = true;
            }
        }
        p.look_only = !to_place && hypot(p.gx - x, p.gy - y) < MAP_VIEW_CM * 0.8 && clear_line(x, y, p.gx, p.gy);
        return p;
    }
    // what a look from cell i, j would show not seen yet: unseen floor cells along 16 rays out to MAP_GAIN_CM, each
    // stopping at a blocked cell
    int gain(int i, int j, unsigned now) const {
        static thread_local std::vector<uint32_t> stamp;
        static thread_local uint32_t gn = 0;
        if (stamp.empty()) stamp.assign(MAP_N * MAP_N, 0);
        gn++;
        int n = 0;
        for (int k = 0; k < 16; k++) {
            double a = k * M_PI / 8, c = cos(a), s = sin(a);
            for (double r = MAP_CELL_CM / 2; r <= MAP_GAIN_CM; r += MAP_CELL_CM / 2) {
                int a2 = i + (int)lround(r * c / MAP_CELL_CM), b2 = j + (int)lround(r * s / MAP_CELL_CM);
                if (a2 < 0 || b2 < 0 || a2 >= MAP_N || b2 >= MAP_N || blocked(a2, b2)) break;
                int q = at(a2, b2);
                if (stamp[q] == gn) continue;
                stamp[q] = gn;
                if (!is_seen(a2, b2, now)) n++;
            }
        }
        return n;
    }
    // what a look from x, y toward world_deg would show not seen yet: cells within range_cm, up to a wall (as view())
    int view_gain(double x, double y, double world_deg, double half_deg, double range_cm, unsigned now) const {
        std::vector<int> cells;
        for (double d = -half_deg; d <= half_deg + 0.01; d += 3) {
            double a = (world_deg + d) * M_PI / 180, c = cos(a), s = sin(a);
            for (double r = 0; r <= range_cm; r += MAP_CELL_CM / 2) {
                int i, j;
                if (!cell(x + r * c, y + r * s, i, j) || blocked(i, j)) break;
                if (!is_seen(i, j, now)) cells.push_back(at(i, j));
            }
        }
        std::sort(cells.begin(), cells.end());
        return (int)(std::unique(cells.begin(), cells.end()) - cells.begin());
    }
    int unseen_around(int i, int j, unsigned now) const {
        int n = 0;
        for (int dj = -2; dj <= 2; dj++)
            for (int di = -2; di <= 2; di++) {
                int a = i + di, b = j + dj;
                if (a >= 0 && b >= 0 && a < MAP_N && b < MAP_N && !is_seen(a, b, now) && !blocked(a, b)) n++;
            }
        return n;
    }
    // how many cells have been seen lately
    int seen_cells(unsigned now) const {
        int n = 0;
        for (int k = 0; k < MAP_N * MAP_N; k++) if (seen[k] && now - seen[k] < MAP_SEEN_KEEP_MS) n++;
        return n;
    }

    // a picture of the map, px x px (BGR), centred on what is known: unknown dark, free floor grey,
    // seen floor teal (fading as it ages), blocked light, ROBU's track blue, ROBU (triangle, its
    // heading), the doll's last place (orange), the goal (cross) and the way there
    void render(cv::Mat& img, int px, double x, double y, double heading_deg, unsigned now,
                const Plan* goal = nullptr, bool doll_known = false, double doll_x = 0, double doll_y = 0) const {
        img.create(px, px, CV_8UC3);
        img.setTo(cv::Scalar(30, 24, 20));
        int i0 = MAP_N, i1 = -1, j0 = MAP_N, j1 = -1;
        for (int j = 0; j < MAP_N; j++)
            for (int i = 0; i < MAP_N; i++)
                if (o(at(i, j)) || seen[at(i, j)] || visited[at(i, j)]) {
                    i0 = std::min(i0, i); i1 = std::max(i1, i); j0 = std::min(j0, j); j1 = std::max(j1, j);
                }
        int ri, rj;
        cell(x, y, ri, rj);
        if (i1 < 0) { i0 = i1 = ri; j0 = j1 = rj; }
        i0 = std::min(i0, ri); i1 = std::max(i1, ri); j0 = std::min(j0, rj); j1 = std::max(j1, rj);
        int span = std::max(std::max(i1 - i0, j1 - j0) + 3, 20);   // at least 4 m across
        double mi = (i0 + i1) / 2.0, mj = (j0 + j1) / 2.0, k = (double)px / span;
        auto to = [&](double wx, double wy) {   // world cm -> image (y up)
            double fi = wx / MAP_CELL_CM + MAP_N / 2 - oi_, fj = wy / MAP_CELL_CM + MAP_N / 2 - oj_;
            return cv::Point2d(px / 2.0 + (fi - mi - 0.5) * k, px / 2.0 - (fj - mj - 0.5) * k);
        };
        for (int j = 0; j < MAP_N; j++)
            for (int i = 0; i < MAP_N; i++) {
                int c = at(i, j);
                cv::Scalar col;
                bool any = true;
                if (blocked(i, j)) col = cv::Scalar(170, 200, 225);
                else if (seen[c] && now - seen[c] < MAP_SEEN_KEEP_MS) {
                    double age = (double)(now - seen[c]) / MAP_SEEN_KEEP_MS;   // teal, fading
                    col = cv::Scalar(150 - 70 * age, 140 - 60 * age, 40 + 10 * age);
                } else if (o(c) < 0 || visited[c]) col = cv::Scalar(78, 70, 64);
                else any = false;
                if (!any) continue;
                cv::Point2d a = to(cx(i) - MAP_CELL_CM / 2, cy(j) + MAP_CELL_CM / 2);
                cv::rectangle(img, cv::Rect((int)floor(a.x), (int)floor(a.y), (int)ceil(k), (int)ceil(k)), col, cv::FILLED);
                if (visited[c]) cv::circle(img, to(cx(i), cy(j)), std::max(1, (int)(k / 5)), cv::Scalar(255, 168, 56), cv::FILLED);
            }
        if (goal && goal->ok) {
            cv::Point2d r = to(x, y);
            for (size_t n = 1; n < goal->path.size(); n++)
                cv::line(img, to(cx(goal->path[n - 1] % MAP_N), cy(goal->path[n - 1] / MAP_N)),
                         to(cx(goal->path[n] % MAP_N), cy(goal->path[n] / MAP_N)), cv::Scalar(90, 200, 255), 1, cv::LINE_AA);
            cv::line(img, r, to(goal->wx, goal->wy), cv::Scalar(40, 176, 255), 2, cv::LINE_AA);
            cv::Point2d g = to(goal->gx, goal->gy);
            int s = std::max(4, (int)(k * 0.6));
            cv::line(img, g + cv::Point2d(-s, -s), g + cv::Point2d(s, s), cv::Scalar(40, 176, 255), 2, cv::LINE_AA);
            cv::line(img, g + cv::Point2d(-s, s), g + cv::Point2d(s, -s), cv::Scalar(40, 176, 255), 2, cv::LINE_AA);
        }
        if (doll_known) cv::circle(img, to(doll_x, doll_y), std::max(4, (int)(k * 0.5)), cv::Scalar(12, 137, 232), cv::FILLED, cv::LINE_AA);
        double a = heading_deg * M_PI / 180, L = std::max(8.0, k * 1.3);
        cv::Point2d r = to(x, y), f(cos(a), -sin(a)), sd(-f.y, f.x);
        std::vector<cv::Point> tri = {r + f * L, r - f * (L * 0.6) + sd * (L * 0.6), r - f * (L * 0.6) - sd * (L * 0.6)};
        cv::fillConvexPoly(img, tri, cv::Scalar(255, 255, 255), cv::LINE_AA);
        char t[48];
        snprintf(t, sizeof(t), "1 m = %.0f px", 100 / MAP_CELL_CM * k);
        cv::putText(img, t, cv::Point(6, px - 6), cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(165, 152, 142), 1, cv::LINE_AA);
    }
};

inline bool ExploreMap::slide(double x, double y, Plan* p) {
    int i, j, near_edge = (int)(MAP_SLIDE_CM / MAP_CELL_CM);
    if (!MAP_SLIDE) return false;
    cell(x, y, i, j);
    int di = i < near_edge || i >= MAP_N - near_edge ? i - MAP_N / 2 : 0;
    int dj = j < near_edge || j >= MAP_N - near_edge ? j - MAP_N / 2 : 0;
    if (!di && !dj) return false;
    slide_cells(occ, di, dj);
    slide_cells(heard, di, dj);
    slide_cells(seen, di, dj);
    slide_cells(visited, di, dj);
    slide_cells(tried, di, dj);
    slide_cells(hit, di, dj);
    slide_cells(by, di, dj);
    oi_ += di;
    oj_ += dj;
    if (p) {
        std::vector<int> way;
        for (int c : p->path) {
            int a = c % MAP_N - di, b = c / MAP_N - dj;
            if (a >= 0 && b >= 0 && a < MAP_N && b < MAP_N) way.push_back(at(a, b));
        }
        p->path.swap(way);
    }
    return true;
}

#endif
