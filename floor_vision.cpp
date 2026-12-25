// Floor boundary from ROBU's camera: see floor_vision.h
#include "floor_vision.h"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

namespace {
const int W = 160, H = 120;          // analysed at this size (~1 ms)
const double MIN_SD_L = 6, MIN_SD_AB = 3;   // the floor model's least spread (Lab, 8-bit scale)
const double AHEAD_DEG = 12;         // the ultrasonic beam's half width: strips used for calibration

cv::Vec3d floor_sd(const cv::Scalar& s)
{
    return cv::Vec3d(std::max(s[0], MIN_SD_L), std::max(s[1], MIN_SD_AB), std::max(s[2], MIN_SD_AB));
}
}

FloorResult FloorVision::analyse(const cv::Mat& bgr, const FloorCal& cal, bool floor_ahead)
{
    FloorHints h;
    h.floor_ahead = floor_ahead;
    return analyse(bgr, cal, h);
}

FloorResult FloorVision::analyse(const cv::Mat& bgr, const FloorCal& cal, const FloorHints& hints)
{
    auto t0 = std::chrono::steady_clock::now();
    const FloorParams& P = params;
    FloorResult res;
    res.frame_w = bgr.cols;
    res.frame_h = bgr.rows;
    if (bgr.empty() || bgr.type() != CV_8UC3) return res;
    cv::Mat small, lab;
    cv::resize(bgr, small, cv::Size(W, H), 0, 0, cv::INTER_AREA);
    cv::GaussianBlur(small, small, cv::Size(5, 5), 0);   // tile grout and specks fade
    cv::cvtColor(small, lab, cv::COLOR_BGR2Lab);
    double scale_y = (double)bgr.rows / H, scale_x = (double)bgr.cols / W;
    // the picture's overall lightness: the camera's automatic exposure moves it, and the floor's
    // lightness with it (it darkens as ROBU nears a wall that fills the view, for example)
    cv::Scalar whole = cv::mean(lab);
    double gl = std::max(1.0, whole[0]);
    res.light = gl / 255;

    // floor surfaces, learnt from rows that are certainly floor:
    //  * floor_below (from the ultrasonic distance): everything below the row where something
    //    that far would stand, in the middle of the picture (inside the sensor's beam). This keeps
    //    the surfaces following the light and the exposure even close to a wall, and finds every
    //    surface between ROBU and the echo (the carpet it stands on and the tiles beyond);
    //  * else floor_ahead: the bottom middle of the picture (the sensor says there is room ahead).
    // A wall or a box can look like the floor in colour; this way neither is ever learnt as it.
    frame_n_++;
    cv::Rect learn_r;
    if (P.learn_below && hints.floor_below > 0) {
        int y0 = (int)std::ceil(hints.floor_below / scale_y) + 3;
        if (y0 <= H - 6) learn_r = cv::Rect(W / 4, y0, W / 2, H - y0);
    }
    if (learn_r.area() == 0 && hints.floor_ahead) learn_r = cv::Rect(W / 4, H - 12, W / 2, 12);
    if (learn_r.area() > 0) learn(lab, learn_r, gl);
    // the surfaces in use (seen in two frames, or the only one) at today's exposure: lightness
    // scaled with the picture's
    std::vector<cv::Vec3d> means, sds;
    for (const Surface& S : surf_) {
        if (S.hits < 2 && surf_.size() > 1) continue;
        cv::Vec3d m = S.mean, d = S.sd;
        if (P.exposure_comp) {
            double g = std::min(2.0, std::max(0.5, gl / S.light));
            m[0] *= g;
            d[0] = std::max(MIN_SD_L, d[0] * g);
        }
        means.push_back(m);
        sds.push_back(d);
    }
    if (means.empty()) {   // no floor seen yet
        res.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return res;
    }
    auto q = [&](const cv::Vec3b& p, const cv::Vec3d& m, const cv::Vec3d& d) {
        double dl = P.l_weight * (p[0] - m[0]) / d[0], da = (p[1] - m[1]) / d[1], db = (p[2] - m[2]) / d[2];
        return std::sqrt(dl * dl + da * da + db * db);
    };
    // distance to the nearest floor surface, and that surface
    auto q_floor = [&](const cv::Vec3b& p, size_t* which = nullptr) {
        double best = 1e9;
        for (size_t i = 0; i < means.size(); i++) {
            double v = q(p, means[i], sds[i]);
            if (v < best) { best = v; if (which) *which = i; }
        }
        return best;
    };

    // for finding an obstacle's foot exactly: lightness at half size, and its vertical gradient
    cv::Mat grey, grey_s, gy;
    bool objects = P.use_objects && !hints.objects.empty();
    if (P.refine || objects) {
        cv::cvtColor(bgr, grey, cv::COLOR_BGR2GRAY);
        cv::resize(grey, grey_s, cv::Size(bgr.cols / 2, bgr.rows / 2), 0, 0, cv::INTER_AREA);
        cv::GaussianBlur(grey_s, grey_s, cv::Size(3, 3), 0);
        cv::Sobel(grey_s, gy, CV_32F, 0, 1, 3);
    }

    // each strip, from the bottom up: floor rows (most pixels the floor's colour) until a run of
    // RUN rows that are not, or a step: the rows above clearly unlike the rows below (the foot of
    // a wall whose colour is near the floor's). Grout and small marks are neither: the floor's
    // colour lies on both sides of them.
    const int sw = W / N_COLUMNS, STEP_ROWS = 4;
    int top = cal.ok() ? std::max(0, (int)std::ceil(cal.horizon / scale_y) + 1) : H / 3;
    double f = cal.f * bgr.cols / 640.0, cx = bgr.cols / 2.0;
    res.cols.resize(N_COLUMNS);
    std::vector<double> frac(H);
    std::vector<cv::Vec3d> mean_row(H);
    for (int c = 0; c < N_COLUMNS; c++) {
        FloorColumn& col = res.cols[c];
        col.x = (c * sw + sw / 2.0) * scale_x;
        for (int y = top; y < H; y++) {
            int n = 0;
            cv::Vec3d sum(0, 0, 0);
            const cv::Vec3b* row = lab.ptr<cv::Vec3b>(y);
            for (int x = c * sw; x < (c + 1) * sw; x++) {
                n += q_floor(row[x]) < P.floor_q;
                sum += cv::Vec3d(row[x][0], row[x][1], row[x][2]);
            }
            frac[y] = (double)n / sw;
            mean_row[y] = sum * (1.0 / sw);
        }
        if ((frac[H - 1] + frac[H - 2] + frac[H - 3]) / 3 < 0.5) {   // no floor at the bottom
            col.blocked = true;
            col.row = bgr.rows - 1;
        } else {
            int found = -1;
            for (int y = H - 1 - STEP_ROWS; y - P.run + 1 >= top && found < 0; y--) {
                bool run = true;
                for (int k = 0; k < P.run && run; k++) run = frac[y - k] < 0.5;
                if (run) { found = y; break; }
                if (y - STEP_ROWS < top) continue;
                cv::Vec3d below(0, 0, 0), above(0, 0, 0);
                for (int k = 1; k <= STEP_ROWS; k++) { below += mean_row[y + k]; above += mean_row[y - k + 1]; }
                below *= 1.0 / STEP_ROWS;
                above *= 1.0 / STEP_ROWS;
                cv::Vec3b ab((uchar)above[0], (uchar)above[1], (uchar)above[2]);
                cv::Vec3b bl((uchar)below[0], (uchar)below[1], (uchar)below[2]);
                // a step: the rows above unlike the rows below, and unlike every floor surface
                // (carpet to tiles is a step between two floors, not an obstacle's foot)
                size_t sb = 0;
                q_floor(bl, &sb);
                if (q(ab, below, sds[sb]) > P.step_q && q_floor(ab) > P.step_q) found = y;
            }
            if (found >= 0) {
                col.row = (found + 0.5) * scale_y;
                if (P.refine) {
                    double r = refine_foot(grey_s, gy, col.x, col.row, cal);
                    if (r != col.row) col.source = 1;
                    col.row = r;
                }
            }
        }
        // detected objects over this strip: an object stands where its box ends. The floor test
        // missed it (boundary farther, or none): the box's foot. The boundary is a little nearer
        // than the foot: that is the object's reflection or shadow on the floor: the foot.
        if (objects) {
            for (const FloorObject& o : hints.objects) {
                const cv::Rect& b = o.box;
                if (o.score < P.object_score || b.width < 8) continue;
                if (std::find(P.object_ignore.begin(), P.object_ignore.end(), o.name) != P.object_ignore.end()) continue;
                double inset = 0.12 * b.width;
                if (col.x < b.x + inset || col.x > b.x + b.width - inset) continue;
                double foot = b.y + b.height;
                if (cal.ok() && foot < cal.horizon + 4) continue;   // not standing on the floor in view
                if (foot >= bgr.rows - 3) {                          // its foot is below the picture
                    if (col.row < 0 || col.row < bgr.rows - 1 - 0.5 * b.height) {
                        col.blocked = true;
                        col.row = bgr.rows - 1;
                        col.source = 2;
                    }
                    continue;
                }
                double band = std::max(6.0, 0.1 * b.height);   // the box's edge is this unsure
                double e = edge_near(grey_s, gy, col.x, foot - band, foot + band);
                if (e > 0) foot = e;
                double reflect = std::max(P.refine_up_px, 0.5 * b.height);
                if (col.row < 0 || col.row < foot - P.object_tol_px ||
                    (col.row > foot + P.object_tol_px && col.row - foot <= reflect)) {
                    col.row = foot;
                    col.blocked = false;
                    col.source = 2;
                }
            }
        }
        double fwd, left;
        if (cal.ok() && col.row >= 0 && col.row > cal.horizon + 2 &&
            cal.ground(col.x, col.blocked ? bgr.rows : col.row, bgr.cols, bgr.rows, fwd, left)) {
            if (col.blocked) { fwd *= 0.9; left *= 0.9; }   // nearer than the nearest floor in view
            col.angle = std::atan2(left, fwd) * 180 / M_PI;
            col.range = std::hypot(left, fwd);
        } else if (cal.ok()) {
            col.angle = std::atan2(cx - col.x, f) * 180 / M_PI;
        }
    }
    res.valid = true;
    check_with_sonar(res, cal, hints);
    res.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return res;
}

// learn the floor from rows certainly floor (r, at analysis size), a band of rows at a time from
// the bottom up: each band joins the surface it looks like, or starts a new one if it is even
// (a band across a carpet's edge is not). The least lately seen surface makes room.
void FloorVision::learn(const cv::Mat& lab, const cv::Rect& r, double gl)
{
    const int BAND = 6;
    const FloorParams& P = params;
    std::vector<cv::Vec3d> sum_m(surf_.size() + 4), sum_s(surf_.size() + 4);
    std::vector<int> n(surf_.size() + 4, 0);
    for (int y1 = r.y + r.height; y1 - BAND >= r.y; y1 -= BAND) {
        cv::Scalar m, s;
        cv::meanStdDev(lab(cv::Rect(r.x, y1 - BAND, r.width, BAND)), m, s);
        cv::Vec3d bm(m[0], m[1], m[2]), bs = floor_sd(s);
        int best = -1;
        double bq = 1e9;
        for (size_t i = 0; i < surf_.size(); i++) {
            const Surface& S = surf_[i];
            double g = P.exposure_comp ? std::min(2.0, std::max(0.5, gl / S.light)) : 1.0;
            double dl = P.l_weight * (bm[0] - S.mean[0] * g) / std::max(MIN_SD_L, S.sd[0] * g);
            double da = (bm[1] - S.mean[1]) / S.sd[1], db = (bm[2] - S.mean[2]) / S.sd[2];
            double v = std::sqrt(dl * dl + da * da + db * db);
            if (v < bq) { bq = v; best = (int)i; }
        }
        if (best < 0 || bq >= P.floor_q) {
            if (bs[0] > 18 || bs[1] > 8 || bs[2] > 8) continue;   // uneven: two surfaces, or not floor
            Surface S;
            S.mean = bm;
            S.sd = bs;
            S.light = gl;
            if ((int)surf_.size() < std::max(1, P.surfaces)) {
                surf_.push_back(S);
                best = (int)surf_.size() - 1;
            } else {   // the one seen longest ago (not one seen in this frame)
                best = -1;
                for (size_t i = 0; i < surf_.size(); i++)
                    if (surf_[i].last != frame_n_ && (best < 0 || surf_[i].last < surf_[best].last)) best = (int)i;
                if (best < 0) continue;
                surf_[best] = S;
                n[best] = 0;
                sum_m[best] = sum_s[best] = cv::Vec3d(0, 0, 0);
            }
            surf_[best].last = frame_n_;
            surf_[best].hits = 1;
            continue;   // a new surface: nothing more to average this frame
        }
        sum_m[best] += bm;
        sum_s[best] += bs;
        n[best]++;
    }
    for (size_t i = 0; i < surf_.size(); i++) {
        if (!n[i]) continue;
        Surface& S = surf_[i];
        S.mean = 0.9 * S.mean + 0.1 * (sum_m[i] * (1.0 / n[i]));
        S.sd = 0.9 * S.sd + 0.1 * (sum_s[i] * (1.0 / n[i]));
        S.light = 0.9 * S.light + 0.1 * gl;
        if (S.last != frame_n_) S.hits++;
        S.last = frame_n_;
    }
}

// the ultrasonic sensor's echo against the boundary inside its beam: agreeing strips are
// confirmed; strips clearly nearer than the echo are flat lines on the floor (not things: the
// sensor hears the nearest thing in its beam), and so are the strips the same line runs on to
// beside the beam. Detected objects are never flattened (the sensor can miss a low one).
void FloorVision::check_with_sonar(FloorResult& res, const FloorCal& cal, const FloorHints& h) const
{
    const FloorParams& P = params;
    if (!P.sonar_check || h.sonar_cm <= 0 || !cal.ok()) return;
    std::vector<FloorColumn>& c = res.cols;
    double s = h.sonar_cm, tol = std::max(P.sonar_tol_cm, P.sonar_tol_frac * s);
    double follow = P.flat_follow_px * res.frame_h / 480.0;
    for (FloorColumn& col : c) {
        if (col.range <= 0 || std::fabs(col.angle) > P.sonar_beam_deg) continue;
        if (std::fabs(col.range - s) <= tol || (col.blocked && s < P.near_clear_cm)) col.verified = 1;
        else if (col.range < s - tol && col.source != 2) col.verified = -1;
    }
    int n = (int)c.size();
    for (int step = -1; step <= 1; step += 2)
        for (int i = 0; i < n; i++) {
            if (c[i].verified != -1 || c[i].blocked) continue;
            for (int j = i + step; j >= 0 && j < n; j += step) {
                const FloorColumn& a = c[j - step];
                FloorColumn& b = c[j];
                if (b.verified != 0 || b.source == 2 || b.row < 0 || b.blocked) break;
                if (std::fabs(a.row - b.row) > follow) break;
                b.verified = -1;
            }
        }
    for (FloorColumn& col : c) {
        if (col.blocked && col.verified == 0 && col.source != 2 && s >= P.near_clear_cm) col.verified = -1;
        if (col.verified == -1) col.range = -1;
    }
}

// The colour test stops where the floor stops looking like floor. On a glossy floor that is often
// below an obstacle's real foot: its reflection (and its shadow) darken or tint the floor in front
// of it. The foot itself is a crisp horizontal edge about which the picture mirrors (the obstacle
// above, its reflection below). So look up to refine_up_px above the colour boundary for the row
// with the strongest edge, counting a mirror image there double; move the boundary to it if that
// edge is strong enough. (Half-size picture: rows are 2 px.)
// the strongest horizontal edge between rows lo and hi (frame pixels) in the strip at x, at least
// edge_min strong; -1 if none (half-size picture)
double FloorVision::edge_near(const cv::Mat& grey, const cv::Mat& gy, double x, double lo, double hi) const
{
    int x0 = std::max(0, (int)(x / 2) - 5), x1 = std::min(grey.cols, (int)(x / 2) + 5);
    int r0 = std::max(1, (int)(lo / 2)), r1 = std::min(grey.rows - 2, (int)(hi / 2));
    double best = -1, best_e = params.edge_min;
    for (int r = r0; r <= r1 && x1 > x0; r++) {
        const float* d = gy.ptr<float>(r);
        double sd = 0;
        for (int i = x0; i < x1; i++) sd += d[i];
        double e = std::fabs(sd / (x1 - x0)) / 4;
        if (e > best_e) { best_e = e; best = r * 2 + 1; }
    }
    return best;
}

double FloorVision::refine_foot(const cv::Mat& grey, const cv::Mat& gy, double x, double row, const FloorCal& cal) const
{
    const FloorParams& P = params;
    int x0 = std::max(0, (int)(x / 2) - 5), x1 = std::min(grey.cols, (int)(x / 2) + 5);
    int r_hi = std::min(grey.rows - 2, (int)(row / 2) + 2);
    int r_lo = std::max(2, (int)((row - P.refine_up_px) / 2));
    if (cal.ok()) r_lo = std::max(r_lo, (int)(cal.horizon / 2) + 2);
    if (r_lo >= r_hi || x1 <= x0) return row;
    const int M = 8;   // mirror test: this many rows each side
    std::vector<double> prof(grey.rows, 0), edge(grey.rows, 0);
    int p0 = std::max(0, r_lo - M - 1), p1 = std::min(grey.rows - 1, r_hi + M + 1);
    for (int r = p0; r <= p1; r++) {
        const uchar* g = grey.ptr<uchar>(r);
        const float* d = gy.ptr<float>(r);
        double sg = 0, sd = 0;
        for (int i = x0; i < x1; i++) { sg += g[i]; sd += d[i]; }
        prof[r] = sg / (x1 - x0);
        edge[r] = std::fabs(sd / (x1 - x0)) / 4;   // Sobel's 3x3 kernel: about 4x the step per pixel
    }
    int best = -1;
    double best_score = 0;
    for (int r = r_lo; r <= r_hi; r++) {
        if (edge[r] < P.edge_min) continue;
        // mirror: the profile above r against the profile below r, reversed (correlation)
        double mirror = 0;
        if (r - M >= 0 && r + M < grey.rows) {
            double ma = 0, mb = 0;
            for (int i = 1; i <= M; i++) { ma += prof[r - i]; mb += prof[r + i]; }
            ma /= M;
            mb /= M;
            double sab = 0, saa = 0, sbb = 0;
            for (int i = 1; i <= M; i++) {
                double a = prof[r - i] - ma, b = prof[r + i] - mb;
                sab += a * b;
                saa += a * a;
                sbb += b * b;
            }
            if (saa > 1 && sbb > 1) mirror = sab / std::sqrt(saa * sbb);
        }
        double score = edge[r] * (1 + P.mirror_weight * std::max(0.0, mirror));
        if (score > best_score) { best_score = score; best = r; }
    }
    return best >= 0 ? best * 2 + 1 : row;
}

double floor_row_ahead(const FloorResult& r, const FloorCal& cal)
{
    if (!r.valid || r.cols.empty()) return -1;
    double f = cal.f * r.frame_w / 640.0, half = f * std::tan(AHEAD_DEG * M_PI / 180), cx = r.frame_w / 2.0;
    std::vector<double> rows;
    int strips = 0;
    for (const FloorColumn& c : r.cols) {
        if (std::fabs(c.x - cx) > half) continue;
        strips++;
        if (!c.blocked && c.row > 0) rows.push_back(c.row);
    }
    if (strips == 0 || rows.size() < 0.8 * strips) return -1;
    std::sort(rows.begin(), rows.end());
    double med = rows[rows.size() / 2];
    // flat: the middle 80% of the strips within 12 rows of each other
    size_t lo = rows.size() / 10, hi = rows.size() - 1 - rows.size() / 10;
    if (rows[hi] - rows[lo] > 12) return -1;
    return med;
}

// The file: "v2 pitch height focal samples rms" (or "stale": the camera was re-aimed and the
// old calibration is void), then the samples, one "s row distance" a line. The first format,
// "horizon K focal samples rms", is still read (a level camera: converted, no samples).
bool FloorCalibrator::load(FloorCal& cal)
{
    std::ifstream in(path_);
    std::string line;
    bool got = false;
    rows_.clear();
    dist_.clear();
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "s") {
            double r, d;
            if (ss >> r >> d && r > 0 && d > 0) { rows_.push_back(r); dist_.push_back(d); }
        } else if (tag == "v2") {
            FloorCal c;
            double pitch, height;
            if (ss >> pitch >> height >> c.f >> c.samples >> c.rms && height > 0 && c.f > 0) {
                c.set(pitch, height);
                cal = c;
                got = true;
            }
        } else if (tag == "stale") {
            aim_changed_ = true;
        } else if (!got) {
            std::istringstream old(line);
            FloorCal c;
            double hz, k;
            if (old >> hz >> k >> c.f >> c.samples >> c.rms && k > 0 && c.f > 0) {
                c.set(std::atan((240 - hz) / c.f) * 180 / M_PI, k / c.f);
                cal = c;
                got = true;
            }
        }
    }
    return got;
}

void FloorCalibrator::save(const FloorCal& cal) const
{
    std::ofstream out(path_);
    out << "# rc_remote3's floor camera calibration (learnt from the ultrasonic sensor; delete to relearn)\n"
        << "# v2  pitch_deg(down)  height_cm  focal_px(640 wide)  samples  rms_rows; then the samples: s row distance_cm\n";
    if (cal.ok())
        out << "v2 " << cal.pitch << " " << cal.height << " " << cal.f << " " << cal.samples << " " << cal.rms << "\n";
    else if (aim_changed_)
        out << "stale\n";
    for (size_t i = 0; i < rows_.size(); i++) out << "s " << rows_[i] << " " << dist_[i] << "\n";
}

static int distance_band(double d) { return (int)((d - 25) / 15); }

bool FloorCalibrator::add(double row, double distance_cm, FloorCal& cal)
{
    // a boundary at the foot of the picture is not one: the floor test found next to no floor
    if (row <= 0 || row >= 466 || distance_cm < 25 || distance_cm > 200) return false;
    // the camera re-aimed: nearly all the latest samples miss the fit on the same side, by a
    // lot (a wrong boundary, nearer than the wall, is a sample now and then, not 7 in 8)
    if (cal.ok()) {
        recent_.push_back(row - cal.row_at(distance_cm));
        if (recent_.size() > 8) recent_.erase(recent_.begin());
        if (recent_.size() == 8) {
            int low = 0, high = 0;
            for (double e : recent_) { low += e > 15; high += e < -15; }
            if (low >= 7 || high >= 7) {
                size_t keep = std::min<size_t>(7, rows_.size());
                rows_.erase(rows_.begin(), rows_.end() - keep);
                dist_.erase(dist_.begin(), dist_.end() - keep);
                rows_.push_back(row);
                dist_.push_back(distance_cm);
                recent_.clear();
                cal.height = 0;
                cal.k = 0;
                cal.samples = 0;
                aim_changed_ = true;
                save(cal);
                return true;
            }
        }
    }
    // spread the samples over distances: a few per 15 cm band, the oldest out first
    int band = distance_band(distance_cm), in_band = 0;
    for (double d : dist_) in_band += distance_band(d) == band;
    if (in_band >= 10)
        for (size_t i = 0; i < dist_.size(); i++)
            if (distance_band(dist_[i]) == band) {
                rows_.erase(rows_.begin() + i);
                dist_.erase(dist_.begin() + i);
                break;
            }
    rows_.push_back(row);
    dist_.push_back(distance_cm);
    if (rows_.size() > 200) {
        rows_.erase(rows_.begin());
        dist_.erase(dist_.begin());
    }
    added_++;
    if (rows_.size() < 12 || added_ % 4) return false;
    FloorCal c = cal;
    if (!fit(c)) {
        if (added_ % 20 == 0) save(cal);   // keep the samples
        return false;
    }
    bool changed = !cal.ok() || std::fabs(c.pitch - cal.pitch) > 0.05 || std::fabs(c.height - cal.height) > 0.05;
    if (changed) recent_.clear();   // misses of the new fit from here on
    cal = c;
    aim_changed_ = false;
    save(cal);
    return changed;
}

// the camera's pitch and height that put the samples' rows nearest the model's: a grid search
// (the model is not linear), each 15 cm band of distances weighted equally and misses capped,
// so neither a crowd of samples at one distance nor a few wrong boundaries decide it; then
// samples far off are dropped and it is fitted again
bool FloorCalibrator::fit(FloorCal& cal) const
{
    std::vector<int> use(rows_.size());
    for (size_t i = 0; i < use.size(); i++) use[i] = (int)i;
    FloorCal c = cal;
    double rms = 0;
    for (int pass = 0; pass < 3; pass++) {
        if (use.size() < 10) return false;
        std::map<int, int> per_band;
        for (int i : use) per_band[distance_band(dist_[i])]++;
        auto cost = [&](double p, double h) {
            FloorCal t = c;
            t.set(p, h);
            double sum = 0;
            for (int i : use) {
                double e = std::min(15.0, std::fabs(rows_[i] - t.row_at(dist_[i])));
                sum += e * e / per_band[distance_band(dist_[i])];
            }
            return sum;
        };
        double bp = c.pitch, bh = c.height, best = 1e18;
        if (pass == 0)   // coarse, everywhere; then finer near the best
            for (double p = -20; p <= 30; p += 1)
                for (double h = 3; h <= 40; h += 1) {
                    double v = cost(p, h);
                    if (v < best) { best = v; bp = p; bh = h; }
                }
        double cp = bp, ch = bh;
        for (double p = cp - 1.5; p <= cp + 1.5; p += 0.1)
            for (double h = std::max(3.0, ch - 1.5); h <= ch + 1.5; h += 0.1) {
                double v = cost(p, h);
                if (v < best) { best = v; bp = p; bh = h; }
            }
        c.set(bp, bh);
        std::vector<double> res;
        for (int i : use) res.push_back(std::fabs(rows_[i] - c.row_at(dist_[i])));
        std::vector<double> sorted = res;
        std::sort(sorted.begin(), sorted.end());
        double limit = std::max(4.0, 2.5 * 1.4826 * sorted[sorted.size() / 2]);
        std::vector<int> kept;
        rms = 0;
        for (size_t j = 0; j < use.size(); j++)
            if (res[j] <= limit) { kept.push_back(use[j]); rms += res[j] * res[j]; }
        if (kept.empty()) return false;
        rms = std::sqrt(rms / kept.size());
        use.swap(kept);
    }
    double dmin = 1e9, dmax = 0;
    for (int i : use) { dmin = std::min(dmin, dist_[i]); dmax = std::max(dmax, dist_[i]); }
    // a good fit: enough samples, over distances at least 1.6 times apart, rows close to it
    // (the boundary rows come in 4 px steps: 6-8 rows rms is the boundary's own noise), not at
    // the edge of the search (a camera far from what ROBU can be)
    if (use.size() < 10 || dmax < 1.6 * dmin || rms > 8 || c.pitch <= -19.5 || c.pitch >= 29.5 ||
        c.height <= 3.5 || c.height >= 39.5)
        return false;
    c.samples = (int)use.size();
    c.rms = rms;
    cal = c;
    return true;
}

std::string FloorCalibrator::status(const FloorCal& cal) const
{
    char t[200];
    if (cal.ok())
        snprintf(t, sizeof(t),
                 "calibrated: camera %.1f cm up, looking %.1f degrees down, horizon row %.0f (%d samples, %.1f rows rms)",
                 cal.height, cal.pitch, cal.horizon, cal.samples, cal.rms);
    else if (aim_changed_)
        snprintf(t, sizeof(t), "camera aim changed: learning again from the ultrasonic sensor (%d samples)", count());
    else
        snprintf(t, sizeof(t), "learning from the ultrasonic sensor (%d samples)", count());
    return t;
}
