// floor_tune: replay a ride recorded by rc_remote3 (~/ROBU_runs/rides/<date_time>/) through the floor
// camera's detector (floor_vision), and measure it against the ultrasonic sensor: in each frame
// where the head looked level and ahead, the camera's nearest obstacle inside the sensor's beam
// is compared with the sensor's distance. Results by light level; with --search it tries
// detector settings and writes the best per light level to floor_model.txt (rc_remote3 loads it).
//
//   make FLOOR_TUNE && ./floor_tune.exe ~/ROBU_runs/rides/20261225_133521 [more rides...] [--search] [--dump dir]
//   --dump dir: the 12 worst frames drawn into dir (magenta: the sensor's distance; dots: the
//   boundary, yellow floor colour, green the foot's edge, orange a detected object, red blocked)
#include "../vision/floor_vision.h"
#include "../vision/yolox_detector.h"
#include <opencv2/imgproc.hpp>
#include <sys/stat.h>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

static const double BEAM_DEG = 17;   // the ultrasonic sensor's half beam, as seen in the rides

struct Tele { unsigned t; int dir, pan, tilt; unsigned still; double dist; };
struct Frame { std::string path; unsigned t; };
struct Ride { std::vector<Frame> frames; std::vector<Tele> tele; };

static std::vector<std::string> split(const std::string& s, char sep)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string x;
    while (std::getline(ss, x, sep)) out.push_back(x);
    return out;
}

static bool load(const std::string& dir, Ride& ride)
{
    std::ifstream d(dir + "/drive.csv"), f(dir + "/floor.csv");
    if (!d || !f) return false;
    std::string line;
    std::getline(d, line);
    std::vector<std::string> h = split(line, ',');
    auto col = [&](const char* n) { return (int)(std::find(h.begin(), h.end(), n) - h.begin()); };
    int ct = col("t_ms"), cty = col("type"), cd = col("dir"), cdist = col("distance_cm"), cp = col("head_pan"),
        ctl = col("head_tilt"), cs = col("head_still_ms");
    while (std::getline(d, line)) {
        std::vector<std::string> v = split(line, ',');
        if ((int)v.size() <= cs || v[cty] != "tele" || v[cp].empty()) continue;
        ride.tele.push_back({(unsigned)atol(v[ct].c_str()), atoi(v[cd].c_str()), atoi(v[cp].c_str()),
                             atoi(v[ctl].c_str()), (unsigned)atol(v[cs].c_str()), atof(v[cdist].c_str())});
    }
    std::getline(f, line);
    while (std::getline(f, line)) {
        std::vector<std::string> v = split(line, ',');
        if (v.size() > 1 && !v[1].empty()) ride.frames.push_back({dir + "/frames/" + v[1], (unsigned)atol(v[0].c_str())});
    }
    return !ride.frames.empty();
}

static const Tele* tele_at(const Ride& r, unsigned t)
{
    auto it = std::upper_bound(r.tele.begin(), r.tele.end(), t, [](unsigned a, const Tele& b) { return a < b.t; });
    if (it == r.tele.begin()) return nullptr;
    return &*(it - 1);
}

struct Score {
    int n = 0, found = 0, early = 0, late = 0;
    int open = 0, false_stop = 0;   // frames with room ahead (sensor >= 60 cm); the camera blocking the way
    std::vector<double> err;   // camera - sensor, cm
    double cost() const   // what to minimise: errors, with false "too close" and misses weighed
    {
        if (n == 0) return 0;
        std::vector<double> a;
        for (double e : err) a.push_back(std::fabs(e));
        std::sort(a.begin(), a.end());
        double med = a.empty() ? 100 : a[a.size() / 2];
        return med + 60.0 * early / n + 80.0 * late / n + 40.0 * (n - found) / n;
    }
};

static const double BANDS[] = {0, 0.30, 0.40, 0.50, 1.01};
static const int NB = 4;
static int band_of(double light)
{
    for (int b = 0; b < NB; b++) if (light < BANDS[b + 1]) return b;
    return NB - 1;
}

struct Worst { double err; size_t k; double sonar; FloorResult res; };
static std::vector<Worst> g_false_stops;   // with --dump: the frames the camera blocked wrongly (last pass)

// one pass over the rides with these settings: scores per light band (and the worst frames)
static void replay(const std::vector<Ride>& rides, std::vector<cv::Mat>& cache,
                   const std::vector<std::vector<FloorObject>>& objects, const FloorCal& cal,
                   const FloorParams& p, Score* bands, std::vector<Worst>* worst = nullptr, bool sonar = false)
{
    size_t k = 0;
    for (const Ride& r : rides) {
        FloorVision fv;
        fv.params = p;
        for (const Frame& fr : r.frames) {
            cv::Mat& img = cache[k++];
            if (img.empty()) continue;
            const Tele* t = tele_at(r, fr.t);
            if (!t) continue;
            // as rc_remote3 does: the sensor sits on the head with the camera, so any pan will do
            bool level = std::abs(t->tilt - 90) <= 1 && t->still >= 300;
            bool ahead = level && std::abs(t->pan - 90) <= 1;
            FloorHints h;
            h.floor_ahead = level && t->dist >= 60;
            if (level && t->dist >= 25 && t->dist <= 250 && cal.ok()) {
                h.floor_below = cal.row_at(t->dist);
                if (sonar) h.sonar_cm = t->dist;
            }
            h.objects = objects[k - 1];
            FloorResult res = fv.analyse(img, cal, h);
            // a false stop: the sensor says 60 cm or more of room, but the camera has something
            // within 35 cm in ROBU's path (15 cm each side), as RCBot3's drive check would see it
            if (level && t->dist >= 60 && res.valid) {
                Score& s = bands[band_of(res.light)];
                s.open++;
                double room = 1e9;
                for (const FloorColumn& c : res.cols) {
                    if (c.range <= 0) continue;
                    double a = c.angle * M_PI / 180;
                    if (std::fabs(c.range * std::sin(a)) < 15) room = std::min(room, c.range * std::cos(a));
                }
                if (room < 35) {
                    s.false_stop++;
                    if (worst) g_false_stops.push_back({room, k - 1, t->dist, res});
                }
            }
            if (!ahead || t->dist < 30 || t->dist > 200 || !res.valid) continue;
            // the camera's nearest obstacle inside the sensor's beam
            double cam = -1;
            for (const FloorColumn& c : res.cols)
                if (c.range > 0 && std::fabs(c.angle) <= BEAM_DEG && (cam < 0 || c.range < cam)) cam = c.range;
            Score& s = bands[band_of(res.light)];
            s.n++;
            if (cam < 0) continue;
            s.found++;
            double e = cam - t->dist;
            s.err.push_back(e);
            if (e < -0.15 * t->dist - 5) s.early++;   // the camera sees something much closer
            if (e > 0.25 * t->dist + 5) s.late++;     // ... misses what the sensor sees
            if (worst) worst->push_back({std::fabs(e), k - 1, t->dist, res});
        }
    }
}

static void report(const char* name, const Score* b)
{
    printf("%s\n", name);
    for (int i = 0; i < NB; i++) {
        const Score& s = b[i];
        if (!s.n && !s.open) continue;
        std::vector<double> e = s.err;
        std::sort(e.begin(), e.end());
        double med = e.empty() ? 0 : e[e.size() / 2];
        std::vector<double> a;
        for (double x : s.err) a.push_back(std::fabs(x));
        std::sort(a.begin(), a.end());
        printf("  light %.2f-%.2f: %4d frames  false stops %3d/%-4d  found %3.0f%%  error median %+5.1f cm  |error| median %4.1f cm  "
               "too close %4.1f%%  missed %4.1f%%  cost %.1f\n", BANDS[i], std::min(1.0, BANDS[i + 1]), s.n,
               s.false_stop, s.open, 100.0 * s.found / s.n, med, a.empty() ? 0 : a[a.size() / 2], 100.0 * s.early / s.n,
               100.0 * s.late / s.n, s.cost());
    }
}

int main(int argc, char** argv)
{
    std::vector<Ride> rides;
    bool search = false;
    std::string dump;
    FloorParams model_params;
    std::string model_path = "floor_model.txt";
    FloorCal cal;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--search")) { search = true; continue; }
        if (!strcmp(argv[i], "--dump") && i + 1 < argc) { dump = argv[++i]; continue; }
        Ride r;
        if (load(argv[i], r)) rides.push_back(std::move(r));
        else fprintf(stderr, "%s: not a ride recording\n", argv[i]);
    }
    FloorCalibrator calib("floor_cam.txt");
    if (rides.empty() || !calib.load(cal)) {
        fprintf(stderr, "usage: floor_tune.exe <ride folder>... [--search]   (needs floor_cam.txt here)\n");
        return 1;
    }
    std::vector<cv::Mat> cache;
    for (const Ride& r : rides)
        for (const Frame& f : r.frames) cache.push_back(cv::imread(f.path));
    // objects in every frame, as rc_remote3's detector finds them (YOLOX, run here once)
    std::vector<std::vector<FloorObject>> objects(cache.size()), objects_voc(cache.size());
    YoloxDetector det;
    if (det.load(YOLOX_MODEL)) {
        int n = 0;
        for (size_t i = 0; i < cache.size(); i++) {
            if (cache[i].empty()) continue;
            for (const Detection& d : det.detect(cache[i], 0.3f, true)) {   // all classes, as rc_remote3
                objects[i].push_back({d.box, d.score, class_name(d)});
                if (d.voc > 0) objects_voc[i].push_back({d.box, d.score, class_name(d)});
                n++;
            }
        }
        printf("object detection (%s, %s): %d objects in %zu frames\n", YOLOX_MODEL, det.backend(), n, cache.size());
    } else {
        printf("object detection: %s not found here\n", YOLOX_MODEL);
    }
    printf("%zu rides, %zu frames; calibration: horizon %.1f, camera %.1f cm up\n", rides.size(), cache.size(),
           cal.horizon, cal.height_cm());

    FloorParams old;
    old.exposure_comp = old.learn_below = old.refine = old.use_objects = old.sonar_check = false;
    old.surfaces = 1;
    Score b0[NB], b1[NB], b2[NB];
    replay(rides, cache, objects, cal, old, b0);
    report("before (colour + steps, floor learnt only with room ahead):", b0);
    FloorParams light = model_params;
    light.use_objects = light.sonar_check = false;
    light.surfaces = 1;
    replay(rides, cache, objects, cal, light, b1);
    report("lighting-aware (exposure, floor learnt below the sensor's distance, reflection-aware foot):", b1);
    FloorParams now = model_params;
    now.sonar_check = false;
    replay(rides, cache, objects, cal, now, b2);
    report("lighting-aware + detected objects (several floor surfaces):", b2);
    Score b3[NB];
    now.sonar_check = true;
    std::vector<Worst> worst;
    replay(rides, cache, objects, cal, now, b3, &worst, true);
    report("... + the ultrasonic sensor checking the edges (camera-vs-sensor errors are partly circular here):", b3);
    {   // the object classes: VOC's 20 only, and all 80 without the class filter
        Score bv[NB], ba[NB];
        replay(rides, cache, objects_voc, cal, now, bv, nullptr, true);
        report("   same, objects of VOC's 20 classes only:", bv);
        FloorParams all = now;
        all.object_ignore.clear();
        replay(rides, cache, objects, cal, all, ba, nullptr, true);
        report("   same, all 80 classes, none ignored:", ba);
    }
    if (!dump.empty()) {   // the worst frames, drawn: magenta the sensor's distance, dots the boundary
        mkdir(dump.c_str(), 0755);
        std::sort(worst.begin(), worst.end(), [](const Worst& a, const Worst& b) { return a.err > b.err; });
        for (size_t i = 0; i < worst.size() && i < 12; i++) {
            const Worst& w = worst[i];
            cv::Mat img = cache[w.k].clone();
            int ey = (int)cal.row_at(w.sonar);
            cv::line(img, {0, ey}, {img.cols - 1, ey}, {255, 0, 255}, 2);
            for (const FloorObject& o : objects[w.k]) cv::rectangle(img, o.box, {90, 210, 40}, 2);
            for (const FloorColumn& c : w.res.cols) {
                if (c.row < 0) continue;
                cv::Scalar col = c.blocked ? cv::Scalar(0, 0, 255) : c.source == 2 ? cv::Scalar(255, 160, 0)
                                 : c.source == 1 ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
                cv::circle(img, {(int)c.x, (int)c.row}, 4, col, -1);
            }
            char t[96];
            snprintf(t, sizeof(t), "sonar %.0f cm  error %.0f cm  light %.2f", w.sonar, w.err, w.res.light);
            cv::putText(img, t, {8, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255, 255, 255}, 2);
            char name[64];
            snprintf(name, sizeof(name), "/worst_%02zu.jpg", i);
            cv::imwrite(dump + name, img);
        }
        printf("worst frames drawn in %s\n", dump.c_str());
        for (size_t i = 0; i < 12 && !g_false_stops.empty(); i++) {   // false stops, spread over the ride
            const Worst& w = g_false_stops[i * g_false_stops.size() / 12];
            if (i && &w == &g_false_stops[(i - 1) * g_false_stops.size() / 12]) break;
            cv::Mat img = cache[w.k].clone();
            int ey = (int)cal.row_at(w.sonar);
            cv::line(img, {0, ey}, {img.cols - 1, ey}, {255, 0, 255}, 2);
            for (const FloorObject& o : objects[w.k]) cv::rectangle(img, o.box, {90, 210, 40}, 2);
            for (const FloorColumn& c : w.res.cols) {
                if (c.row < 0) continue;
                cv::Scalar col = c.verified < 0 ? cv::Scalar(150, 150, 150) : c.blocked ? cv::Scalar(0, 0, 255)
                                 : c.source == 2 ? cv::Scalar(255, 160, 0) : c.verified > 0 ? cv::Scalar(255, 200, 40)
                                 : cv::Scalar(0, 255, 0);
                cv::circle(img, {(int)c.x, (int)c.row}, 4, col, -1);
            }
            char t[96];
            snprintf(t, sizeof(t), "sonar %.0f cm  camera path %.0f cm  light %.2f", w.sonar, w.err, w.res.light);
            cv::putText(img, t, {8, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255, 255, 255}, 2);
            char name[64];
            snprintf(name, sizeof(name), "/false_stop_%02zu.jpg", i);
            cv::imwrite(dump + name, img);
        }
    }
    if (!search) return 0;

    // search: each light band on its own
    std::ofstream out(model_path);
    out << "# floor camera settings per light level, from floor_tune on recorded rides\n"
        << "# light_from light_to floor_q step_q l_weight run refine_up_px edge_min mirror_weight\n";
    for (int b = 0; b < NB; b++) {
        if (!b2[b].n) continue;
        FloorParams best = now;
        double best_cost = b2[b].cost();
        for (double fq : {2.5, 3.0, 3.5, 4.0})
            for (double sq : {2.0, 2.5, 3.0, 3.5})
                for (double lw : {0.3, 0.5, 0.7})
                    for (double up : {0.0, 24.0, 40.0, 60.0})
                        for (double em : {4.0, 6.0, 10.0}) {
                            FloorParams p = now;
                            p.floor_q = fq; p.step_q = sq; p.l_weight = lw; p.refine = up > 0; p.refine_up_px = up;
                            p.edge_min = em;
                            Score s[NB];
                            replay(rides, cache, objects, cal, p, s);
                            if (s[b].n && s[b].cost() < best_cost) { best_cost = s[b].cost(); best = p; }
                        }
        Score s[NB];
        replay(rides, cache, objects, cal, best, s);
        char name[160];
        snprintf(name, sizeof(name), "best for light %.2f-%.2f: floor_q %.1f step_q %.1f l_weight %.1f refine_up %.0f edge_min %.0f",
                 BANDS[b], BANDS[b + 1], best.floor_q, best.step_q, best.l_weight, best.refine ? best.refine_up_px : 0,
                 best.edge_min);
        report(name, s);
        out << BANDS[b] << " " << BANDS[b + 1] << " " << best.floor_q << " " << best.step_q << " " << best.l_weight
            << " " << best.run << " " << (best.refine ? best.refine_up_px : 0) << " " << best.edge_min << " "
            << best.mirror_weight << "\n";
    }
    printf("written %s\n", model_path.c_str());
}
