// Floor boundary from ROBU's camera, for obstacle avoidance (runs in rc_remote3, on the
// remote's computer; ROBU only receives the distances).
//
// Idea: ROBU's camera looks ahead (level, or a little down) from a fixed height, so the floor
// fills the lower part of the picture. In each of N_COLUMNS vertical strips the detector walks up from the bottom
// while the pixels look like floor (colour close to a floor model learnt from the bottom of
// the picture, few edges), and stops where something else begins: the foot of an obstacle or
// wall. The lower that point in the picture, the closer the obstacle: the ray through that
// pixel, from a camera at height h looking `pitch` degrees down, meets the floor at
//     forward Z = h (cos p - y sin p) / (y cos p + sin p),  sideways X = -h x / (y cos p + sin p)
// (x, y: the pixel's offsets from the picture's centre over the focal length). For a level
// camera that is Z = K / (row - horizon_row), K = focal length x h.
// Tile grout, small specks and texture are ignored: an obstacle must be a run of several
// non-floor rows, and the image is blurred first.
//
// Calibration (FloorCalibrator): the camera's height and downward angle are learnt by comparing
// the boundary straight ahead with the ultrasonic distance, whenever ROBU stands still with its
// head level and ahead in front of something flat (a wall, a box). The samples are kept in the
// calibration file; when new samples keep missing the fit in the same direction the camera has
// been re-aimed (bumped, the servo trimmed): the old samples are dropped and it learns again.
#ifndef FLOOR_VISION_H
#define FLOOR_VISION_H

#include <opencv2/core.hpp>
#include <cmath>
#include <string>
#include <vector>

struct FloorCal {
    double pitch = 0;     // degrees the camera looks below level, at tilt 90 (+ down)
    double height = 0;    // the camera's height above the floor, cm; 0 = not calibrated
    double f = 692;       // focal length in pixels at 640 wide: measured on ROBU (2026-12-25, an 18 degree
                          // pan moved the picture 225 px), 49.6 degrees across in the 640 x 480 video mode
    int samples = 0;      // the fit's samples
    double rms = 0;       // its rms error, rows
    double horizon = 0;   // derived by set(): image row of the horizon (frame pixels, 480 high)
    double k = 0;         // derived by set(): focal length x height (the level camera's constant)
    bool ok() const { return height > 0; }
    double height_cm() const { return height; }
    void set(double pitch_deg, double height_cm)
    {
        pitch = pitch_deg;
        height = height_cm;
        horizon = 240 - f * std::tan(pitch * M_PI / 180);
        k = f * height;
    }
    // the image row (480 high) where the floor is `d` cm ahead, straight ahead
    double row_at(double d) const
    {
        return 240 + f * std::tan(std::atan(height / d) - pitch * M_PI / 180);
    }
    // the floor point seen at pixel (x, row) of a w x h picture: cm forward and to the left;
    // false at or above the horizon
    bool ground(double x, double row, int w, int h, double& fwd, double& left) const
    {
        double fp = f * w / 640.0, xc = (x - w / 2.0) / fp, yc = (row - h / 2.0) / fp;
        double th = pitch * M_PI / 180, den = yc * std::cos(th) + std::sin(th);
        if (!ok() || den < 1e-3) return false;
        double t = height / den;
        fwd = t * (std::cos(th) - yc * std::sin(th));
        left = -t * xc;
        return fwd > 0;
    }
};

struct FloorColumn {
    double x = 0;          // the strip's centre, frame pixels
    double row = -1;       // where the floor ends (frame pixels); -1: floor to the horizon
    bool blocked = false;  // no floor at the bottom of the picture: something very close
    int source = 0;        // what placed the boundary: 0 floor colour, 1 the foot's edge, 2 a detected object
    double angle = 0;      // degrees from the camera's axis, left positive (needs cal)
    double range = -1;     // cm along the floor to the obstacle; -1: none seen (needs cal)
    int verified = 0;      // the ultrasonic sensor: +1 agrees; -1 hears nothing there, so the boundary is a
                           // flat line on the floor (a carpet's edge, a seam, a reflection): range -1
};

struct FloorResult {
    bool valid = false;               // a floor model exists and enough of the floor is visible
    double light = 0;                 // the picture's overall lightness, 0-1
    std::vector<FloorColumn> cols;
    double ms = 0;                    // analysis time
    int frame_w = 0, frame_h = 0;
};

// the detector's settings (floor_tune picks them per light level from recorded rides)
struct FloorParams {
    double floor_q = 3.0;        // colour distance (in floor standard deviations) still floor
    double step_q = 2.5;         // a colour step (floor standard deviations) that makes an obstacle's foot
    double l_weight = 0.5;       // how much lightness counts against colour (shadows change it most)
    int run = 3;                 // non-floor rows in a row (at 120 high) that make an obstacle
    bool exposure_comp = true;   // scale the floor's lightness with the picture's (automatic exposure)
    bool learn_below = true;     // learn the floor from rows the ultrasonic distance says are floor
    bool refine = true;          // look above the colour boundary for the obstacle's real foot
    double refine_up_px = 40;    // ... this far (frame pixels): reflections on a glossy floor
    double edge_min = 6;         // ... an edge at least this strong (grey levels per pixel)
    double mirror_weight = 1.0;  // ... where the picture mirrors (object above, reflection below) counts more
    bool use_objects = true;     // detected objects' boxes: their bottom edge is where they stand
    double object_score = 0.35;  // ... boxes at least this sure
    double object_tol_px = 6;    // ... a boundary this close to a box's foot agrees with it
    // ... except these classes: from a camera 7.8 cm up they are almost always wrong, and large
    // (a carpet seen as a "bed" that touches the bottom of the picture blocks everything); seen
    // in ROBU's rides with YOLOX-tiny and all 80 COCO classes (2026-12-25)
    std::vector<std::string> object_ignore = {"bed", "refrigerator", "aeroplane", "train", "car", "bus",
                                              "truck", "boat", "tvmonitor", "keyboard"};
    // the ultrasonic sensor checks the boundary. It sits on the head with the camera, so its beam
    // is the middle of the picture wherever the head looks. A boundary in the beam clearly
    // nearer than the sensor's echo is flat on the floor (nothing there to echo): not an obstacle
    bool sonar_check = true;
    double sonar_beam_deg = 15;  // the beam's half width as the camera sees it
    double sonar_tol_cm = 12;    // ... agreeing: within this, or
    double sonar_tol_frac = 0.2; // ... this share of the distance
    double flat_follow_px = 10;  // a flat line goes on sideways while the next strip's boundary is this close
    double near_clear_cm = 40;   // the sensor hears nothing this near: a strip blocked at the very bottom of the
                                 // picture (glare on a glossy floor, the carpet ROBU stands on) needs a detected
                                 // object to count. Anything really there was seen farther off on the way in.
    int surfaces = 3;            // floor surfaces remembered at once (tiles, a carpet, a rug)
};

// an object found by the object detector (rc_remote3's YOLOX): its box in frame pixels
struct FloorObject {
    cv::Rect box;
    float score = 0;
    std::string name;   // its class ("" unknown)
};

// what ROBU's other sensors say about this frame
struct FloorHints {
    bool floor_ahead = false;    // the ultrasonic sensor says there is room ahead (head level, ahead, still)
    double floor_below = -1;     // ... and the row (frame pixels) below which it is certainly floor; -1 unknown
    std::vector<FloorObject> objects;   // detected objects in this frame (or one a moment older)
    double sonar_cm = -1;        // the ultrasonic distance with the head level and still; -1 unknown
};

class FloorVision {
public:
    static const int N_COLUMNS = 32;
    FloorParams params;
    // bgr: a camera frame (any size; 640 x 480 from ROBU). floor_ahead: the ultrasonic sensor
    // says there is room ahead (and the head looks level and ahead), so the bottom middle of
    // the picture is floor: the floor's colour is learnt from it. Until it has been learnt
    // once, the result is not valid.
    FloorResult analyse(const cv::Mat& bgr, const FloorCal& cal, bool floor_ahead);
    FloorResult analyse(const cv::Mat& bgr, const FloorCal& cal, const FloorHints& hints);
    bool has_floor() const { return !surf_.empty(); }
    void forget() { surf_.clear(); }
    int surfaces() const { return (int)surf_.size(); }
private:
    // a floor surface: its colour (Lab, OpenCV's 8-bit scale) and the picture's lightness then
    struct Surface {
        cv::Vec3d mean, sd;
        double light = 128;
        int hits = 0;        // frames it was seen in (used from the second)
        long last = 0;       // the last such frame
    };
    std::vector<Surface> surf_;
    long frame_n_ = 0;
    void learn(const cv::Mat& lab, const cv::Rect& r, double gl);
    void check_with_sonar(FloorResult& res, const FloorCal& cal, const FloorHints& hints) const;
    double refine_foot(const cv::Mat& grey, const cv::Mat& gy, double x, double row, const FloorCal& cal) const;
    double edge_near(const cv::Mat& grey, const cv::Mat& gy, double x, double lo, double hi) const;
};

// Learns FloorCal from (boundary row straight ahead, ultrasonic distance) pairs
class FloorCalibrator {
public:
    explicit FloorCalibrator(const std::string& path) : path_(path) {}
    bool load(FloorCal& cal);                 // from the file, if there is one
    // a sample; returns true when the calibration changed (cal updated and saved)
    bool add(double row, double distance_cm, FloorCal& cal);
    int count() const { return (int)rows_.size(); }
    std::string status(const FloorCal& cal) const;
private:
    std::string path_;
    std::vector<double> rows_, dist_;   // the samples: boundary row, sonar distance (cm)
    std::vector<double> recent_;        // the latest samples' misses of the fit (rows, + lower)
    bool aim_changed_ = false;
    long added_ = 0;
    bool fit(FloorCal& cal) const;
    void save(const FloorCal& cal) const;
};

// the boundary row straight ahead, for calibration: the median over the strips the ultrasonic
// beam sees (+-12 degrees), if they agree (a flat obstacle); -1 if not usable
double floor_row_ahead(const FloorResult& r, const FloorCal& cal);

#endif
