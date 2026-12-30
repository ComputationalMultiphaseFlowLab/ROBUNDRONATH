// follow_target.h: "Follow Mickey" for rc_remote3. Keeps the Mickey Mouse doll (YOLOX finds it
// as a COCO "teddy bear") in the middle of the video by turning ROBU's camera servos. Only the
// camera moves: ROBU itself never drives for it.
//
// How it anticipates the doll:
//  * The video is late: a frame shows the head where ROBU reported it about 140 ms before the frame
//    reaches the Mac (measured on ride 20261225_150750: background shift between frames against the
//    reported head angles; 100-180 ms fit), plus the detection. So each sighting is read against
//    where the head pointed when its frame was taken (ROBU's telemetry, every 20 ms, kept here):
//    the doll's direction = that head angle + its offset in the frame.
//  * Its distance comes from its size: 6 in wide, 10 in tall (the box's height only when the frame
//    does not cut it off).
//  * Sightings go into a buffer (the last 2 s) and into Kalman filters, one per pan, tilt and
//    distance: each keeps a position and a speed, a constant-velocity model whose acceleration
//    noise for the angles grows as the doll comes closer (the same hand movement turns a near doll
//    through more degrees).
//  * Every frame the head is sent where the filters say the doll will be by the time the head gets
//    there; the next frame's boxes are matched to where the doll should appear in it (other teddy
//    bears are left alone); a doll lost for a moment (out of the frame's edge, behind a hand) is
//    followed along its predicted path, slowing, for COAST_MS.
//  * ROBU is asked for a quick head (ROBU3's snap) while following: RCBot3 then moves nearly straight
//    to each angle instead of gliding.
//  * No doll in view (not seen yet, or lost): the camera searches by itself, hopping between
//    directions across the room (SEARCH_PANS x SEARCH_TILTS), starting where the doll was last seen.
//    Moving the camera by hand pauses the search for a while.
// Without head telemetry (an older RCBot3) it steps toward the doll and waits for the video instead.
//
// Tuned in simulation (RCBot3's 10 ms loop and glide, 20 ms telemetry, 28 frames a second, box
// jitter, the doll at 60 cm) for video delays of 100-180 ms: with snap a sudden 15 degree move is
// followed in 260-290 ms with at most 2 degrees overshoot, a sweep of +-30 degrees in 3 s with 5-6
// degrees lag on average.
//
// Servo degrees are camera degrees: an 18 degree pan moved ROBU's picture 225 px, about the
// focal length (692 px at 640 wide) says.
#ifndef FOLLOW_TARGET_H
#define FOLLOW_TARGET_H
#define FOLLOW_TARGET_CHASE 1  // chase
#define FOLLOW_TARGET_BODY 1   // body(), carrier(), track_pan(): ROBU's turns taken out, the person carrying the doll

#include "yolox_detector.h"
#include "../motor/head_config.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

// constant-velocity Kalman filter of one coordinate (an angle, or a distance) and its speed
struct Kalman1D {
    double x = 0, v = 0;               // position, speed (per second)
    double P[2][2] = {{0, 0}, {0, 0}};
    void reset(double z, double r, double v_var) {
        x = z; v = 0;
        P[0][0] = r; P[0][1] = P[1][0] = 0; P[1][1] = v_var;
    }
    // dt s ahead; q: acceleration noise (variance, units^2/s^4)
    void predict(double dt, double q) {
        x += v * dt;
        double p00 = P[0][0] + dt * (P[0][1] + P[1][0]) + dt * dt * P[1][1];
        double p01 = P[0][1] + dt * P[1][1], p10 = P[1][0] + dt * P[1][1], p11 = P[1][1];
        double dt2 = dt * dt;
        P[0][0] = p00 + q * dt2 * dt2 / 4;
        P[0][1] = p01 + q * dt2 * dt / 2;
        P[1][0] = p10 + q * dt2 * dt / 2;
        P[1][1] = p11 + q * dt2;
    }
    // a measurement z with variance r; boost: a jump this many standard deviations off makes the
    // filter doubt its position and speed (times boost) first, so it follows a sudden move at once
    void update(double z, double r, double jump_sd = 0, double boost = 1) {
        if (jump_sd > 0 && (z - x) * (z - x) > jump_sd * jump_sd * (P[0][0] + r)) {
            P[0][0] *= boost; P[0][1] *= boost; P[1][0] *= boost; P[1][1] *= boost;
        }
        double s = P[0][0] + r, k0 = P[0][0] / s, k1 = P[1][0] / s, y = z - x;
        x += k0 * y;
        v += k1 * y;
        double p00 = P[0][0], p01 = P[0][1];
        P[0][0] -= k0 * p00; P[0][1] -= k0 * p01;
        P[1][0] -= k1 * p00; P[1][1] -= k1 * p01;
    }
};

struct FollowTarget {
    static constexpr int COCO_CLASS = 77;           // teddy bear: how YOLOX sees the doll
    static constexpr float MIN_SCORE = 0.35f;       // a new doll: a box at least this sure; one where the
    static constexpr float TRACK_SCORE = 0.2f;      // doll should be: this (the detector's own floor applies)
    static constexpr double DOLL_W_CM = 15.2, DOLL_H_CM = 25.4;   // 6 x 10 in
    static constexpr unsigned VIDEO_DELAY_MS = 160; // a detection shows the head as reported this long before
    static constexpr unsigned AIM_AHEAD_MS = 40;    // aim where the doll will be this long from now (the head's move)
    static constexpr double DEADBAND_DEG = 1.0;     // the head this close to the aim: stay still
    static constexpr double GAIN = 0.6;             // share of the way sent each frame
    static constexpr double MAX_STEP_DEG = 25;      // one frame's move at most (a wrong box cannot fling the head)
    static constexpr double MAX_LEAD_DEG = 15;      // how far ahead of the filtered direction it may aim
    static constexpr unsigned COAST_MS = 600;       // unseen: follow the predicted path this long, slowing
    static constexpr double COAST_SLOW_S = 0.3;     // ... its speed falling with this time constant
    static constexpr unsigned LOST_MS = 1500;       // unseen this long: lost (the head holds still)
    // safeguards (ride 20261225_173551: the head ran to pan 0 / tilt 0 and 129, a servo stalled
    // against its stop and the Pi browned out):
    // the head stays this far inside the servos' travel, so a doll out of reach makes it hold
    // still instead of pressing a servo against its end stop
    static constexpr double PAN_SAFE_MIN = LOOK_RIGHT_MIN + HEAD_MARGIN_DEG, PAN_SAFE_MAX = LOOK_LEFT_MAX - HEAD_MARGIN_DEG,
                            TILT_SAFE_MIN = LOOK_UP_MIN + HEAD_MARGIN_DEG;
    // unseen: the head follows the doll's predicted path at most this far from its last sighting
    static constexpr double COAST_MAX_DEG = 20;
    // a stuck camera: ROBU reports the angles it sent, not where the servos are, so the video
    // tells: over STALL_WINDOW_MS the background must shift by at least STALL_SHARE of what the
    // head was told to turn (when that is STALL_MIN_DEG or more), else the camera is not turning
    // (no servo power, a servo stalled): the follower stops, says so, and tries again later
    static constexpr unsigned STALL_WINDOW_MS = 700, STALL_HOLD_MS = 2000;
    static constexpr double STALL_MIN_DEG = 8, STALL_SHARE = 0.3;
    static constexpr double SHIFT_MIN_RESPONSE = 0.15;   // a frame pair's match this weak (blur): not counted
    static constexpr double SHIFT_MIN_TEXTURE = 18;      // a picture this plain (a bare ceiling, grey levels' spread): not counted
    static constexpr int STALL_CONFIRM = 2;              // stuck this many checks running: stop
    static constexpr unsigned BUFFER_MS = 2000;     // sightings kept
    // Kalman noise: a hand moves the doll with about this acceleration; the box's centre wanders
    // about this much; its distance from the size is good to about this share
    static constexpr double HAND_ACCEL_CM_S2 = 150, ANGLE_SD_DEG = 0.5, DIST_SD_SHARE = 0.1;
    // the video's delay is known to about this much: while the head moves, a sighting's direction is
    // that much less sure (the head's speed times it), so a quick head move does not look like the
    // doll moving
    static constexpr double DELAY_SD_S = 0.04;
    // the detector's box wanders with its size: a close doll's box (13 in away it fills the frame)
    // jumps tens of pixels between frames although the doll is still, so a sighting is only as sure
    // as this share of its box; where the frame cuts the box, its middle is not the doll's middle and
    // that side is much less sure (ride 20261225_154810: the old fixed 0.5 degree made the head swing)
    static constexpr double BOX_SD_SHARE = 0.10, CUT_BOX_SD_SHARE = 0.25;
    // a doll this share of its own width off the middle is centred enough (a close one fills the view)
    static constexpr double DEADBAND_SHARE = 0.15;
    // the second, magnified look (see zoom()): for a doll narrower than this; the crop this many
    // times its width, within these shares of the frame; no doll: 3 x 3 overlapping tiles this big
    // (2x: the Mickey model misses a doll held up 3-4 m away, ~40 px, on the whole frame)
    static constexpr double ZOOM_BELOW_PX = 110, ZOOM_SPAN = 5;
    static constexpr double ZOOM_MIN_SHARE = 0.4, ZOOM_MAX_SHARE = 0.6, ZOOM_TILE_SHARE = 0.5;
    // a sighting further from the prediction than this many standard deviations: the doll was moved
    // suddenly; the filter's doubt grows so that it snaps to it instead of easing over
    static constexpr double MANEUVER_SD = 3, MANEUVER_BOOST = 1;   // 1: off (in simulation any boost made the head run away when the delay was off)
    static constexpr double GATE_PX = 120;          // a box this far from where the doll should be is another one...
    static constexpr float JUMP_SCORE = 0.6f;       // ... unless this sure, or seen there twice running (the doll
    static constexpr double CONFIRM_PX = 60;        //     was moved suddenly, or came back): the filters restart there
    // no doll (never seen, or lost after COAST_MS): the camera searches by itself, hopping (quick, with
    // snap) between these directions and holding each long enough for the late video to show it
    // there and the detector to look (a sweep would blur the frames). Pan steps are about 70% of the
    // view (49.6 degrees across), so the views overlap; tilt rows: a doll held up, level, on the
    // floor. It starts where the doll was last seen and always goes on to the nearest unvisited one.
    static constexpr double SEARCH_PANS[5] = {20, 55, 90, 125, 160};
    static constexpr double SEARCH_TILTS[3] = {(double)aim_tilt(-20.5), (double)aim_tilt(4.5), (double)aim_tilt(26.5)};
    static constexpr unsigned SEARCH_DWELL_MS = 800;   // the late video, then ~16 frames: each of the 9 tiles magnified ~2 times
    static constexpr unsigned MANUAL_PAUSE_MS = 3000;   // the camera moved by hand: no search this long
    // fallback, without head telemetry: step most of the way, then wait for frames taken after it
    static constexpr double STEP_GAIN = 0.8, STEP_DEADBAND_DEG = 2.5;
    static constexpr unsigned STEP_SETTLE_MS = 400;

    struct Sighting {
        unsigned t;              // when its frame was taken (this computer's clock, ms)
        double pan, tilt;        // the doll's direction (servo degrees)
        double dist;             // its distance from its size (cm), -1 unknown
        cv::Rect box;            // in its frame's pixels
        float score;
        bool sure;               // counts for Find Mickey's confirming (seen_count): see STRICT_NEAR
    };

    bool on = false;
    // above this height (cm over the floor, from a box's direction and size-distance) a teddy bear is
    // not the doll: something on a wall or a shelf (0: any height; Find Mickey sets it)
    double max_height_cm = 0;
    // The height measured on ROBU (2026-12-29), the pitch from the rides of 2026-12-28 and 29 with it: a floor-standing
    // doll's feet from 0.5 to 3 m, and walls' feet against the sonar (each +-2 degrees). Not from floor_cam.txt: that fit
    // (3.6 cm, 11.5 degrees up) came from wrong boundaries, and put a doll on the floor 1.6 m away 60 cm up
    static constexpr double CAMERA_HEIGHT_CM = 12;
    static constexpr double CAMERA_PITCH_DEG = HEAD_PITCH_DEG;   // above level at tilt 90 (head_config.h)
    // with max_height_cm set (Find Mickey), a far box must also look like the doll: this sure, and
    // taller than wide (a rock on a shelf, magnified, was square at 0.53; a round Mickey plush on a
    // shelf, ride 20261226_151115, 0.93 x). The doll's own boxes are 1.3-1.5 x as tall as wide out to
    // 4.5 m, 2-14% of them under 1.1 (the Mickey model on 7768 of ROBU's frames, 2026-12-26)
    static constexpr double STRICT_FAR_CM = 150, STRICT_MIN_SCORE = 0.6, STRICT_MIN_ASPECT = 1.1;
    static constexpr double HIDDEN_SIDE_ASPECT = 2.1, HIDDEN_END_ASPECT = 1.0;   // see size_distance
    // the Mickey model's box is wider than the doll's body (it takes in the ears and arms): 18 cm
    // at the doll's 25.4 cm height (its boxes' median shape, same frames)
    static constexpr double BOX_W_CM = 18;
    // a far box shaped like the doll but less sure than STRICT_MIN_SCORE (the doll beyond ~3.5 m scores
    // ~0.5) is not followed, but kept as a hint for Find Mickey (last_hint) if at least this sure
    static constexpr double HINT_MIN_SCORE = 0.35;
    // STRICT_NEAR: with max_height_cm set (Find Mickey), a new doll (or a jump to another box) needs
    // STRICT_MIN_SCORE near too, unless the frame cuts the box (the doll right in front), and only such
    // sightings count in seen_count; a doll already followed is still tracked on weaker boxes. A vacuum
    // cleaner (hose loops as ears; ride 20261226_231743) scored 0.32-0.67, median 0.46, 1 m away, and
    // Find Mickey "arrived" at it; the doll's own boxes within 1.5 m: 97% at 0.6 or more (ride 20261226_213920).
    // A box the frame cuts on one side alone counts only when verified (below): narrow slivers of furniture
    // at the frame's edge scored 0.3-0.5 and turned ROBU twice (ride 20261227_102818, 73 s and 86 s)
    // VERIFY: the Mickey model alone is fooled close up (an air purifier's grille scored up to 0.85, a
    // vacuum cleaner, a foot: ride 20261227_102818, two false arrivals). The general COCO model, running on
    // the same frames (general()), sees a teddy bear over the doll: on that ride over the doll's boxes 80 px
    // or taller (within ~1.5 m) in 69-87% of them, over the false ones in none of 66 (far boxes: 0-10%, so
    // far ones are judged as before). A track is verified once one of its boxes is, and stays so; a near
    // box is sure only on a verified track; a track with VERIFY_DOUBT_N near uncut boxes and none verified
    // is doubted: not the doll (Find Mickey sets it aside)
    // ... or once COLOURS_N of its near boxes (surer than COLOURS_MIN_SCORE; each without takes one off) have the doll's
    // colours (mickey_colours.h): from the side and behind the general model says person, never teddy bear
    static constexpr int COLOURS_N = 5;
    static constexpr double COLOURS_MIN_SCORE = 0.45;
    static constexpr double COLOURS_SURE_SCORE = 0.8;   // such a box counts twice (a glimpse of three; false ones with the colours: 0.35 at most)
    static constexpr double VERIFY_NEAR_SHARE = 80.0 / 480;   // a box this share of the frame's height: near
    static constexpr double VERIFY_IOU = 0.3;
    static constexpr unsigned VERIFY_WINDOW_MS = 150;        // the general model's boxes this recent count
    // doubted: VERIFY_DOUBT_N boxes this tall (and uncut), none verified. Ride 20261227_135715: all 5 tracks set
    // aside in the last search were the real doll, at 95-105 px in a dark doorway and in a hand (the general
    // model agrees over 80-120 px boxes only 10-69% of the time even in good light; 120 px up, 69-87%)
    static constexpr double VERIFY_DOUBT_SHARE = 120.0 / 480;
    static constexpr int VERIFY_DOUBT_N = 30;
    // a track starting again (the doll lost a moment, or carried) keeps its verification if it starts within
    // this long and this far (degrees, in the room: ROBU's turns taken out) from where the last verified box was
    static constexpr unsigned VERIFY_KEEP_MS = 10000;
    static constexpr double VERIFY_KEEP_DEG = 25;
    // CARRIER: the doll picked up (it leaves the view or the detector's sight with a person's box over or next to
    // it: ride 20261227_135715 at 2298 s, a person at 0.8-0.9 all along while the doll went up and away in a hand):
    // the head follows that person (their box nearest where they should be, CARRIER_GATE_PX) until the doll shows
    // again, or the person is unseen CARRIER_LOST_MS. Distance from the box's width (CARRIER_W_CM: legs and body)
    static constexpr int PERSON_CLASS = 0;
    static constexpr float PERSON_MIN_SCORE = 0.3f;   // (close up, a hand or legs only: 0.34-0.41, ride 20261227_160612)
    static constexpr unsigned CARRIER_NEAR_MS = 700;   // the doll's last box with a person this recently: picked up
    static constexpr unsigned CARRIER_GONE_MS = 150;   // ... and the doll unseen this long (a missed frame or two: no)
    static constexpr double CARRIER_GATE_PX = 160, CARRIER_W_CM = 45;
    static constexpr unsigned CARRIER_LOST_MS = 2500;
    // CHASE (ride 20261228_000545: Mickey lifted in 0.5 s and out of the side of the picture 0.5 s later, 8 times
    // lost: the person's box seen once or never, the head then straight ahead for seconds). The doll gone at the
    // picture's edge or moving fast is carried off, a person seen or not; its speed is the carrier's to begin with;
    // unseen, the head looks on the side they went to (CHASE_LOOK_DEG, CHASE_DWELL_MS each), and whoever shows there
    // is them (the gate opens CHASE_GATE_PX_S)
    static constexpr double CHASE_FAST_DEG_S = 25, CHASE_MAX_DEG_S = 60, CHASE_GATE_PX_S = 500;
    static constexpr unsigned CHASE_UNSEEN_MS = 300, CHASE_DWELL_MS = 400, CHASE_LOST_MS = 3500;
    unsigned carrier_lost_ms() const { return chase ? CHASE_LOST_MS : CARRIER_LOST_MS; }
    // OWN MOVE (ride 20261228_151530 at 635, 671 and 691 s: Mickey on the floor found with the head turned; the head put
    // straight before ROBU turned to it took it out of the picture, and 0.5 s later ROBU went after a "person"): the
    // camera's own turn having taken the doll's last box out of the picture (less than OWN_SHOWN of it left) is no pick-up
    static constexpr double OWN_SHOWN = 0.7;
    // STILL (the same ride at 637 s: a backpack followed for 23 s; it moved 5 degrees): followed STILL_MS without the
    // doll seen, whole boxes, all within STILL_DEG: a thing, not a person; left alone STILL_KEEP_MS while it is there
    // (6 s let go a person standing still, ride 20261228_091822 at 73 s)
    static constexpr double STILL_DEG = 10, STILL_NEAR_DEG = 12;
    static constexpr unsigned STILL_MS = 9000, STILL_KEEP_MS = 20000;
    static constexpr int STILL_N = 10;
    // THE DOLL ITSELF: from behind the general model calls it a person; such a box this much the doll's own is no carrier
    static constexpr double SELF_IOU = 0.6;
    double chase_from_ = 90;               // their direction (in the room) when last seen
    double carrier_side_ = 0;              // the way they went: + left, - right
    // The head is 3.6 cm over the floor: a standing person never fits the frame. What matters is the doll in their
    // hands (CARRIER_HANDS_CM up) and set down at their feet (CARRIER_FEET_CM, its middle): both in view (far
    // enough), the head aims between them; closer (about 1 m), it looks them up and down, dwelling CARRIER_DWELL_MS
    // at the hands, the middle and the feet so the frames are sharp. Not finding the doll on them is no reason to
    // stop: they may hold it facing away. Only the doll seen again, or the person lost, ends CARRIER
    static constexpr double CARRIER_HANDS_CM = 80, CARRIER_FEET_CM = 12, CARRIER_VIEW_DEG = 30;   // of the 38 deg view
    double carrier_tilt_up = aim_tilt(-45.5);   // the highest look (the camera's axis 45 up)
    static constexpr unsigned CARRIER_DWELL_MS = 450;
    // HANDS FIRST (ride 20261228_203652 at 188, 827 and 912 s: Mickey lifted close by, seen up to 80 degrees above level;
    // the person not seen yet, the head dropped to the floor and saw the sofa): picked up off the floor (over LIFTED_CM), the
    // head stays up at the hands' height for HANDS_FIRST_MS, and on the side they went to while they are not seen
    static constexpr double LIFTED_CM = 40, LIFTED_TILT_UP = aim_tilt(-60.5), LIFTED_NEAR_CM = 70;   // (further off, legs and hands show together)
    static constexpr unsigned HANDS_FIRST_MS = 1350;
    bool hands_first = true;    // (false: as before; the simulator's comparison)
    bool lifted_ = false;
    double lifted_dist_ = 0;    // the doll's distance then

    void toggle(unsigned now) {
        on = !on;
        alive_ = step_alive_ = searching_ = false;
        hint_t_ = 0;
        stalled_until_ = now;
        checked_at_ = 0;
        shifts_.clear();
        prev_grey_.release();
        sightings_.clear();
        general_.clear();
        verified_ = rejected_ = false;
        verified_at_ = 0;
        near_n_ = colours_n_ = 0;
        persons_.clear();
        carrier_ = false;
        still_at_ = 0;
        moved_at_ = now - STEP_SETTLE_MS;   // free to move at once
        manual_at_ = now - MANUAL_PAUSE_MS; // and to search at once
    }

    // true while following: ROBU moves the head quickly (ROBU3's snap)
    bool snap() const { return on; }

    // the camera was moved by hand (stick, keys): the search waits, so as not to fight it
    void manual(unsigned now) { manual_at_ = now; searching_ = false; }

    // ROBU's telemetry: where its head is now (degrees; -1 unknown)
    void head(unsigned now, int pan, int tilt) {
        if (pan < 0 || tilt < 0) return;
        hist_.push_back({now, (double)pan, (double)tilt});
        while (!hist_.empty() && now - hist_.front().t > BUFFER_MS) hist_.pop_front();
    }

    // the general COCO model's boxes on the frame update() gets next (frame pixels; see VERIFY): its
    // teddy bears are kept a little while. When the follower's own boxes are the general model's (no
    // Mickey model), every box is its own verification
    void general(const std::vector<Detection>& found, unsigned now) {
        for (const Detection& d : found) {
            if (d.coco == COCO_CLASS) general_.push_back({now, d.box});
            if (d.coco == PERSON_CLASS && d.score >= PERSON_MIN_SCORE) persons_.push_back({now, d.box});
        }
        while (!general_.empty() && now - general_.front().first > VERIFY_WINDOW_MS) general_.pop_front();
        while (!persons_.empty() && now - persons_.front().first > CARRIER_NEAR_MS) persons_.pop_front();
    }
    // ROBU's heading (degrees, left +; Find Mickey's encoders) as it changes: the doll is tracked in the room, so a
    // turn of ROBU's is not taken for the doll moving, and the head stays on it while ROBU turns. Not given: as before
    // (ROBU taken as still). A jump (Find Mickey restarted) is taken out
    void body(unsigned now, double heading) {
        if (!body_.empty() && std::fabs(heading + body_off_ - body_.back().second) > 45) body_off_ = body_.back().second - heading;
        body_.push_back({now, heading + body_off_});
        while (body_.size() > 2 && now - body_.front().first > BUFFER_MS) body_.pop_front();
    }
    // a person carrying the doll is being followed (CARRIER): their direction now (servo pan, ahead 90) and distance
    bool carrier(unsigned now, double& pan, double& dist) const {
        if (!on || !carrier_ || now - carrier_seen_ > carrier_lost_ms()) return false;
        pan = cp_.x - bw(now);
        dist = cd_.x;
        return true;
    }
    // the doll's box, just seen (the frame's pixels; for the video)
    bool doll_box(unsigned now, cv::Rect& box, float& score) const {
        if (!on || !alive_ || !last_doll_t_ || now - last_doll_t_ > 200 || rejected_ || sightings_.empty()) return false;
        box = last_doll_box_;
        score = sightings_.back().score;
        return true;
    }
    // the person carrying the doll, as last seen (the frame's pixels; for the video: an orange box)
    bool carrier_box(unsigned now, cv::Rect& box) const {
        if (!on || !carrier_ || !carrier_box_t_ || now - carrier_box_t_ > 300) return false;
        box = carrier_box_;
        return true;
    }
    // the doll's direction now (servo pan, ahead 90; predicted, ROBU's turns taken out), while it is tracked
    bool track_pan(unsigned now, double& pan) const {
        if (!on || !alive_ || now - seen_at_ > LOST_MS) return false;
        double dt = later(now - VIDEO_DELAY_MS, t_) ? (now - VIDEO_DELAY_MS - t_) / 1000.0 : 0;
        pan = fp_.x + std::max(-MAX_LEAD_DEG, std::min(MAX_LEAD_DEG, fp_.v * dt)) - bw(now);
        return true;
    }
    // Find Mickey: the track is the doll by the general model too (VERIFY); it is doubted (seen near,
    // never verified); set it aside (its boxes no longer sure, until it is lost or verified)
    bool verified() const { return alive_ && verified_; }
    bool doubted() const { return alive_ && !verified_ && near_n_ >= VERIFY_DOUBT_N; }
    void reject() { rejected_ = true; }
    bool own_move = true;    // see OWN MOVE, THE DOLL ITSELF (false: the simulator's comparison)
    bool still_things = true;   // see STILL
    bool chase = true;       // see CHASE; false: as before it (the simulator's comparison)
    bool verify_on = true;   // false: every box counts as verified (as before VERIFY; the simulator's comparison)
    bool rejected() const { return alive_ && rejected_; }
    int still_count = 0;     // things let go (STILL), for the remote's messages

    // one new frame's detections (frame pixels). Turns pan / tilt toward the doll;
    // pan: larger = ROBU's left, tilt: larger = down. focal640: focal length in pixels at 640
    // wide. Returns true if it moved the head.
    bool update(const std::vector<Detection>& found, int frame_w, int frame_h, double focal640,
                unsigned now, double& pan, double& tilt, double tilt_max) {
        if (!on || frame_w <= 0 || frame_h <= 0) return false;
        f_ = focal640 * frame_w / 640.0;
        if (stalled(now)) return false;   // the camera is not turning: wait, then try again
        double f = focal640 * frame_w / 640.0;
        unsigned tc = now - VIDEO_DELAY_MS;   // when this frame was taken
        double hp, ht;
        if (!head_at(tc, now, hp, ht)) return step_update(found, frame_w, frame_h, f, now, pan, tilt, tilt_max);

        // the filters to this frame's time; a doll unseen for a while slows down meanwhile
        bool fresh = alive_ && now - seen_at_ < LOST_MS;
        if (alive_ && later(tc, t_)) {
            double dt = (tc - t_) / 1000.0, qa = angle_q();
            fp_.predict(dt, qa);
            ft_.predict(dt, qa);
            fd_.predict(dt, HAND_ACCEL_CM_S2 * HAND_ACCEL_CM_S2);
            if (now - seen_at_ > 2 * VIDEO_FRAME_MS) {
                double slow = std::exp(-dt / COAST_SLOW_S);
                fp_.v *= slow; ft_.v *= slow; fd_.v *= slow;
            }
            t_ = tc;
        }

        // the doll in this frame: the teddy bear nearest where it should appear, else the surest
        const Detection* best = nullptr;
        double best_key = 0, xp = 0, yp = 0, gate = 0;
        if (fresh) {
            xp = frame_w / 2.0 + f * std::tan((hp - (fp_.x - bw(tc))) * M_PI / 180);
            yp = frame_h / 2.0 + f * std::tan((ft_.x - ht) * M_PI / 180);
            gate = GATE_PX + 3 * std::sqrt(std::max(fp_.P[0][0], ft_.P[0][0])) * f * M_PI / 180;
        }
        const Detection* far = nullptr;   // the surest teddy bear outside the gate
        for (const Detection& d : found) {
            if (d.coco != COCO_CLASS || d.score < TRACK_SCORE) continue;
            double cx = d.box.x + d.box.width / 2.0, cy = d.box.y + d.box.height / 2.0;
            bool cut = d.box.x <= 2 || d.box.y <= 2 || d.box.x + d.box.width >= frame_w - 2 || d.box.y + d.box.height >= frame_h - 2;
            bool both = cut_both(d.box, frame_w, frame_h);
            float start_min = max_height_cm > 0 && !both && !(cut && verify(d.box, now)) ? (float)STRICT_MIN_SCORE : MIN_SCORE;   // STRICT_NEAR
            if (max_height_cm > 0) {
                double up = 90 + CAMERA_PITCH_DEG - (ht + std::atan((cy - frame_h / 2.0) / f) * 180 / M_PI);   // degrees above level
                double dd = size_distance(d.box, frame_w, frame_h, f);
                if (dd > 0 && up > 0 && CAMERA_HEIGHT_CM + dd * std::tan(std::min(up, 80.0) * M_PI / 180) > max_height_cm &&
                    !carried(d.box, now) && !near_verified(hp - std::atan((cx - frame_w / 2.0) / f) * 180 / M_PI + bw(tc), now))
                    continue;   // (the doll in a person's hands is above the floor: ride 20261227_160612, held up high, dropped)
                bool shaped = d.box.height >= STRICT_MIN_ASPECT * d.box.width;
                if (dd > STRICT_FAR_CM && !cut && (d.score < STRICT_MIN_SCORE || !shaped)) {
                    if (shaped && d.score >= HINT_MIN_SCORE) {   // perhaps the doll, far: a hint
                        hint_t_ = tc ? tc : 1;
                        hint_pan_ = hp - std::atan((cx - frame_w / 2.0) / f) * 180 / M_PI;
                        hint_dist_ = dd;
                    }
                    continue;
                }
            }
            double miss = std::hypot(cx - xp, cy - yp);
            if (!fresh && d.score < start_min) continue;
            if (fresh && miss > gate) {
                if (d.score < start_min) continue;
                if (!far || d.score > far->score) far = &d;
                continue;
            }
            double key = fresh ? -miss : d.score;
            if (!best || key > best_key) { best = &d; best_key = key; }
        }
        bool jumped = false;
        if (!best && far) {   // nothing where expected: the doll moved suddenly, or this is another one
            double cx = far->box.x + far->box.width / 2.0, cy = far->box.y + far->box.height / 2.0;
            bool twice = pending_at_ && now - pending_at_ < 3 * VIDEO_FRAME_MS &&
                         std::hypot(cx - pending_x_, cy - pending_y_) < CONFIRM_PX;
            if (far->score >= JUMP_SCORE || twice) { best = far; jumped = true; pending_at_ = 0; }
            else { pending_x_ = cx; pending_y_ = cy; pending_at_ = now; }
        }

        if (best) {
            double cx = best->box.x + best->box.width / 2.0, cy = best->box.y + best->box.height / 2.0;
            double ap = hp - std::atan((cx - frame_w / 2.0) / f) * 180 / M_PI;   // right of middle: smaller pan
            double at = ht + std::atan((cy - frame_h / 2.0) / f) * 180 / M_PI;   // below middle: larger tilt
            double dist = size_distance(best->box, frame_w, frame_h, f);
            double rp = box_r(best->box.x, best->box.width, frame_w, f),
                   rt = box_r(best->box.y, best->box.height, frame_h, f), ra = rp;
            double hp0, ht0, hp1, ht1;
            if (head_at(tc - 20, now, hp0, ht0) && head_at(tc + 20, now, hp1, ht1)) {   // the head's speed then
                rp += sq((hp1 - hp0) / 0.04 * DELAY_SD_S);
                rt += sq((ht1 - ht0) / 0.04 * DELAY_SD_S);
            }
            bool ver = verify(best->box, now);
            double apw = ap + bw(tc);   // in the room (ROBU's turns taken out)
            if (!fresh || jumped) {   // (again) from here: verified still if near where the last verified box was
                verified_ = verified_at_ && now - verified_at_ < VERIFY_KEEP_MS &&
                            std::fabs(apw - verified_pan_) < VERIFY_KEEP_DEG && std::fabs(at - verified_tilt_) < 2 * VERIFY_KEEP_DEG;
                rejected_ = false;
                near_n_ = colours_n_ = 0;
                track_from_ = tc;
                carrier_ = false;   // the doll again
                fp_.reset(apw, ra, 400);
                ft_.reset(at, rt, 400);
                fd_.reset(dist > 0 ? dist : 80, dist > 0 ? sq(DIST_SD_SHARE * dist) : sq(40), 400);
                t_ = tc;
                alive_ = true;
            } else {
                fp_.update(apw, rp, MANEUVER_SD, MANEUVER_BOOST);
                carrier_ = false;
                ft_.update(at, rt, MANEUVER_SD, MANEUVER_BOOST);
                if (dist > 0) fd_.update(dist, sq(DIST_SD_SHARE * dist));
            }
            seen_at_ = now;
            const cv::Rect& bb = best->box;
            bool bcut = bb.x <= 2 || bb.y <= 2 || bb.x + bb.width >= frame_w - 2 || bb.y + bb.height >= frame_h - 2;
            bool near = bb.height >= VERIFY_NEAR_SHARE * frame_h;
            if (near && best->score >= COLOURS_MIN_SCORE) colours_n_ = best->colours ? colours_n_ + (best->score >= COLOURS_SURE_SCORE ? 2 : 1) : std::max(0, colours_n_ - 1);
            if (colours_n_ >= COLOURS_N && best->colours) ver = true;
            if (ver) {
                if (!verified_ && !rejected_)   // this track's boxes until now were the doll too
                    for (Sighting& o : sightings_)
                        if (!later(track_from_, o.t) && o.score >= STRICT_MIN_SCORE) o.sure = true;
                verified_ = true;
                rejected_ = false;   // it was the doll after all
                verified_at_ = now ? now : 1;
                verified_pan_ = apw;
                verified_tilt_ = at;
            } else if (bb.height >= VERIFY_DOUBT_SHARE * frame_h && !bcut && !verified_) {
                near_n_++;
            }
            last_doll_box_ = bb;
            last_doll_t_ = now;
            last_view_pan_ = hp + bw(tc);
            last_view_tilt_ = ht;
            bool sure = max_height_cm <= 0 ||
                        ((best->score >= STRICT_MIN_SCORE || cut_both(bb, frame_w, frame_h) || (bcut && ver)) &&
                         (!near || verified_) && !rejected_);
            sightings_.push_back({tc, ap, at, dist, best->box, best->score, sure});
            while (!sightings_.empty() && tc - sightings_.front().t > BUFFER_MS) sightings_.pop_front();
        } else if (carrier_update(now, frame_w, frame_h, f, hp, ht, tc)) {   // picked up: after the person
            searching_ = false;
            double aim = cp_.x + std::max(-MAX_LEAD_DEG, std::min(MAX_LEAD_DEG, cp_.v * ((now + AIM_AHEAD_MS - t_c_) / 1000.0))) - bw(now);
            // the tilts (90 level, larger down) that put the hands and the feet in the middle of the view
            auto tilt_for = [&](double h_cm) {
                return 90 - (std::atan((h_cm - CAMERA_HEIGHT_CM) / std::max(30.0, cd_.x)) * 180 / M_PI - CAMERA_PITCH_DEG);
            };
            double th = std::max(carrier_tilt_up, tilt_for(CARRIER_HANDS_CM)), tf = tilt_for(CARRIER_FEET_CM);
            double hands = std::max(LIFTED_TILT_UP, 90 - (std::atan((CARRIER_HANDS_CM - CAMERA_HEIGHT_CM) /
                               std::max(30.0, std::min(cd_.x, lifted_dist_))) * 180 / M_PI - CAMERA_PITCH_DEG));
            double want_t = (th + tf) / 2;
            carrier_close_ = tf - th > CARRIER_VIEW_DEG;
            if (carrier_close_) {   // close: hands, middle, feet, middle
                static const double at[4] = {0, 0.5, 1, 0.5};
                want_t = th + (tf - th) * at[((now - carrier_t0_) / CARRIER_DWELL_MS) % 4];
            }
            if (lifted_ && now - carrier_t0_ < HANDS_FIRST_MS) want_t = hands;
            unsigned gone = now - carrier_seen_;
            if (chase && gone > CHASE_UNSEEN_MS) {   // out of the picture: on the side they went to, then the other
                static const double CHASE_LOOK_DEG[6] = {25, 55, 85, 40, -30, -60};
                double s = carrier_side_ >= 0 ? 1 : -1;
                int i = std::min(5u, (gone - CHASE_UNSEEN_MS) / CHASE_DWELL_MS);
                aim = std::max(15.0, std::min(165.0, chase_from_ - bw(now) + s * CHASE_LOOK_DEG[i]));
                want_t = lifted_ ? std::min((double)aim_tilt(-7.5), hands) : aim_tilt(-7.5);   // legs and hands from 1 m on
                if (std::fabs(aim - pan) < DEADBAND_DEG && std::fabs(want_t - tilt) < DEADBAND_DEG) return false;
                return move(aim, std::min(tilt_max, want_t), now, pan, tilt, tilt_max);
            }
            chase_from_ = cp_.x;
            double ep = aim - pan, et = std::min(tilt_max, want_t) - tilt;
            if (std::fabs(ep) < DEADBAND_DEG) ep = 0;
            if (std::fabs(et) < DEADBAND_DEG) et = 0;
            if (ep == 0 && et == 0) return false;
            return move(pan + clamp_step(GAIN * ep), tilt + clamp_step(GAIN * et), now, pan, tilt, tilt_max);
        } else if (!alive_ || now - seen_at_ > COAST_MS) {
            return search(now, pan, tilt, tilt_max);   // no doll: look for it
        }
        searching_ = false;

        // aim where the filters say the doll will be when the head gets there (seen or not)
        double ahead = (now + AIM_AHEAD_MS - t_) / 1000.0;
        auto lead = [&](double v) { return std::max(-MAX_LEAD_DEG, std::min(MAX_LEAD_DEG, v * ahead)); };
        double aim_p = fp_.x + lead(fp_.v), aim_t = ft_.x + lead(ft_.v);   // (in the room)
        if (!best && !sightings_.empty()) {   // unseen: not too far along the predicted path
            const Sighting& last = sightings_.back();
            double lp = last.pan + bw(last.t);
            aim_p = std::max(lp - COAST_MAX_DEG, std::min(lp + COAST_MAX_DEG, aim_p));
            aim_t = std::max(last.tilt - COAST_MAX_DEG, std::min(last.tilt + COAST_MAX_DEG, aim_t));
        }
        aim_p -= bw(now);   // as the head sees it now
        double ep = aim_p - pan, et = aim_t - tilt;
        double band = DEADBAND_DEG;
        if (fd_.x > 5) band = std::max(band, DEADBAND_SHARE * 2 * std::atan(DOLL_W_CM / 2 / fd_.x) * 180 / M_PI);
        if (std::fabs(ep) < band) ep = 0;
        if (std::fabs(et) < band) et = 0;
        if (ep == 0 && et == 0) return false;
        return move(pan + clamp_step(GAIN * ep), tilt + clamp_step(GAIN * et), now, pan, tilt, tilt_max);
    }

    // each shown frame (taken about VIDEO_DELAY_MS ago), for the stuck-camera check: how far the
    // background moved since the last one (phase correlation on a small grey copy, the doll's box
    // blanked out, since a followed doll stays put while the room moves)
    void frame(const cv::Mat& bgr, unsigned now) {
        if (!on || bgr.empty() || f_ <= 0) return;
        const int W = 160, H = W * bgr.rows / bgr.cols;
        double k = (double)W / bgr.cols;
        cv::Mat small, grey;
        cv::resize(bgr, small, cv::Size(W, H), 0, 0, cv::INTER_AREA);
        cv::cvtColor(small, grey, cv::COLOR_BGR2GRAY);
        grey.convertTo(grey, CV_32F);
        if (!sightings_.empty() && now - seen_at_ < 500) {
            const cv::Rect& b = sightings_.back().box;
            cv::Rect r((int)(b.x * k), (int)(b.y * k), (int)(b.width * k) + 1, (int)(b.height * k) + 1);
            r &= cv::Rect(0, 0, W, H);
            if (r.area() > 0 && r.area() < W * H / 2) grey(r).setTo(cv::mean(grey)[0]);
        }
        unsigned tc = now - VIDEO_DELAY_MS;
        if (!prev_grey_.empty() && prev_grey_.size() == grey.size() && later(tc, prev_t_)) {
            if (hann_.size() != grey.size()) cv::createHanningWindow(hann_, grey.size(), CV_32F);
            double response = 0;
            cv::Point2d d = cv::phaseCorrelate(prev_grey_, grey, hann_, &response);
            cv::Scalar mean, spread;
            cv::meanStdDev(grey, mean, spread);
            double px_deg = 180 / M_PI / (f_ * k);   // small-image pixels -> degrees
            // the room moving right in the picture: the head turned left (larger pan); up: down (larger tilt)
            shifts_.push_back({prev_t_, tc, d.x * px_deg, -d.y * px_deg,
                               response >= SHIFT_MIN_RESPONSE && spread[0] >= SHIFT_MIN_TEXTURE});
            while (!shifts_.empty() && tc - shifts_.front().t1 > 2 * STALL_WINDOW_MS) shifts_.pop_front();
            check_stall(now, tc);
        }
        prev_grey_ = grey;
        prev_t_ = tc;
    }

    // where the detector should take a second, magnified look in the next frame (frame pixels;
    // false: none). A far doll (under ZOOM_BELOW_PX wide) is too small once the whole frame is
    // shrunk to the model's 416 pixels: while it is followed, the crop is around where it should
    // be; while no doll is seen, the crop goes round 3 x 3 overlapping half-frame tiles, one per frame, so
    // each spot gets a magnified look too.
    bool zoom(unsigned now, int frame_w, int frame_h, double focal640, cv::Rect& roi) {
        if (!on || frame_w <= 0 || frame_h <= 0) return false;
        double f = focal640 * frame_w / 640.0, hp, ht;
        unsigned tc = now - VIDEO_DELAY_MS;
        int zw, zh;
        if (alive_ && now - seen_at_ < COAST_MS && head_at(tc, now, hp, ht)) {
            double w = fd_.x > 5 ? f * DOLL_W_CM / fd_.x : 0;
            if (w <= 0 || w >= ZOOM_BELOW_PX) return false;   // near enough: the whole frame does
            double dt = later(tc, t_) ? (tc - t_) / 1000.0 : 0;
            double cx = frame_w / 2.0 + f * std::tan((hp - (fp_.x - bw(tc)) - fp_.v * dt) * M_PI / 180);
            double cy = frame_h / 2.0 + f * std::tan((ft_.x + ft_.v * dt - ht) * M_PI / 180);
            zw = (int)std::max(ZOOM_MIN_SHARE * frame_w, std::min(ZOOM_MAX_SHARE * frame_w, ZOOM_SPAN * w));
            zh = zw * frame_h / frame_w;
            roi = cv::Rect((int)(cx - zw / 2.0), (int)(cy - zh / 2.0), zw, zh);
        } else {
            zw = (int)(ZOOM_TILE_SHARE * frame_w); zh = (int)(ZOOM_TILE_SHARE * frame_h);
            // Find Mickey (max_height_cm set): the doll is on the floor, near the middle row at its
            // scanning tilt; only that row's three tiles, so each is looked at three times as often
            int i = max_height_cm > 0 ? 3 + zoom_i_++ % 3 : zoom_i_++ % 9;
            roi = cv::Rect(i % 3 * (frame_w - zw) / 2, i / 3 * (frame_h - zh) / 2, zw, zh);
        }
        roi.x = std::max(0, std::min(frame_w - zw, roi.x));   // slid inside the frame, size kept
        roi.y = std::max(0, std::min(frame_h - zh, roi.y));
        return true;
    }

    // for drawing over the shown frame (taken about VIDEO_DELAY_MS ago): where the doll should be
    // in it, and the path of the last sightings as seen from the head's angle then (frame pixels)
    bool overlay(unsigned now, int frame_w, int frame_h, double focal640, cv::Point2d& expected,
                 std::vector<cv::Point2d>& path) const {
        path.clear();
        double hp, ht;
        if (!on || !alive_ || now - seen_at_ > LOST_MS || frame_w <= 0) return false;
        unsigned tc = now - VIDEO_DELAY_MS;
        if (!head_at(tc, now, hp, ht)) return false;
        double f = focal640 * frame_w / 640.0, dt = later(tc, t_) ? (tc - t_) / 1000.0 : 0;
        auto px = [&](double p, double t) {
            return cv::Point2d(frame_w / 2.0 + f * std::tan((hp - p) * M_PI / 180),
                               frame_h / 2.0 + f * std::tan((t - ht) * M_PI / 180));
        };
        for (const Sighting& s : sightings_) path.push_back(px(s.pan, s.tilt));
        expected = px(fp_.x - bw(tc) + fp_.v * dt, ft_.x + ft_.v * dt);
        return true;
    }

    // the line over the video
    std::string status(unsigned now, bool camera, bool avoiding) const {
        if (!on) return "";
        if (avoiding) return "follow Mickey: paused (obstacle avoidance)";
        if (later(stalled_until_, now)) {
            char s[96];
            snprintf(s, sizeof(s), "follow Mickey: camera not turning (servo power?), again in %.0f s",
                     (stalled_until_ - now) / 1000.0 + 0.5);
            return s;
        }
        if (!camera) return "follow Mickey: camera off";
        if ((!alive_ || now - seen_at_ > LOST_MS) && step_alive_ && now - step_seen_at_ < LOST_MS)
            return "follow Mickey: following (no head telemetry: in steps)";
        if (searching_ && now - manual_at_ >= MANUAL_PAUSE_MS) {
            char s[96];
            snprintf(s, sizeof(s), "follow Mickey: searching (%zu of %zu)", search_i_, search_.size());
            return s;
        }
        char s[96];
        if (carrier_ && (!alive_ || now - seen_at_ > COAST_MS) && now - carrier_seen_ < carrier_lost_ms()) {
            snprintf(s, sizeof(s), "follow Mickey: following the person carrying it, %.0f cm%s", cd_.x,
                     carrier_close_ ? " (looking them up and down)" : "");
            return s;
        }
        if (!alive_ || now - seen_at_ > LOST_MS) return "follow Mickey: looking for the doll";
        double speed = std::hypot(fp_.v, ft_.v);
        snprintf(s, sizeof(s), "follow Mickey: %s, %.0f cm, %.0f deg/s",
                 now - seen_at_ > 2 * VIDEO_FRAME_MS ? "expecting" : "following", fd_.x, speed);
        return s;
    }

    const std::deque<Sighting>& sightings() const { return sightings_; }   // the last BUFFER_MS
    double distance_cm() const { return alive_ ? fd_.x : -1; }
    // for Find Mickey (main/mickey_seeker.h): seen within ms; how many sightings in the last ms;
    // the doll's direction (servo degrees, as pan / tilt); the last box's share of the frame.
    // seen_count counts only sure sightings (STRICT_NEAR)
    bool seen(unsigned now, unsigned ms) const { return alive_ && now - seen_at_ < ms; }
    int seen_count(unsigned now, unsigned ms) const {
        int n = 0;
        for (auto it = sightings_.rbegin(); it != sightings_.rend() && now - VIDEO_DELAY_MS - it->t < ms; ++it) n += it->sure;
        return n;
    }
    double doll_pan() const { return fp_.x - bw(body_.empty() ? 0 : body_.back().first); }
    double doll_tilt() const { return ft_.x; }
    // the last box: the larger of its width and height shares of the frame; cut: the frame cuts
    // it on both opposite sides (top and bottom, or left and right): the doll overfills the view
    double fill(int frame_w, int frame_h, bool& cut) const {
        cut = false;
        if (sightings_.empty() || frame_w <= 0 || frame_h <= 0) return 0;
        const cv::Rect& b = sightings_.back().box;
        cut = (b.y <= 3 && b.y + b.height >= frame_h - 3) || (b.x <= 3 && b.x + b.width >= frame_w - 3);
        return std::max((double)b.width / frame_w, (double)b.height / frame_h);
    }
    // the last sighting as measured (no filter, no prediction): its frame's time, the doll's direction
    bool last_sighting(unsigned& t, double& pan, double& tilt) const {
        if (sightings_.empty()) return false;
        const Sighting& s = sightings_.back();
        t = s.t; pan = s.pan; tilt = s.tilt;
        return true;
    }
    // Find Mickey: the last far box shaped like the doll but not sure enough to follow (see
    // HINT_MIN_SCORE): its frame's time, direction (servo pan) and distance from its size
    bool last_hint(unsigned& t, double& pan, double& dist) const {
        if (!hint_t_) return false;
        t = hint_t_; pan = hint_pan_; dist = hint_dist_;
        return true;
    }
    unsigned search_passes() const { return search_passes_; }   // whole searches finished
    void restart_search(unsigned now) { searching_ = false; manual_at_ = now - MANUAL_PAUSE_MS; }   // afresh, from the head
    unsigned stalls() const { return stalls_; }   // times the camera was found not turning
    // did the camera turn as commanded? +1: the video showed the last commanded turn (within 2 s),
    // -1: it did not, or the camera is held as stuck, 0: no word (follow off, or the head has not
    // been told to turn far enough to tell). Only frame() feeds it, so only while follow is on.
    int camera_turning(unsigned now) const {
        if (stalled(now)) return -1;
        if (!on || !checked_at_ || now - checked_at_ > 2000) return 0;
        return checked_ok_ ? 1 : -1;
    }

private:
    static constexpr unsigned VIDEO_FRAME_MS = 36;   // 28 frames a second
    // VERIFY: the general model's recent teddy bears; the track's verification, near boxes unverified
    // (uncut), set aside by Find Mickey; where and when the last verified box was
    std::deque<std::pair<unsigned, cv::Rect>> general_;
    bool verified_ = false, rejected_ = false;
    int near_n_ = 0, colours_n_ = 0;
    unsigned track_from_ = 0;   // the track's first box
    unsigned verified_at_ = 0;
    double verified_pan_ = 90, verified_tilt_ = 90;
    bool verify(const cv::Rect& b, unsigned now) const {
        if (!verify_on) return true;
        for (const auto& g : general_) {
            if (now - g.first > VERIFY_WINDOW_MS) continue;
            double i = (double)(b & g.second).area(), u = (double)b.area() + g.second.area() - i;
            if (u > 0 && i / u >= VERIFY_IOU) return true;
        }
        return false;
    }
    static bool cut_both(const cv::Rect& b, int frame_w, int frame_h) {   // as fill(): the doll overfills the view
        return (b.y <= 3 && b.y + b.height >= frame_h - 3) || (b.x <= 3 && b.x + b.width >= frame_w - 3);
    }
    struct HeadAt { unsigned t; double pan, tilt; };
    std::deque<HeadAt> hist_;              // ROBU's reported head angles, the last BUFFER_MS
    std::deque<std::pair<unsigned, double>> body_;   // ROBU's heading (body()), the last BUFFER_MS
    double body_off_ = 0;
    // ROBU's heading at t (0 if never given): the doll's direction in the room = its pan + this
    double bw(unsigned t) const {
        if (body_.empty()) return 0;
        if (!later(t, body_.front().first)) return body_.front().second;
        for (size_t i = body_.size() - 1; i > 0; i--) {
            const auto &a = body_[i - 1], &b = body_[i];
            if (!later(a.first, t)) {
                if (!later(t, b.first) && b.first != a.first)
                    return a.second + (b.second - a.second) * (double)(t - a.first) / (double)(b.first - a.first);
                return b.second;
            }
        }
        return body_.back().second;
    }
    // CARRIER
    std::deque<std::pair<unsigned, cv::Rect>> persons_;   // the general model's persons, the last CARRIER_NEAR_MS
    cv::Rect last_doll_box_;
    unsigned last_doll_t_ = 0;
    bool carrier_ = false;
    Kalman1D cp_, cd_;                     // the carrier's direction (in the room) and distance
    unsigned t_c_ = 0, carrier_seen_ = 0, carrier_t0_ = 0, carrier_box_t_ = 0;
    cv::Rect carrier_box_;                 // the carrier's last box (the frame's pixels)
    bool carrier_close_ = false;   // looking them up and down
    // a direction (in the room) near where the doll was verified lately: the doll still, whatever its height
    bool near_verified(double world_pan, unsigned now) const {
        return verified_at_ && now - verified_at_ < VERIFY_KEEP_MS && std::fabs(world_pan - verified_pan_) < VERIFY_KEEP_DEG;
    }
    // a box that may be the doll carried: a carrier followed, or inside a person's box just now
    bool carried(const cv::Rect& b, unsigned now) const {
        if (carrier_ && now - carrier_seen_ < carrier_lost_ms()) return true;
        for (const auto& q : persons_)
            if (now - q.first < 200 && (q.second & b).area() > 0.5 * b.area()) return true;
        return false;
    }
    double last_view_pan_ = 90, last_view_tilt_ = 90;   // where the camera looked (in the room) at the doll's last box
    // the camera's own turn since then has taken that box (mostly) out of the picture
    bool own_turn(double hp, double ht, unsigned tc, int frame_w, int frame_h, double f) const {
        if (!own_move || std::fabs(fp_.v) > CHASE_FAST_DEG_S) return false;   // (moving fast: it went by itself)
        const cv::Rect& b = last_doll_box_;
        double sx = f * std::tan(std::max(-80.0, std::min(80.0, hp + bw(tc) - last_view_pan_)) * M_PI / 180);   // the camera to the left: things go right
        double sy = f * std::tan(std::max(-80.0, std::min(80.0, last_view_tilt_ - ht)) * M_PI / 180);   // down: things go up
        double w = std::min((double)frame_w, b.x + b.width + sx) - std::max(0.0, b.x + sx);
        double h = std::min((double)frame_h, b.y + b.height + sy) - std::max(0.0, b.y + sy);
        return w < OWN_SHOWN * b.width || h < OWN_SHOWN * b.height;
    }
    // STILL: the followed person's whole boxes since the pick-up (their direction in the room), and the last thing let go
    // (per tilt of the head: looked at from below, a box's middle is up to 30 degrees elsewhere, the backpack of 637 s)
    struct StillBand { double lo = 0, hi = 0; int n = 0, cut = 0, out = 0; unsigned from = 0; };
    StillBand st_[3];
    double still_pan_ = 0;
    unsigned still_at_ = 0;
    // one more box of the followed person: true once it has long stood in one place
    bool still_box(const cv::Rect& r, double hp, double ht, unsigned tc, int frame_w, double f, unsigned now, bool cut) {
        double h0, t0;   // (measured with the camera still only)
        if (!head_at(tc - 100, now, h0, t0) || std::fabs(h0 - hp) > 1.5 || std::fabs(t0 - ht) > 1.5 || std::fabs(bw(tc - 100) - bw(tc)) > 1.5) return false;
        StillBand& b = st_[ht > 84 ? 0 : ht > 68 ? 1 : 2];
        if (cut) { b.cut++; return false; }
        double z = hp - std::atan((r.x + r.width / 2.0 - frame_w / 2.0) / f) * 180 / M_PI + bw(tc);
        if (b.n && std::max(b.hi, z) - std::min(b.lo, z) > STILL_DEG) {
            if (++b.out < 3) return false;   // (a box or two gone wrong)
            if (&b == &st_[0]) st_[1] = st_[2] = StillBand();   // moved, seen level: from here again
            b = StillBand();
        }
        b.out = 0;
        if (!b.n++) { b.lo = b.hi = z; b.from = now; }
        b.lo = std::min(b.lo, z);
        b.hi = std::max(b.hi, z);
        if (b.n < STILL_N || b.cut > b.n || now - b.from < STILL_MS) return false;
        still_pan_ = (b.lo + b.hi) / 2;
        return true;
    }
    bool still_thing(const cv::Rect& r, double hp, unsigned tc, int frame_w, double f, unsigned now) const {
        if (!still_things || !still_at_ || now - still_at_ > STILL_KEEP_MS) return false;
        double a = hp - std::atan((r.x + r.width / 2.0 - frame_w / 2.0) / f) * 180 / M_PI + bw(tc);
        return std::fabs(a - still_pan_) < STILL_NEAR_DEG;
    }
    static double iou(const cv::Rect& a, const cv::Rect& b) {
        double i = (a & b).area(), u = a.area() + b.area() - i;
        return u > 0 ? i / u : 0;
    }
    // the doll unseen: picked up by a person beside it (start), or that person followed on; true while following
    bool carrier_update(unsigned now, int frame_w, int frame_h, double f, double hp, double ht, unsigned tc) {
        if (max_height_cm <= 0) return false;   // Find Mickey only
        auto person_near = [&](const cv::Rect& p, const cv::Rect& d) {   // over or next to the doll's box
            cv::Rect g(d.x - d.width / 2, d.y - d.height / 2, d.width * 2, d.height * 2);
            return (p & g).area() > 0;
        };
        // this frame's persons (general() was given this frame's boxes just now)
        std::vector<cv::Rect> now_p;
        for (const auto& q : persons_) if (q.first == persons_.back().first && now - q.first < 100 && !still_thing(q.second, hp, tc, frame_w, f, now)) now_p.push_back(q.second);
        if (!carrier_) {
            if (!alive_ || !(verified_ || (verified_at_ && now - verified_at_ < VERIFY_KEEP_MS)) || now - seen_at_ < CARRIER_GONE_MS || now - seen_at_ > CARRIER_NEAR_MS) return false;
            const cv::Rect* by = nullptr;
            const cv::Rect& lb = last_doll_box_;
            double from = hp + bw(tc);   // the camera's direction in the room for by's box
            if (own_move) {
                // a person by the doll: in the pictures it was last in, or in this one, by where it would be in it now
                auto other = [&](const cv::Rect& q) { return iou(q, lb) <= SELF_IOU && !still_thing(q, hp, tc, frame_w, f, now); };
                double dp = hp + bw(tc) - last_view_pan_;
                if (std::fabs(dp) < 60) {
                    cv::Rect here = lb + cv::Point((int)std::lround(f * std::tan(dp * M_PI / 180)), 0);
                    if (here.x + here.width > 0 && here.x < frame_w)
                        for (const cv::Rect& q : now_p) if (person_near(q, here) && iou(q, here) <= SELF_IOU) by = &q;
                }
                if (!by)
                    for (const auto& q : persons_)
                        if (q.first + CARRIER_NEAR_MS > last_doll_t_ && !later(q.first, last_doll_t_) && now - q.first < CARRIER_NEAR_MS &&
                            person_near(q.second, lb) && other(q.second)) { by = &q.second; from = last_view_pan_; }
                if (!by && own_turn(hp, ht, tc, frame_w, frame_h, f)) return false;
            } else {
                for (const auto& q : persons_)
                    if (now - q.first < CARRIER_NEAR_MS && person_near(q.second, last_doll_box_)) by = &q.second;
            }
            bool edge = lb.x <= 2 || lb.y <= 2 || lb.x + lb.width >= frame_w - 2;
            if (!by && !(chase && (edge || std::fabs(fp_.v) > CHASE_FAST_DEG_S))) return false;
            if (!by) { by = &lb; if (own_move) from = last_view_pan_; }   // nobody seen with it: from where it was itself
            carrier_ = true;
            carrier_t0_ = now;
            for (StillBand& b : st_) b = StillBand();
            carrier_close_ = false;
            double cx = by->x + by->width / 2.0;
            cp_.reset(from - std::atan((cx - frame_w / 2.0) / f) * 180 / M_PI, sq(3), 400);
            cd_.reset(by == &lb ? std::max(40.0, fd_.x) : std::max(40.0, f * CARRIER_W_CM / std::max(1, by->width)), sq(40), 400);
            double e = 90 - ft_.x + CAMERA_PITCH_DEG;   // the doll above level, last seen
            lifted_dist_ = std::max(30.0, fd_.x);
            lifted_ = hands_first && lifted_dist_ < LIFTED_NEAR_CM && CAMERA_HEIGHT_CM + lifted_dist_ * std::tan(std::max(-80.0, std::min(80.0, e)) * M_PI / 180) > LIFTED_CM;
            carrier_side_ = 0;
            if (chase) {
                cp_.v = std::max(-CHASE_MAX_DEG_S, std::min(CHASE_MAX_DEG_S, fp_.v));
                double off = frame_w / 2.0 - (lb.x + lb.width / 2.0);   // left of the middle: +
                carrier_side_ = std::fabs(fp_.v) > CHASE_FAST_DEG_S ? fp_.v : off;
            }
            t_c_ = tc;
            carrier_seen_ = now;
        }
        if (later(tc, t_c_)) {
            double dt = (tc - t_c_) / 1000.0;
            cp_.predict(dt, sq(60));
            cd_.predict(dt, sq(100));
            t_c_ = tc;
        }
        double xp = frame_w / 2.0 + f * std::tan((hp - (cp_.x - bw(tc))) * M_PI / 180);
        const cv::Rect* best = nullptr;
        double bm = CARRIER_GATE_PX;
        if (chase && now - carrier_seen_ > CHASE_UNSEEN_MS) bm += CHASE_GATE_PX_S * (now - carrier_seen_) / 1000.0;
        for (const cv::Rect& r : now_p) {
            double m = std::fabs(r.x + r.width / 2.0 - xp);
            if (m < bm) { bm = m; best = &r; }
        }
        if (best) {
            // their middle: a box cut by the frame's side, from the side in view and their width at that distance
            double cx = best->x + best->width / 2.0, hw = f * CARRIER_W_CM / 2 / std::max(30.0, cd_.x);
            bool cl = best->x <= 2, cr = best->x + best->width >= frame_w - 2;
            if (cl && !cr && 2 * hw > best->width) cx = best->x + best->width - hw;
            else if (cr && !cl && 2 * hw > best->width) cx = best->x + hw;
            cp_.update(hp - std::atan((cx - frame_w / 2.0) / f) * 180 / M_PI + bw(tc), sq(3));
            bool cut = best->x <= 2 || best->x + best->width >= frame_w - 2;
            if (still_things && still_box(*best, hp, ht, tc, frame_w, f, now, cut)) {   // a thing: let go
                carrier_ = false;
                alive_ = verified_ = false;
                verified_at_ = 0;
                still_at_ = now ? now : 1;
                still_count++;
                return false;
            }
            carrier_box_ = *best;
            carrier_box_t_ = now;
            if (!cut) cd_.update(std::max(30.0, f * CARRIER_W_CM / std::max(1, best->width)), sq(0.25 * cd_.x));
            else cd_.update(std::min(cd_.x, 60.0), sq(30));
            carrier_seen_ = now;
            if (std::fabs(cp_.v) > 10) carrier_side_ = cp_.v;
            else if (cl != cr) carrier_side_ = cl ? 1 : -1;
            // they have the doll: seen again on them (or set down by them) it is the verified doll still
            verified_at_ = now;
            verified_pan_ = cp_.x;
            verified_tilt_ = 88;
        }
        if (now - carrier_seen_ > carrier_lost_ms()) { carrier_ = false; return false; }
        return true;
    }
    std::deque<Sighting> sightings_;
    unsigned hint_t_ = 0;                  // the last hint (last_hint)
    double hint_pan_ = 90, hint_dist_ = -1;
    Kalman1D fp_, ft_, fd_;                // pan, tilt, distance
    bool alive_ = false;                   // the filters hold a doll
    unsigned t_ = 0;                       // the filters' time (a frame's capture time)
    unsigned seen_at_ = 0, moved_at_ = 0;  // last sighting, last move (this computer's clock)
    double step_x_ = 0, step_y_ = 0;       // fallback: where the doll was last seen (frame pixels)
    bool step_alive_ = false;              // ... and since when
    unsigned step_seen_at_ = 0;
    double pending_x_ = 0, pending_y_ = 0; // a doll outside the gate, waiting for a second sighting
    unsigned pending_at_ = 0;
    bool searching_ = false;               // the search: its directions in order, the next one,
    std::vector<std::pair<double, double>> search_;
    size_t search_i_ = 0;
    unsigned search_passes_ = 0;
    unsigned search_moved_at_ = 0, manual_at_ = 0;   // when it last moved; the last move by hand
    unsigned zoom_i_ = 0;                  // the next tile for the magnified look
    double f_ = 0;                         // focal length (frame pixels), from the last update
    struct Shift { unsigned t0, t1; double pan, tilt; bool ok; };   // the head's turn the video shows
    std::deque<Shift> shifts_;
    cv::Mat prev_grey_, hann_;
    unsigned prev_t_ = 0, stalled_until_ = 0;
    unsigned stalls_ = 0;                  // how many times the camera was found stuck
    int stuck_checks_ = 0;                 // stuck readings running, the first one's time
    unsigned stuck_at_ = 0;
    unsigned checked_at_ = 0;              // the last stall check that could tell, and its answer
    bool checked_ok_ = false;

    bool stalled(unsigned now) const { return later(stalled_until_, now); }

    // over the last STALL_WINDOW_MS of frame pairs the video measured well: the head's commanded
    // turn against the turn the background shows
    void check_stall(unsigned now, unsigned tc) {
        if (stalled(now)) return;   // already held as stuck
        double ep = 0, et = 0, mp = 0, mt = 0;
        int n = 0;
        for (const Shift& s : shifts_) {
            if (!s.ok || !later(s.t1, tc - STALL_WINDOW_MS)) continue;
            double p0, t0, p1, t1;
            if (!head_at(s.t0, now, p0, t0) || !head_at(s.t1, now, p1, t1)) continue;
            ep += p1 - p0; et += t1 - t0; mp += s.pan; mt += s.tilt; n++;
        }
        double e2 = ep * ep + et * et;
        if (n < 5 || e2 < STALL_MIN_DEG * STALL_MIN_DEG) return;
        double share = (mp * ep + mt * et) / e2;   // the measured turn along the commanded one
        checked_at_ = now ? now : 1;
        checked_ok_ = share >= STALL_SHARE;
        if (checked_ok_) { stuck_checks_ = 0; return; }
        if (++stuck_checks_ < STALL_CONFIRM || !later(tc, stuck_at_ + STALL_WINDOW_MS / 2)) {
            if (stuck_checks_ == 1) stuck_at_ = tc;   // the first stuck reading: confirm it a little later
            return;
        }
        stuck_checks_ = 0;
        stalled_until_ = now + STALL_HOLD_MS;
        stalls_++;
        alive_ = searching_ = false;   // its directions were worked out with the wrong head angles
        sightings_.clear();
        shifts_.clear();
    }

    static double sq(double a) { return a * a; }
    // a after b, also across the clock's wrap and right after it starts (times are unsigned ms)
    static bool later(unsigned a, unsigned b) { return (int)(a - b) > 0; }
    static double clamp_step(double deg) { return std::max(-MAX_STEP_DEG, std::min(MAX_STEP_DEG, deg)); }

    // the angles' acceleration noise: a hand's acceleration seen from the doll's distance
    double angle_q() const {
        double d = alive_ && fd_.x > 20 ? fd_.x : 80;
        return sq(HAND_ACCEL_CM_S2 / d * 180 / M_PI);
    }

    // a sighting's variance along one side (degrees squared): the box's own wander, more where the
    // frame cuts it (x, size, frame: that side's start, length and the frame's length, pixels)
    static double box_r(int x, int size, int frame, double f) {
        bool cut = x <= 2 || x + size >= frame - 2;
        double px = (cut ? CUT_BOX_SD_SHARE : BOX_SD_SHARE) * size;
        return sq(ANGLE_SD_DEG) + sq(px / f * 180 / M_PI);
    }

    // distance from the doll's size: its width (when the frame does not cut the box at the sides)
    // and height (at the top or bottom), averaged; -1 when the frame cuts both
    // A box much narrower than the doll's boxes (1.3-1.5 x as tall as wide) has a side hidden (behind
    // a pillar: its width says 1.4-1.8 x too far), a much squatter one its top or bottom: then only
    // the side that is whole counts
    static double size_distance(const cv::Rect& b, int w, int h, double f) {
        bool wide_ok = b.x > 2 && b.x + b.width < w - 2 && b.width > 8;
        bool tall_ok = b.y > 2 && b.y + b.height < h - 2 && b.height > 8;
        if (wide_ok && tall_ok) {
            double aspect = (double)b.height / b.width;
            if (aspect > HIDDEN_SIDE_ASPECT) wide_ok = false;
            else if (aspect < HIDDEN_END_ASPECT) tall_ok = false;
        }
        double sum = 0;
        int n = 0;
        if (wide_ok) { sum += f * BOX_W_CM / b.width; n++; }
        if (tall_ok) { sum += f * DOLL_H_CM / b.height; n++; }
        return n ? sum / n : -1;
    }

    bool move(double new_pan, double new_tilt, unsigned now, double& pan, double& tilt, double tilt_max) {
        new_pan = std::min(PAN_SAFE_MAX, std::max(PAN_SAFE_MIN, new_pan));
        new_tilt = std::min(tilt_max, std::max(TILT_SAFE_MIN, new_tilt));
        if (new_pan == pan && new_tilt == tilt) return false;   // at a limit
        pan = new_pan;
        tilt = new_tilt;
        moved_at_ = now;
        return true;
    }

    // no doll: hop to the next search direction once the present one has been looked at
    bool search(unsigned now, double& pan, double& tilt, double tilt_max) {
        if (now - manual_at_ < MANUAL_PAUSE_MS) return false;
        if (!searching_ || search_i_ >= search_.size()) {   // (again) from here
            if (searching_) search_passes_++;
            double sp = pan, st = tilt;
            if (!searching_ && alive_) { sp = fp_.x - bw(now); st = ft_.x; }   // where the doll was going
            plan_search(sp, st, tilt_max);
            searching_ = true;
            search_moved_at_ = now - SEARCH_DWELL_MS;
        }
        if (now - search_moved_at_ < SEARCH_DWELL_MS) return false;
        auto [p, t] = search_[search_i_++];
        search_moved_at_ = now;
        return move(p, t, now, pan, tilt, tilt_max);
    }

    // the search's directions: first where it starts, then always the nearest unvisited one
    void plan_search(double sp, double st, double tilt_max) {
        std::vector<std::pair<double, double>> grid;
        for (double t : SEARCH_TILTS)
            for (double p : SEARCH_PANS) grid.push_back({head_clamp(p, double(PAN_SAFE_MIN), double(PAN_SAFE_MAX)),
                                                         std::min(tilt_max, std::max(double(TILT_SAFE_MIN), t))});
        search_.clear();
        search_i_ = 0;
        double cp = look_pan(sp), ct = std::min(tilt_max, look_tilt(st));
        search_.push_back({cp, ct});
        for (size_t i = 0; i < grid.size(); i++)   // a grid direction where it starts: looked at already
            if (std::hypot(grid[i].first - cp, grid[i].second - ct) < 10) { grid.erase(grid.begin() + i); break; }
        while (!grid.empty()) {
            size_t k = 0;
            for (size_t i = 1; i < grid.size(); i++)
                if (std::hypot(grid[i].first - cp, grid[i].second - ct) <
                    std::hypot(grid[k].first - cp, grid[k].second - ct)) k = i;
            cp = grid[k].first; ct = grid[k].second;
            search_.push_back(grid[k]);
            grid.erase(grid.begin() + k);
        }
    }

    // without head telemetry: step most of the way toward the surest doll, then wait for the video
    bool step_update(const std::vector<Detection>& found, int frame_w, int frame_h, double f, unsigned now,
                     double& pan, double& tilt, double tilt_max) {
        const Detection* best = nullptr;
        double best_key = 0;
        bool near_last = step_alive_ && now - step_seen_at_ < LOST_MS;
        for (const Detection& d : found) {
            if (d.coco != COCO_CLASS || d.score < MIN_SCORE) continue;
            double cx = d.box.x + d.box.width / 2.0, cy = d.box.y + d.box.height / 2.0;
            double key = near_last ? -std::hypot(cx - step_x_, cy - step_y_) : d.score;
            if (!best || key > best_key) { best = &d; best_key = key; }
        }
        if (!best) {
            if (!step_alive_ || now - step_seen_at_ > COAST_MS) return search(now, pan, tilt, tilt_max);
            return false;
        }
        searching_ = false;
        step_x_ = best->box.x + best->box.width / 2.0;
        step_y_ = best->box.y + best->box.height / 2.0;
        step_alive_ = true;   // its own: the Kalman filters start afresh once telemetry comes
        step_seen_at_ = now;
        if (now - moved_at_ < STEP_SETTLE_MS) return false;   // this frame may predate the last step
        double dx = std::atan((step_x_ - frame_w / 2.0) / f) * 180 / M_PI;
        double dy = std::atan((step_y_ - frame_h / 2.0) / f) * 180 / M_PI;
        if (std::fabs(dx) < STEP_DEADBAND_DEG) dx = 0;
        if (std::fabs(dy) < STEP_DEADBAND_DEG) dy = 0;
        if (dx == 0 && dy == 0) return false;
        return move(pan - clamp_step(STEP_GAIN * dx), tilt + clamp_step(STEP_GAIN * dy), now, pan, tilt, tilt_max);
    }

    // the head's angles at time t, from the telemetry (false when it is missing or stale)
    bool head_at(unsigned t, unsigned now, double& pan, double& tilt) const {
        if (hist_.size() < 2 || now - hist_.back().t > 300 || later(hist_.front().t, t)) return false;
        for (size_t i = hist_.size() - 1; i > 0; i--) {
            const HeadAt &a = hist_[i - 1], &b = hist_[i];
            if (!later(a.t, t)) {
                double k = !later(b.t, t) || b.t == a.t ? 1 : double(t - a.t) / (b.t - a.t);
                pan = a.pan + k * (b.pan - a.pan);
                tilt = a.tilt + k * (b.tilt - a.tilt);
                return true;
            }
        }
        return false;
    }
};

#endif
