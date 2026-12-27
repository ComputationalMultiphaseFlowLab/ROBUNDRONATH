// turn_check.h: Find Mickey's turn check from the camera.
//
// ROBU's encoders count a spin only roughly: each spin slips its own few percent (about 5 degrees on a
// 90 degree turn, ride 2026-12-26), and the error adds up spin after spin until the floor map draws what
// ROBU sees in the wrong place. While ROBU stands on one spot, its still pictures are keyframes, each
// with the way the camera looked (ROBU's heading + the head's pan - 90). After a spin, a still picture
// that looks within TURN_CHECK_OVER_DEG of a keyframe from before the spin is matched to it: the scene's
// sideways shift says how far the camera really turned, and the difference from what the encoders say
// corrects ROBU's heading. After a drive the keyframes from before it are matched as well (the caller
// then solves the two views' motion, rotation and the drive's way together): the drive's own turn, its
// coasting and any wheel slip against a wall are corrected the same way.
//
// The matching is the caller's (ORB on the pictures in rc_remote3, the true pose in the simulator), so
// both run this same logic. The ride of 2026-12-26 replayed: 79 of 189 spins checked, the encoders off
// by 4.7 degrees on average (p90 11.5); the same pair matched again agrees to 0.1 degree.
//
// Live on ride 20261227_102818: 15134 tries in 528 still moments (median 12 a moment, one long stop 2235),
// a match in half the moments with a same-spot try but only 4% of those with a keyframe across a drive,
// where the views' motion is solved only with the drive along the view (|t_z| >= 0.8 in turn_match.h):
// tries with the drive 0-20 degrees off the view 1.2% matched (38 applied), 20-40 degrees 2.4% (mostly
// wrong: 5 applied), beyond 40 degrees almost none. So keyframes across a drive are tried only with the
// drive within TURN_CHECK_ALONG_DEG of the view, and on one still pose (ROBU's spot, heading and the
// camera's way) a keyframe that failed twice is not tried again, nor any after TURN_CHECK_POSE_TRIES
// tries or a correction (the same pair agrees again to 0.1 degree: nothing to gain). wants() says
// whether a still picture from a pose would be tried at all (Find Mickey holds still a moment for it)
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

static const double TURN_CHECK_OVER_DEG = 22;      // a keyframe looking within this of the picture: a shared view
static const double TURN_CHECK_SPOT_CM = 5;        // ROBU moved more than this (the encoders): another spot
static const double TURN_CHECK_MOVE_CM = 200;      // keyframes from further away: dropped
static const double TURN_CHECK_SPUN_DEG = 8;       // a keyframe from another heading of ROBU's: a spin between
static const double TURN_CHECK_MAX_ERR_DEG = 25;   // the encoders off by more: a wrong match, not a correction
static const double TURN_CHECK_SURE_DEG = 8;       // off by more: only when a second keyframe's match agrees ...
static const double TURN_CHECK_AGREE_DEG = 3;      // ... this closely
static const int TURN_CHECK_TRIES = 3;             // keyframes matched a picture at most
static const unsigned TURN_CHECK_KEY_MS = 400;     // keyframes at most this often
static const double TURN_CHECK_SAME_DEG = 6;       // a new keyframe only looking another way than the ones kept
static const int TURN_CHECK_KEYS = 24;             // keyframes kept (the newest)
static const unsigned TURN_CHECK_STILL_MS = 300;   // the wheels and the head still this long: a still picture
static const unsigned TURN_CHECK_VIDEO_LAG_MS = 200;   // rc_remote3: a picture comes this long after it is taken
static const double TURN_CHECK_ALONG_CM = 15;      // a keyframe this far away (turn_match.h's TURN_MATCH_MOTION_CM) ...
static const double TURN_CHECK_ALONG_DEG = 30;     // ... only with the drive this close to the view (ahead or back)
static const int TURN_CHECK_KEY_FAILS = 2;         // on one still pose: a keyframe failing this often is not tried again
static const int TURN_CHECK_POSE_TRIES = 8;        // ... nor any after this many tries

template <class Feat> struct TurnCheck {
    struct Key {
        unsigned t;
        double h, psi, pan;   // ROBU's heading then, the camera's (both corrected as far as known), the head's pan
        double x, y;          // ROBU's place then
        Feat f;
    };
    std::vector<Key> keys;
    unsigned last_key = 0;
    int tried = 0, fixed = 0;   // matches tried, corrections made
    double last_err = 0, last_turn = 0, last_moved = 0;
    unsigned last_key_t = 0;   // the keyframe the last correction matched
    // each match, for the ride log: the keyframe's time, the drive since it, the encoders' turn, matched,
    // the pictures' turn, applied, the correction
    std::function<void(unsigned, double, double, bool, double, bool, double)> on_try;

    static double wrap(double a) { return std::remainder(a, 360.0); }
    void reset() { keys.clear(); pose_on_ = false; }

    // would a still picture from this pose be matched to any keyframe? (see the top)
    bool wants(double h, double x, double y, double pan) const {
        double psi = h + pan - 90;
        bool same = same_pose(h, x, y, psi);
        if (same && (pose_fixed_ || pose_tries_ >= TURN_CHECK_POSE_TRIES)) return false;
        for (const Key& k : keys)
            if (usable(k, h, x, y, psi) && !(same && fails(k.t) >= TURN_CHECK_KEY_FAILS)) return true;
        return false;
    }
    // A still picture (the wheels and the head still TURN_CHECK_STILL_MS). h, x, y: ROBU's heading and place
    // (the seeker's, degrees left + and cm); pan the head's. feat() gives the picture's features;
    // match(key_feat, feat, moved_cm, pred, meas) the camera's turn from the keyframe to the picture as the
    // pictures show it (degrees, left +; moved_cm: how far ROBU drove between them; pred what the encoders say, a
    // hint), false without a good match.
    // True when the picture corrects the heading: corr is to be added to it.
    template <class FeatFn, class MatchFn>
    bool still(unsigned now, double h, double x, double y, double pan, FeatFn feat, MatchFn match, double& corr) {
        corr = 0;
        for (size_t i = keys.size(); i-- > 0;)   // too far now to see the same
            if (std::hypot(x - keys[i].x, y - keys[i].y) > TURN_CHECK_MOVE_CM) keys.erase(keys.begin() + i);
        double psi = h + pan - 90;
        bool have = false, ok = false;
        Feat f{};
        // the nearest views, from another spot or from another heading on this one (the same spot and
        // heading has nothing to check); among equals the newest
        // one still pose: its tries so far
        if (!same_pose(h, x, y, psi)) {
            pose_on_ = true;
            px_ = x; py_ = y; ph_ = h; ppsi_ = psi;
            pose_fixed_ = false;
            pose_tries_ = 0;
            fails_.clear();
        }
        std::vector<const Key*> cand;
        if (!pose_fixed_ && pose_tries_ < TURN_CHECK_POSE_TRIES)
            for (const Key& k : keys)
                if (usable(k, h, x, y, psi) && fails(k.t) < TURN_CHECK_KEY_FAILS) cand.push_back(&k);
        std::stable_sort(cand.begin(), cand.end(), [&](const Key* a, const Key* b) {
            double da = std::fabs(wrap(psi - a->psi)), db = std::fabs(wrap(psi - b->psi));
            return da < db || (da == db && a->t > b->t);
        });
        // the nearest keyframe's match corrects up to TURN_CHECK_SURE_DEG; a bigger error only when
        // another keyframe's match agrees (a wrong match on doors or tiles alike would not, a real slip does)
        double first = 0;
        const Key* fk = nullptr;
        int tries = 0;
        for (const Key* k : cand) {
            if (tries >= TURN_CHECK_TRIES) break;
            if (!have) {
                f = feat();
                have = true;
            }
            tries++;
            tried++;
            pose_tries_++;
            double pred = wrap(psi - k->psi), meas = 0;
            double moved = std::hypot(x - k->x, y - k->y);
            bool matched = match(k->f, f, moved, pred, meas);
            auto told = [&](bool applied) {
                if (!applied && !(matched && fk == k)) fail(k->t);   // (a first match waiting for its second: not failed)
                if (on_try) on_try(k->t, moved, pred, matched, meas, applied, applied ? corr : 0);
            };
            if (!matched) { told(false); continue; }
            double err = pred - meas;   // the encoders' turn less the camera's
            if (std::fabs(err) > TURN_CHECK_MAX_ERR_DEG) { told(false); continue; }
            if (!fk && std::fabs(err) > TURN_CHECK_SURE_DEG) {   // to be confirmed
                fk = k;
                first = err;
                told(false);
                continue;
            }
            if (fk && std::fabs(err - first) > TURN_CHECK_AGREE_DEG) { told(false); continue; }
            if (fk) err = (err + first) / 2;
            corr = -err;
            last_err = err;
            last_turn = wrap(h - k->h);
            last_moved = moved;
            last_key_t = k->t;
            fixed++;
            ok = true;
            for (Key& q : keys)   // the keyframes from here and this heading were off the same
                if (std::hypot(x - q.x, y - q.y) <= TURN_CHECK_SPOT_CM && std::fabs(wrap(q.h - h)) <= TURN_CHECK_SPUN_DEG) {
                    q.h += corr;
                    q.psi += corr;
                }
            psi += corr;
            h += corr;
            ph_ += corr;
            ppsi_ += corr;
            pose_fixed_ = true;
            told(true);
            break;
        }
        // a keyframe: not too often, and only looking another way (or from another heading) than those kept
        if (!last_key || now - last_key >= TURN_CHECK_KEY_MS) {
            bool fresh = true;
            for (const Key& k : keys)
                if (std::fabs(wrap(psi - k.psi)) <= TURN_CHECK_SAME_DEG && std::fabs(wrap(k.h - h)) <= TURN_CHECK_SPUN_DEG &&
                    std::hypot(x - k.x, y - k.y) <= TURN_CHECK_SPOT_CM)
                    fresh = false;
            if (fresh) {
                if (!have) f = feat();
                keys.push_back({now, h, psi, pan, x, y, f});
                if ((int)keys.size() > TURN_CHECK_KEYS) keys.erase(keys.begin());
                last_key = now ? now : 1;
            }
        }
        return ok;
    }

private:
    bool pose_on_ = false, pose_fixed_ = false;   // the present still pose: where, its tries, its failed keyframes
    double px_ = 0, py_ = 0, ph_ = 0, ppsi_ = 0;
    int pose_tries_ = 0;
    std::vector<std::pair<unsigned, int>> fails_;
    bool same_pose(double h, double x, double y, double psi) const {
        return pose_on_ && std::hypot(x - px_, y - py_) <= TURN_CHECK_SPOT_CM && std::fabs(wrap(h - ph_)) <= TURN_CHECK_SPUN_DEG &&
               std::fabs(wrap(psi - ppsi_)) <= TURN_CHECK_SAME_DEG;
    }
    int fails(unsigned t) const {
        for (const auto& f : fails_) if (f.first == t) return f.second;
        return 0;
    }
    void fail(unsigned t) {
        for (auto& f : fails_) if (f.first == t) { f.second++; return; }
        fails_.push_back({t, 1});
    }
    // a keyframe that can check a picture from here: a shared view, from another spot or another heading
    // on this one (the same spot and heading has nothing to check); across a drive only along the view
    bool usable(const Key& k, double h, double x, double y, double psi) const {
        double moved = std::hypot(x - k.x, y - k.y);
        if (moved <= TURN_CHECK_SPOT_CM && std::fabs(wrap(k.h - h)) <= TURN_CHECK_SPUN_DEG) return false;
        if (std::fabs(wrap(psi - k.psi)) >= TURN_CHECK_OVER_DEG) return false;
        if (moved >= TURN_CHECK_ALONG_CM) {
            double d = std::atan2(y - k.y, x - k.x) * 180 / M_PI, off = std::fabs(wrap(d - psi));
            if (std::min(off, 180 - off) > TURN_CHECK_ALONG_DEG) return false;
        }
        return true;
    }
};
