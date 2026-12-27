// turn_match.h: the pictures' side of the turn check (turn_check.h), for rc_remote3.
//
// ORB features of a still picture (gray, the whole frame). Two pictures from one spot (ROBU spun in
// place between them): the scene shifts sideways as the camera turns, so the shift most matched
// features agree on gives the turn (atan(dx / f)). Two pictures with a drive between them: the
// essential matrix of the matched features (RANSAC), its rotation about the camera's up axis; only a
// solution with the camera moving ahead or back counts (a sideways one is a wrong match).
// Offline on the ride of 2026-12-26: matching one pair again agrees to 0.1 degree; across drives the
// solutions agreed with forward motion in 8 of 9, and needed enough texture and light (9 of 59 pairs).
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

static const int TURN_MATCH_FEATURES = 1500;      // ORB features a picture
static const int TURN_MATCH_SHIFT_MIN = 25;       // matches agreeing on one shift (same spot)
static const double TURN_MATCH_SHIFT_PX = 6;      // ... within this of it sideways
static const double TURN_MATCH_SHIFT_DY_PX = 12;  // ... and of the median up-down shift
static const double TURN_MATCH_CLEAR = 2;         // ... and this many times as many as on any other shift
static const double TURN_MATCH_MOTION_CM = 15;    // a drive at least this long: the two views' motion solved
                                                  // (shorter: too little to solve, matched as from one spot)
static const int TURN_MATCH_MOTION_MIN = 60;      // the essential matrix's inliers (across a drive)
static const double TURN_MATCH_AHEAD = 0.8;       // its motion at least this much ahead or back (unit)
static const double TURN_MATCH_RATIO = 0.75;      // the ratio test (across a drive)

struct TurnFeat {
    std::vector<cv::KeyPoint> kp;
    cv::Mat desc;
};

struct TurnMatcher {
    double f = 692, cx = 320, cy = 240;   // the camera (pixels, the frame as received)
    cv::Ptr<cv::ORB> orb = cv::ORB::create(TURN_MATCH_FEATURES);
    cv::BFMatcher cross{cv::NORM_HAMMING, true}, knn{cv::NORM_HAMMING, false};
    int last_n = 0;   // the last match's agreeing features / inliers (for the log)
    int motion_min = TURN_MATCH_MOTION_MIN;

    TurnFeat features(const cv::Mat& bgr) {
        TurnFeat t;
        cv::Mat g;
        if (bgr.channels() == 3) cv::cvtColor(bgr, g, cv::COLOR_BGR2GRAY);
        else g = bgr;
        orb->detectAndCompute(g, cv::noArray(), t.kp, t.desc);
        return t;
    }
    // the camera's turn from a to b (degrees, left +), false without a good match
    bool turn(const TurnFeat& a, const TurnFeat& b, double moved_cm, double& meas) {
        last_n = 0;
        if (a.desc.empty() || b.desc.empty() || a.kp.size() < 30 || b.kp.size() < 30) return false;
        return moved_cm >= TURN_MATCH_MOTION_CM ? motion(a, b, meas) : shift(a, b, meas);
    }
    bool shift(const TurnFeat& a, const TurnFeat& b, double& meas) {
        std::vector<cv::DMatch> m;
        cross.match(a.desc, b.desc, m);
        if ((int)m.size() < TURN_MATCH_SHIFT_MIN) return false;
        std::vector<float> dx(m.size()), dy(m.size());
        for (size_t i = 0; i < m.size(); i++) {
            dx[i] = b.kp[m[i].trainIdx].pt.x - a.kp[m[i].queryIdx].pt.x;
            dy[i] = b.kp[m[i].trainIdx].pt.y - a.kp[m[i].queryIdx].pt.y;
        }
        std::vector<float> s = dy;
        std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
        float mdy = s[s.size() / 2];
        int best = 0;
        float bc = 0;
        size_t step = std::max<size_t>(1, dx.size() / 150);
        for (size_t c = 0; c < dx.size(); c += step) {   // the shift most features agree on
            int n = 0;
            for (size_t i = 0; i < dx.size(); i++)
                if (std::fabs(dx[i] - dx[c]) < TURN_MATCH_SHIFT_PX && std::fabs(dy[i] - mdy) < TURN_MATCH_SHIFT_DY_PX) n++;
            if (n > best) { best = n; bc = dx[c]; }
        }
        if (best < TURN_MATCH_SHIFT_MIN) return false;
        int second = 0;   // another shift, well apart, nearly as agreed on: doors or tiles alike, no answer
        for (size_t c = 0; c < dx.size(); c += step) {
            if (std::fabs(dx[c] - bc) < 3 * TURN_MATCH_SHIFT_PX) continue;
            int n = 0;
            for (size_t i = 0; i < dx.size(); i++)
                if (std::fabs(dx[i] - dx[c]) < TURN_MATCH_SHIFT_PX && std::fabs(dy[i] - mdy) < TURN_MATCH_SHIFT_DY_PX) n++;
            second = std::max(second, n);
        }
        if (second * TURN_MATCH_CLEAR > best) return false;
        std::vector<float> sel;
        for (size_t i = 0; i < dx.size(); i++)
            if (std::fabs(dx[i] - bc) < TURN_MATCH_SHIFT_PX && std::fabs(dy[i] - mdy) < TURN_MATCH_SHIFT_DY_PX) sel.push_back(dx[i]);
        std::nth_element(sel.begin(), sel.begin() + sel.size() / 2, sel.end());
        meas = atan(sel[sel.size() / 2] / f) * 180 / M_PI;
        last_n = best;
        return true;
    }
    bool motion(const TurnFeat& a, const TurnFeat& b, double& meas) {
        std::vector<std::vector<cv::DMatch>> mm;
        knn.knnMatch(a.desc, b.desc, mm, 2);
        std::vector<cv::Point2f> pa, pb;
        for (auto& p : mm)
            if (p.size() == 2 && p[0].distance < TURN_MATCH_RATIO * p[1].distance) {
                pa.push_back(a.kp[p[0].queryIdx].pt);
                pb.push_back(b.kp[p[0].trainIdx].pt);
            }
        if ((int)pa.size() < 30) return false;
        double k[9] = {f, 0, cx, 0, f, cy, 0, 0, 1};
        cv::Mat K(3, 3, CV_64F, k), mask, R, t;
        cv::Mat E;
        try {
            E = cv::findEssentialMat(pa, pb, K, cv::RANSAC, 0.999, 1.0, 1000, mask);
            if (E.rows != 3 || E.cols != 3) return false;
            int n = cv::recoverPose(E, pa, pb, K, R, t, mask);
            if (n < motion_min || std::fabs(t.at<double>(2)) < TURN_MATCH_AHEAD) return false;
            last_n = n;
        } catch (const cv::Exception&) {
            return false;
        }
        meas = atan2(R.at<double>(0, 2), R.at<double>(2, 2)) * 180 / M_PI;
        return true;
    }
};
