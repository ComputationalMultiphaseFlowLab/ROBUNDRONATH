// mickey_colours.h: does a box the Mickey model drew look like the doll by its colours: red shorts in its lower part and
// black above them. They are there from every side; the general COCO model, which must agree on a near doll (VERIFY in
// follow_target.h), calls the doll seen from the side or behind a person, never a teddy bear (ride 20261227_224933: the
// doll itself set aside 1 m away). One box is not proof (a red box on a shelf passes): the follower wants several.
#ifndef MICKEY_COLOURS_H
#define MICKEY_COLOURS_H
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>

static const double SHORTS_RED = 0.12;    // at least this share of the box's lower part red ...
static const double SHORTS_BLACK = 0.20;  // ... and this share of the part above black

static bool mickey_colours(const cv::Mat& frame, cv::Rect box) {
    box &= cv::Rect(0, 0, frame.cols, frame.rows);
    if (box.width < 8 || box.height < 12) return false;
    const int W = 48, H = 64;
    cv::Mat s, hsv;
    cv::resize(frame(box), s, cv::Size(W, H), 0, 0, cv::INTER_AREA);
    cv::cvtColor(s, hsv, cv::COLOR_BGR2HSV);
    int hist[256] = {0}, n = W * H, bright = 255;   // the box's brightness (its 95th percentile): black is relative to it
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) hist[hsv.at<cv::Vec3b>(y, x)[2]]++;
    for (int c = 0; bright > 0 && (c += hist[bright]) < n / 20; bright--) {}
    double black = std::max(40.0, 0.42 * bright);
    int low = 0, up = 0, dark = 0;
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            const cv::Vec3b& p = hsv.at<cv::Vec3b>(y, x);
            bool red = (p[0] <= 9 || p[0] >= 165) && p[1] >= 90 && p[2] >= 35;
            if (red && y >= 35) low++;
            if (red && y < 29) up++;
            if (!red && p[2] < black && y >= 6 && y < 42) dark++;
        }
    double l = low / (29.0 * W), u = up / (29.0 * W), d = dark / (36.0 * W);
    return l >= SHORTS_RED && l > 1.5 * u && d >= SHORTS_BLACK;
}
#endif
