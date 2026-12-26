// remote_canvas.h: drawing for rc_remote3's window: SDL shapes, and text and bars drawn with
// OpenCV into images shown as SDL textures (redrawn only when what they show changes).

#ifndef REMOTE_CANVAS_H
#define REMOTE_CANVAS_H

#include <SDL.h>
#include <unistd.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/freetype.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

static void fill(SDL_Renderer* r, int x, int y, int w, int h, Uint8 cr, Uint8 cg, Uint8 cb) {
    SDL_SetRenderDrawColor(r, cr, cg, cb, 255);
    SDL_Rect rc = {x, y, w, h};
    SDL_RenderFillRect(r, &rc);
}

// ---- drawing text and bars with OpenCV into images shown as SDL textures ----
// Text: FreeType with a real font (Helvetica Neue on macOS, DejaVu Sans on Linux), else
// OpenCV's built-in Hershey font. Images are made at the display's pixel density (2x on a
// Retina screen) and drawn at window size, so text is sharp.
static cv::Ptr<cv::freetype::FreeType2> g_font[2];   // regular, bold
static const double TEXT_SCALE = 1.15;               // all text this much larger than the sizes below

static void load_fonts() {
    struct Face { const char* path; int index; int bold; };
    static const Face faces[] = {
        {"/System/Library/Fonts/HelveticaNeue.ttc", 0, 0},
        {"/System/Library/Fonts/HelveticaNeue.ttc", 1, 1},
        {"/System/Library/Fonts/Helvetica.ttc", 0, 0},
        {"/System/Library/Fonts/Helvetica.ttc", 1, 1},
        {"/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 0, 0},
        {"/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 0, 1},
    };
    for (const Face& f : faces) {
        if (g_font[f.bold] || access(f.path, R_OK) != 0) continue;
        try {
            cv::Ptr<cv::freetype::FreeType2> ft = cv::freetype::createFreeType2();
            ft->loadFontData(f.path, f.index);
            g_font[f.bold] = ft;
        } catch (const cv::Exception&) {
        }
    }
    if (!g_font[0]) g_font[1].reset();
    else if (!g_font[1]) g_font[1] = g_font[0];
    if (!g_font[0]) printf("No TrueType font found: using OpenCV's built-in font\n");
}

// An image in window coordinates, k image pixels per window pixel
// a filled rectangle with rounded corners (pixels), smooth-edged
static void rounded_rect(cv::Mat& m, cv::Rect r, int rad, const cv::Scalar& c) {
    rad = std::max(0, std::min(rad, std::min(r.width, r.height) / 2));
    if (rad == 0) { cv::rectangle(m, r, c, cv::FILLED); return; }
    cv::rectangle(m, cv::Rect(r.x + rad, r.y, r.width - 2 * rad, r.height), c, cv::FILLED);
    cv::rectangle(m, cv::Rect(r.x, r.y + rad, r.width, r.height - 2 * rad), c, cv::FILLED);
    const cv::Point corners[4] = {{r.x + rad, r.y + rad}, {r.x + r.width - rad - 1, r.y + rad},
                                  {r.x + rad, r.y + r.height - rad - 1}, {r.x + r.width - rad - 1, r.y + r.height - rad - 1}};
    for (const cv::Point& q : corners) cv::circle(m, q, rad, c, cv::FILLED, cv::LINE_AA);
}

struct Canvas {
    cv::Mat m;
    double k = 1;
    // bg: BGR, or BGRA for an overlay drawn with its alpha. For a transparent overlay give
    // the text colour with alpha 0, so the edges of the letters blend to that colour.
    void reset(int w, int h, double scale, const cv::Scalar& bg, bool alpha) {
        k = scale;
        m.create(std::max(1, (int)lround(h * k)), std::max(1, (int)lround(w * k)), alpha ? CV_8UC4 : CV_8UC3);
        m.setTo(bg);
    }
    int p(double v) const { return (int)lround(v * k); }
    void rect(double x, double y, double w, double h, const cv::Scalar& c) {
        cv::rectangle(m, cv::Rect(p(x), p(y), std::max(1, p(w)), std::max(1, p(h))), c, cv::FILLED);
    }
    // rounded rectangle (r: corner radius); with an edge colour, a 1 px outline of it
    void rrect(double x, double y, double w, double h, double r, const cv::Scalar& c) {
        rounded_rect(m, cv::Rect(p(x), p(y), std::max(1, p(w)), std::max(1, p(h))), p(r), c);
    }
    void rrect(double x, double y, double w, double h, double r, const cv::Scalar& c, const cv::Scalar& edge) {
        rrect(x, y, w, h, r, edge);
        rrect(x + 1, y + 1, w - 2, h - 2, std::max(0.0, r - 1), c);
    }
    // rounded rectangle shaded left to right from c0 to c1 (its edge smooth)
    void rrect_grad(double x, double y, double w, double h, double r, const cv::Scalar& c0, const cv::Scalar& c1) {
        cv::Rect box(p(x), p(y), std::max(1, p(w)), std::max(1, p(h)));
        box &= cv::Rect(0, 0, m.cols, m.rows);
        if (box.empty()) return;
        cv::Mat mask = cv::Mat::zeros(box.size(), CV_8U);
        rounded_rect(mask, cv::Rect(0, 0, box.width, box.height), p(r), cv::Scalar(255));
        cv::Mat roi = m(box);
        int ch = m.channels();
        for (int i = 0; i < box.height; i++) {
            uchar* px = roi.ptr<uchar>(i);
            const uchar* a = mask.ptr<uchar>(i);
            for (int j = 0; j < box.width; j++, px += ch) {
                if (!a[j]) continue;
                double t = box.width > 1 ? (double)j / (box.width - 1) : 0, al = a[j] / 255.0;
                for (int k2 = 0; k2 < ch; k2++)
                    px[k2] = cv::saturate_cast<uchar>(px[k2] * (1 - al) + (c0[k2] + (c1[k2] - c0[k2]) * t) * al);
            }
        }
    }
    void circle(double x, double y, double r, const cv::Scalar& c) {
        cv::circle(m, cv::Point(p(x), p(y)), std::max(1, p(r)), c, cv::FILLED, cv::LINE_AA);
    }
    void ring(double x, double y, double r, double thick, const cv::Scalar& c) {
        cv::circle(m, cv::Point(p(x), p(y)), std::max(1, p(r)), c, std::max(1, p(thick)), cv::LINE_AA);
    }
    // a filled convex polygon (window coordinates, drawn at a quarter pixel's precision)
    void poly(std::initializer_list<cv::Point2d> pts, const cv::Scalar& c) {
        std::vector<cv::Point> v;
        for (const cv::Point2d& q : pts) v.push_back(cv::Point((int)lround(q.x * k * 4), (int)lround(q.y * k * 4)));
        cv::fillConvexPoly(m, v, c, cv::LINE_AA, 2);
    }
    void line(double x1, double y1, double x2, double y2, const cv::Scalar& c, double thick = 1) {
        cv::line(m, cv::Point(p(x1), p(y1)), cv::Point(p(x2), p(y2)), c, std::max(1, p(thick)), cv::LINE_AA);
    }
    // size: the font's height in window pixels; y: the baseline
    void text(const std::string& s, double x, double y, double size, const cv::Scalar& c, bool bold = false) {
        size *= TEXT_SCALE;
        if (g_font[0])
            g_font[bold]->putText(m, s, cv::Point(p(x), p(y)), std::max(6, p(size)), c, -1, cv::LINE_AA, true);
        else
            cv::putText(m, s, cv::Point(p(x), p(y)), cv::FONT_HERSHEY_SIMPLEX, size * k / 31.0, c,
                        bold ? 2 : 1, cv::LINE_AA);
    }
    double width(const std::string& s, double size, bool bold = false) const {
        size *= TEXT_SCALE;
        int base = 0;
        if (g_font[0]) return g_font[bold]->getTextSize(s, std::max(6, p(size)), -1, &base).width / k;
        return cv::getTextSize(s, cv::FONT_HERSHEY_SIMPLEX, size * k / 31.0, bold ? 2 : 1, &base).width / k;
    }
    void text_right(const std::string& s, double right, double y, double size, const cv::Scalar& c,
                    bool bold = false) {
        text(s, right - width(s, size, bold), y, size, c, bold);
    }
};

// image (BGR or BGRA) into a streaming texture, (re)created at its size; BGRA ones are
// drawn with their alpha (translucent overlays)
static SDL_Texture* to_texture(SDL_Renderer* r, SDL_Texture* tex, const cv::Mat& img) {
    Uint32 fmt = img.channels() == 4 ? SDL_PIXELFORMAT_BGRA32 : SDL_PIXELFORMAT_BGR24;
    int w = 0, h = 0;
    Uint32 f = 0;
    if (tex && (SDL_QueryTexture(tex, &f, nullptr, &w, &h) != 0 || w != img.cols || h != img.rows || f != fmt)) {
        SDL_DestroyTexture(tex);
        tex = nullptr;
    }
    if (!tex) {
        tex = SDL_CreateTexture(r, fmt, SDL_TEXTUREACCESS_STREAMING, img.cols, img.rows);
        if (tex && img.channels() == 4) SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);
    }
    if (tex) SDL_UpdateTexture(tex, nullptr, img.data, (int)img.step);
    return tex;
}

// A texture redrawn only when what it shows (its key) changes: with the video on the
// window redraws 30 times a second, mostly with the same text
struct CachedTexture {
    SDL_Texture* tex = nullptr;
    std::string key;
    Canvas c;
    bool stale(const std::string& k) {
        if (tex && k == key) return false;
        key = k;
        return true;
    }
    void upload(SDL_Renderer* r) { tex = to_texture(r, tex, c.m); }
    void draw(SDL_Renderer* r, int x, int y, int w, int h) const {
        if (!tex) return;
        SDL_Rect dst = {x, y, w, h};
        SDL_RenderCopy(r, tex, nullptr, &dst);
    }
    void destroy() {
        if (tex) SDL_DestroyTexture(tex);
        tex = nullptr;
    }
};

// colours (BGR): a dark theme; BG the window, CARD the panels on it
static const cv::Scalar BG(23, 18, 15), CARD(37, 31, 26), CARD_EDGE(56, 48, 42), WELL(28, 23, 19),
    INK(245, 240, 236), FAINT(165, 152, 142), TRACK(66, 57, 50),
    BLUE(255, 168, 56), AMBER(40, 176, 255), RED(96, 84, 242), GREEN(120, 208, 64),
    PURPLE(236, 96, 170), ORANGE(44, 132, 255), TEAL(196, 190, 40);
// a share t of the way from colour a to colour b
static cv::Scalar mix(const cv::Scalar& a, const cv::Scalar& b, double t) {
    return cv::Scalar(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t, a[3] + (b[3] - a[3]) * t);
}

#endif
