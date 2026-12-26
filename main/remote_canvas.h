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

static void fill(SDL_Renderer* r, int x, int y, int w, int h, Uint8 cr, Uint8 cg, Uint8 cb) {
    SDL_SetRenderDrawColor(r, cr, cg, cb, 255);
    SDL_Rect rc = {x, y, w, h};
    SDL_RenderFillRect(r, &rc);
}

static void triangle(SDL_Renderer* r, float x1, float y1, float x2, float y2, float x3, float y3,
                     bool on) {
    SDL_Color c = on ? SDL_Color{232, 89, 12, 255} : SDL_Color{206, 212, 218, 255};
    SDL_Vertex v[3] = {{{x1, y1}, c, {0, 0}}, {{x2, y2}, c, {0, 0}}, {{x3, y3}, c, {0, 0}}};
    SDL_RenderGeometry(r, nullptr, v, 3, nullptr, 0);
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

// colours (BGR)
static const cv::Scalar INK(64, 58, 52), FAINT(150, 144, 138), TRACK(232, 228, 224),
    BLUE(214, 126, 28), AMBER(0, 140, 240), RED(48, 48, 214), GREEN(62, 150, 43);
static cv::Scalar with_alpha(const cv::Scalar& c, double a) { return cv::Scalar(c[0], c[1], c[2], a); }

#endif
