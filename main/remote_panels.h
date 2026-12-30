// remote_panels.h: what rc_remote3 draws: the telemetry band over the video, the control panel's
// labels, the wheel speed bars, the system panel and the help screen.

#ifndef REMOTE_PANELS_H
#define REMOTE_PANELS_H

#include "remote_config.h"
#include "../motor/head_config.h"
#include "remote_canvas.h"
#include "../telemetry/robu_status.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

static std::string loss_text(unsigned got, unsigned expected) {
    if (!expected) return "--";
    char t[16];
    snprintf(t, sizeof(t), "%.0f %%", 100.0 * (expected - std::min(got, expected)) / expected);
    return t;
}
static std::string rate_text(double kbps) {
    char t[32];
    if (kbps >= 1000) snprintf(t, sizeof(t), "%.1f Mbit/s", kbps / 1000);
    else snprintf(t, sizeof(t), "%.0f kbit/s", kbps);
    return t;
}

// Telemetry over the bottom of the video: a translucent band (BGRA) with ROBU's direction,
// each wheel's PWM, the obstacle distance and both wheels' speeds
static void draw_hud(Canvas& c, int w, bool link, int dir, int pwm_l, int pwm_r, double dist,
                     double wl, double wr, double scale, int stalled) {
    const cv::Scalar white(255, 255, 255, 255), dim(205, 205, 205, 255);
    c.m.setTo(cv::Scalar(20, 18, 16, 150));
    if (!link) {
        c.text("No telemetry from ROBU", 16, 26, 16, cv::Scalar(110, 110, 255, 255), true);
        return;
    }
    const char* name = DIR_NAME[(dir >= 0 && dir <= 4) ? dir : 0];
    c.text(name, 16, 26, 17, dir ? cv::Scalar(40, 160, 255, 255) : white, true);
    double px = std::max(150.0, 30 + c.width("BACKWARD", 17, true));
    if (stalled) {   // powered but the encoder sees no movement: in place of the PWM
        std::string st = stalled == 3 ? "BOTH WHEELS STALLED" : stalled == 1 ? "LEFT WHEEL STALLED" : "RIGHT WHEEL STALLED";
        c.text(st, px, 26, 15, cv::Scalar(90, 90, 255, 255), true);
    } else {
        c.text("PWM", px, 26, 13, dim);
        c.text("L " + std::to_string(pwm_l) + "    R " + std::to_string(pwm_r), px + c.width("PWM", 13) + 10, 26, 15, white);
    }
    bool near = dist >= 0 && dist < 25;
    std::string ob = dist < 0 ? "none" : std::to_string((int)lround(dist)) + " cm";
    double right = w - 16;
    c.text_right(ob, right, 26, 17, near ? cv::Scalar(90, 90, 255, 255) : white, true);
    c.text_right("obstacle", right - c.width(ob, 17, true) - 8, 26, 13, dim);

    double v[2] = {wl, wr};
    const char* side[2] = {"left wheel", "right wheel"};
    double half = (w - 32) / 2.0;
    for (int i = 0; i < 2; i++) {
        double x = 16 + i * half, y = 40, bar_x = x + 78, bar_w = half - 78 - 56;
        c.text(side[i], x, y + 11, 12, dim);
        c.rect(bar_x, y + 1, bar_w, 10, cv::Scalar(255, 255, 255, 50));
        if (v[i] > 0)
            c.rect(bar_x, y + 1, std::max(2.0, std::min(bar_w, v[i] / scale * bar_w)), 10,
                   cv::Scalar(240, 165, 50, 235));
        char t[16];
        snprintf(t, sizeof(t), v[i] >= 0 ? "%.1f" : "--", v[i]);
        c.text(t, bar_x + bar_w + 8, y + 11, 14, white);
    }
}

// each gamepad mode, for its chip on the panel: 0 off, 1 asked for (starting), 2 on
struct PanelModes { int follow = 0, find = 0, floor = 0, avoid = 0; };

// what the control panel shows
struct PanelState {
    std::string speed_text, balance_text, obstacle_text;
    int speed = 500, drive_speed = 0, balance = 0, pan = 90, tilt = 90;
    int dir = 0;            // the direction shown: what the controls ask for, or what ROBU does on its own
    int cam = 0;            // the camera: 0 off, 1 streaming, 2 not running on ROBU, 3 asked for (no link)
    int mode = 0;           // who drives: 0 remote control, 1/2 obstacle avoidance starting/on, 3/4 Find Mickey
    bool stick = false;     // the stick drives (drive_speed of speed)
    bool gamepad = false, link = false;
    bool self = false;      // ROBU drives itself (obstacle avoidance on ROBU)
    double dist = -1;       // obstacle, cm (-1 none)
    PanelModes pm;
    std::string voice;      // voice control: what it heard last; empty: off
};

// a dark pill with a coloured dot and a label; returns its width
static double status_pill(Canvas& c, double x, double y, const char* label, const cv::Scalar& dot) {
    double w = 26 + c.width(label, 10, true);
    c.rrect(x, y, w, 22, 11, CARD, CARD_EDGE);
    c.circle(x + 12, y + 11, 3.5, dot);
    c.text(label, x + 20, y + 15, 10, INK, true);
    return w;
}

// a rounded bar: track, then a share frac of it filled
static void pill_bar(Canvas& c, double x, double y, double w, double h, double frac, const cv::Scalar& col) {
    c.rrect(x, y, w, h, h / 2, TRACK);
    frac = std::max(0.0, std::min(1.0, frac));
    if (frac > 0) c.rrect_grad(x, y, std::max(h, w * frac), h, h / 2, mix(col, BG, 0.35), col);
}

// The control panel (BGR, PANEL_W x WHEELS_Y): status, who drives, the four modes, the drive pad
// and the telemetry; the Help button at HELP_BTN_*
static void draw_panel(Canvas& c, const PanelState& s) {
    const cv::Scalar white(255, 255, 255);
    c.m.setTo(BG);
    // header: name, link, gamepad, Help
    c.text("ROBU", 18, 31, 19, INK, true);
    double x = 26 + c.width("ROBU", 19, true);
    x += status_pill(c, x, 13, s.link ? "LINKED" : "NO LINK", s.link ? GREEN : RED) + 6;
    status_pill(c, x, 13, s.gamepad ? "GAMEPAD" : "NO GAMEPAD", s.gamepad ? BLUE : FAINT);
    c.rrect_grad(HELP_BTN_X, HELP_BTN_Y, HELP_BTN_W, HELP_BTN_H, HELP_BTN_H / 2.0, mix(BLUE, BG, 0.25), BLUE);
    c.text("Help", HELP_BTN_X + (HELP_BTN_W - c.width("Help", 12, true)) / 2, HELP_BTN_Y + 16, 12, white, true);

    // who drives: a wide badge
    static const char* mode_text[5] = {"REMOTE CONTROL", "STARTING AVOIDANCE...", "OBSTACLE AVOIDANCE",
                                       "STARTING FIND MICKEY...", "FINDING MICKEY"};
    int mode = s.mode < 0 || s.mode > 4 ? 0 : s.mode;
    const cv::Scalar mode_col[5] = {BLUE, mix(PURPLE, CARD, 0.5), PURPLE, mix(ORANGE, CARD, 0.5), ORANGE};
    const double bx = 16, by = 46, bw = PANEL_W - 32, bh = 32;
    c.rrect_grad(bx, by, bw, bh, 11, mode_col[mode], mix(mode_col[mode], BG, 0.55));
    c.circle(bx + 18, by + bh / 2, 4, white);
    c.text(mode_text[mode], bx + 32, by + 21, 13, white, true);
    if (s.voice.empty()) c.text_right("MODE", bx + bw - 14, by + 20, 9, mix(white, mode_col[mode], 0.35), true);
    else {   // the end of what was heard, as much as fits
        std::string v = s.voice;
        double room = bw - 14 - 32 - c.width(mode_text[mode], 13, true) - 20;
        while (!v.empty() && c.width(v, 12) > room) {
            do v.erase(0, 1); while (!v.empty() && ((unsigned char)v[0] & 0xC0) == 0x80);
        }
        c.text_right(v, bx + bw - 14, by + 21, 12, white);
    }

    // the four modes, each with its gamepad button as a key cap: lit while on, dim while starting
    struct Chip { const char* button; const char* name; int state; cv::Scalar col; };
    const Chip chips[4] = {{"LB", "Follow Mickey", s.pm.follow, TEAL},
                           {"LT", "Find Mickey", s.pm.find, ORANGE},
                           {"RB", "Floor camera", s.pm.floor, GREEN},
                           {"RT", "Avoid obstacles", s.pm.avoid, PURPLE}};
    const double gap = 6, cx0 = 16, cy = 86, ch = 30, cw = (PANEL_W - 2 * cx0 - 3 * gap) / 4;
    double size = 10.5;   // one size for all, the largest that fits each chip
    for (const Chip& k : chips)
        while (size > 8 && 30 + c.width(k.name, size) > cw - 8) size -= 0.5;
    for (int i = 0; i < 4; i++) {
        const Chip& k = chips[i];
        double cx = cx0 + i * (cw + gap);
        bool lit = k.state > 0;
        if (k.state == 2) c.rrect_grad(cx, cy, cw, ch, 9, k.col, mix(k.col, BG, 0.45));
        else if (k.state == 1) c.rrect(cx, cy, cw, ch, 9, mix(k.col, CARD, 0.6), mix(k.col, CARD, 0.3));
        else c.rrect(cx, cy, cw, ch, 9, CARD, CARD_EDGE);
        double tw = 26 + c.width(k.name, size), tx = cx + (cw - tw) / 2;
        c.rrect(tx, cy + 7, 22, 16, 5, lit ? mix(k.col, white, 0.3) : TRACK);   // the key cap
        c.text(k.button, tx + 11 - c.width(k.button, 8.5, true) / 2, cy + 19, 8.5, lit ? mix(k.col, BG, 0.6) : FAINT, true);
        c.text(k.name, tx + 26, cy + 20, size, lit ? white : FAINT, k.state == 2);
    }

    // drive card: the pad (orange: the direction), its centre the link (green, red none, purple ROBU itself)
    const double top = 126, bot = WHEELS_Y - 10;
    c.rrect(16, top, 176, bot - top, 12, CARD, CARD_EDGE);
    c.text("DRIVE", 30, top + 20, 9.5, FAINT, true);
    const char* dn = DIR_NAME[s.dir >= 0 && s.dir <= 4 ? s.dir : 0];
    c.text_right(s.self ? (std::string("AUTO ") + dn) : dn, 178, top + 20, 9.5, s.dir ? ORANGE : FAINT, true);
    double px = 104, py = (top + 28 + bot) / 2 + 2, R = std::min(68.0, (bot - top - 40) / 2);
    c.circle(px, py, R, WELL);
    c.ring(px, py, R, 1, CARD_EDGE);
    auto arrow = [&](int d, double ang) {   // ang: the direction it points (radians, 0 = right, y down)
        double ca = std::cos(ang), sa = std::sin(ang), r0 = R * 0.42, r1 = R * 0.86, hw = R * 0.32;
        bool on = s.dir == d;
        cv::Scalar col = on ? ORANGE : TRACK;
        c.poly({{px + ca * r1, py + sa * r1}, {px + ca * r0 - sa * hw, py + sa * r0 + ca * hw},
                {px + ca * r0 + sa * hw, py + sa * r0 - ca * hw}}, col);
    };
    arrow(1, -M_PI / 2);
    arrow(4, M_PI / 2);
    arrow(2, M_PI);
    arrow(3, 0);
    cv::Scalar lc = !s.link ? RED : s.self ? PURPLE : GREEN;
    c.circle(px, py, R * 0.24, mix(lc, WELL, 0.75));
    c.ring(px, py, R * 0.24, 2.5, lc);
    c.circle(px, py, R * 0.09, lc);

    // telemetry card
    const double tx0 = 202, tw = PANEL_W - 16 - tx0, lx = tx0 + 14, rx = tx0 + tw - 14, bwid = rx - lx;
    c.rrect(tx0, top, tw, bot - top, 12, CARD, CARD_EDGE);
    auto label = [&](double y, const char* name, const std::string& value) {
        c.text(name, lx, y, 10.5, FAINT);
        c.text_right(value, rx, y, 12, INK, true);
    };
    double y = top + 22;
    label(y, "Speed", s.speed_text);
    double sf = (s.speed - SPEED_MIN) / (double)(SPEED_MAX - SPEED_MIN);
    if (s.stick) {   // the set speed dim, the stick's over it
        pill_bar(c, lx, y + 7, bwid, 7, sf, mix(BLUE, TRACK, 0.6));
        double df = (std::min(s.drive_speed, SPEED_MAX) - SPEED_MIN) / (double)(SPEED_MAX - SPEED_MIN);
        if (df > 0) c.rrect_grad(lx, y + 7, std::max(7.0, bwid * df), 7, 3.5, mix(BLUE, BG, 0.35), BLUE);
    } else {
        pill_bar(c, lx, y + 7, bwid, 7, std::max(0.03, sf), BLUE);
    }
    y += 34;
    label(y, "Wheel balance", s.balance_text);
    {   // from the middle: left of it the left wheel faster
        double mid = lx + bwid / 2, bwh = std::abs(s.balance) * (bwid / 2) / MAX_BALANCE;
        c.rrect(lx, y + 7, bwid, 7, 3.5, TRACK);
        if (s.balance > 0) c.rrect_grad(mid - bwh, y + 7, bwh, 7, 3.5, ORANGE, mix(ORANGE, BG, 0.35));
        if (s.balance < 0) c.rrect_grad(mid, y + 7, bwh, 7, 3.5, mix(AMBER, BG, 0.35), AMBER);
        c.rrect(mid - 1, y + 4, 2, 13, 1, FAINT);
    }
    y += 34;
    label(y, "Obstacle", s.obstacle_text);
    {
        bool known = s.link && s.dist >= 0;
        cv::Scalar oc = !known ? TRACK : s.dist < 25 ? RED : s.dist < 50 ? AMBER : GREEN;
        pill_bar(c, lx, y + 7, bwid, 7, known ? std::max(0.03, s.dist / 200.0) : 0, oc);
    }
    y += 34;
    // camera: its light and angles, and a small map of where it looks (pan across, tilt down to its lowest)
    {
        cv::Scalar cl = s.cam == 1 ? GREEN : s.cam == 2 ? AMBER : s.cam == 3 ? FAINT : TRACK;
        const char* ct = s.cam == 1 ? "streaming" : s.cam == 2 ? "not running" : s.cam == 3 ? "asked for" : "off";
        c.text("Camera", lx, y, 10.5, FAINT);
        c.circle(lx + 4, y + 13, 3.5, cl);
        c.text(ct, lx + 12, y + 17, 10, s.cam == 1 ? INK : FAINT);
        c.text("pan " + std::to_string(s.pan), lx, y + 35, 10, INK);
        c.text("tilt " + std::to_string(s.tilt) + (s.tilt >= LOOK_DOWN_MAX ? " low" : ""), lx, y + 50, 10, INK);
        double mw = 104, mx = rx - mw, my = y - 10, mh = bot - 12 - my;
        c.rrect(mx, my, mw, mh, 8, WELL, CARD_EDGE);
        double ly = my + 6 + (90.0 - LOOK_UP_MIN) / (LOOK_DOWN_MAX - LOOK_UP_MIN) * (mh - 12);   // level
        for (double dx = mx + 6; dx < mx + mw - 6; dx += 6) c.line(dx, ly, std::min(dx + 3, mx + mw - 6), ly, TRACK);
        double ax = mx + 7 + (LOOK_LEFT_MAX - 90.0) / (LOOK_LEFT_MAX - LOOK_RIGHT_MIN) * (mw - 14);   // ahead
        c.line(ax, my + 4, ax, my + mh - 4, TRACK);
        double dx = mx + 7 + (LOOK_LEFT_MAX - look_pan(s.pan)) / (double)(LOOK_LEFT_MAX - LOOK_RIGHT_MIN) * (mw - 14);
        double dy = my + 7 + (look_tilt(s.tilt) - LOOK_UP_MIN) / (double)(LOOK_DOWN_MAX - LOOK_UP_MIN) * (mh - 14);
        c.circle(dx, dy, 6, mix(PURPLE, WELL, 0.6));
        c.circle(dx, dy, 3.5, PURPLE);
    }
}

// Wheel speeds below the controls, when the camera is off (BGR)
static void draw_wheels(Canvas& c, bool link, double wl, double wr, double scale) {
    c.m.setTo(BG);
    c.rrect(16, 0, PANEL_W - 32, WHEELS_H - 8, 12, CARD, CARD_EDGE);
    const char* names[2] = {"Left wheel", "Right wheel"};
    double v[2] = {wl, wr};
    for (int i = 0; i < 2; i++) {
        double y = 9 + i * 19;
        bool known = link && v[i] >= 0;
        c.text(names[i], 30, y + 9, 10.5, FAINT);
        pill_bar(c, 118, y + 2, 262, 7, known && v[i] > 0 ? std::max(0.02, v[i] / scale) : 0, BLUE);
        char t[16];
        snprintf(t, sizeof(t), known ? "%.1f" : "--", v[i]);
        c.text_right(t, PANEL_W - 30, y + 10, 11, INK, true);
    }
}

// The head (BGR), below the system panel: where it is (from ROBU; have: known), the servos' angles for that,
// its level position and its limits (motor/head_config.h)
static void draw_head(Canvas& c, bool have, int pan, int tilt) {
    c.m.setTo(BG);
    c.rrect(16, 0, PANEL_W - 32, HEAD_H - 8, 12, CARD, CARD_EDGE);
    auto off = [](int d, const char* more, const char* less, const char* none) {   // from ahead / level
        return d == 0 ? std::string(none) : std::to_string(std::abs(d)) + (d > 0 ? more : less);
    };
    auto n = [](double v) { return std::to_string((int)lround(v)); };
    const double LX = 30, NOW = 86, SERVO = 192, LEVEL = 262, LIMITS = 318;
    c.text("Head", LX, 18, 12, INK, true);
    c.text("now", NOW, 18, 10, FAINT);
    c.text("servo", SERVO, 18, 10, FAINT);
    c.text("level", LEVEL, 18, 10, FAINT);
    c.text("servo limits", LIMITS, 18, 10, FAINT);
    c.text("Pan", LX, 42, 11, FAINT);
    c.text(have ? n(pan) + "  " + off(pan - 90, " left", " right", "ahead") : "--", NOW, 42, 11, INK);
    c.text(have ? n(servo_pan(pan)) : "--", SERVO, 42, 11, INK, true);
    c.text(n(PAN_LEVEL), LEVEL, 42, 11, INK);
    c.text("L " + n(PAN_LEFT_MAX) + "  R " + n(PAN_RIGHT_MIN), LIMITS, 42, 11, INK);
    c.text("Tilt", LX, 66, 11, FAINT);
    c.text(have ? n(tilt) + "  " + off(tilt - 90, " down", " up", "level") : "--", NOW, 66, 11, INK);
    c.text(have ? n(servo_tilt(tilt)) : "--", SERVO, 66, 11, INK, true);
    c.text(n(TILT_LEVEL), LEVEL, 66, 11, INK);
    c.text("up " + n(TILT_UP_MIN) + "  down " + n(TILT_DOWN_MAX), LIMITS, 66, 11, INK);
}

// System panel (BGR): ROBU's Pi, the link, the sensors
static void draw_stats(Canvas& c, bool have, const SysInfo& s, const Health& h, bool link) {
    c.m.setTo(BG);
    const double LX = 30, VX = 92, BW = 132, BV = VX + BW + 10;
    c.rrect(16, 2, PANEL_W - 32, STATS_H - 10, 12, CARD, CARD_EDGE);
    c.text("ROBU's Pi", LX, 23, 14, INK, true);
    c.text_right("X: hide the panel", PANEL_W - 30, 23, 10, FAINT);
    char t[160];
    auto bar = [&](double y, const char* name, double frac, const cv::Scalar& col, const std::string& value) {
        c.text(name, LX, y + 10, 11, FAINT);
        pill_bar(c, VX, y + 3, BW, 7, std::max(0.03, frac), col);
        c.text(value, BV, y + 10, 11, INK);
    };
    auto row = [&](double y, const char* name, const std::string& value, const cv::Scalar& col = INK,
                   bool bold = false) {
        c.text(name, LX, y, 11, FAINT);
        c.text(value, VX, y, 11, col, bold);
    };
    auto section = [&](double y, const char* name) {
        c.line(LX, y - 13, PANEL_W - 30, y - 13, CARD_EDGE);
        c.text(name, LX, y, 12, INK, true);
    };
    if (!have) {
        c.text("No system info from ROBU (no link, or RCBot3 needs restarting)", LX, 52, 12, FAINT);
        return;
    }
    snprintf(t, sizeof(t), "up %d min", (int)(s.uptime / 60));
    c.text(t, LX + 8 + c.width("ROBU's Pi", 14, true), 23, 10, FAINT);

    // the Pi
    snprintf(t, sizeof(t), "%.0f %%    load %.2f", s.cpu, s.load1);
    bar(29, "CPU", s.cpu / 100, s.cpu > 85 ? RED : s.cpu > 60 ? AMBER : BLUE, t);
    if (h.has && h.arm_max_mhz > 0) {   // the firmware halves the clock on under-voltage
        bool slow = h.arm_mhz < 0.95 * h.arm_max_mhz;
        snprintf(t, sizeof(t), "%.0f of %.0f MHz   core %.2f V", h.arm_mhz, h.arm_max_mhz, h.core_v);
        bar(46, "Clock", h.arm_mhz / h.arm_max_mhz, slow ? AMBER : BLUE, t);
    } else {
        row(56, "Clock", "--", FAINT);
    }
    snprintf(t, sizeof(t), "%.0f / %.0f MB", s.ram_used, s.ram_total);
    bar(63, "RAM", s.ram_total > 0 ? s.ram_used / s.ram_total : 0, s.ram_used > 0.85 * s.ram_total ? RED : BLUE, t);
    if (h.has && h.sd_total > 0) {
        snprintf(t, sizeof(t), "%.1f / %.1f GB used", h.sd_used, h.sd_total);
        bar(80, "SD card", h.sd_used / h.sd_total, h.sd_used > 0.9 * h.sd_total ? RED : BLUE, t);
    } else {
        row(90, "SD card", "--", FAINT);
    }
    snprintf(t, sizeof(t), "%.1f C", s.temp);
    bar(97, "Temp", s.temp / 85, s.temp > 80 ? RED : s.temp > 70 ? AMBER : BLUE, t);
    // power: the Pi has no battery gauge; its firmware flags low supply voltage
    std::string power;
    cv::Scalar pc = GREEN;
    if (s.throttled & 0x1) { power = "UNDER-VOLTAGE: low battery / supply"; pc = RED; }
    else if (s.throttled & 0x10000) { power = "OK now, was under-voltage since boot"; pc = AMBER; }
    else power = "OK (voltage never low since boot)";
    if (s.throttled & 0x4) power += ", throttled";
    row(124, "Power", power, pc, (s.throttled & 0x1) != 0);

    // the link
    section(150, "Link");
    std::string wifi = s.wifi_dbm ? std::to_string(s.wifi_dbm) + " dBm" : "signal unknown";
    if (s.has_net && s.wifi_mbps > 0) {
        snprintf(t, sizeof(t), "    link %.0f Mbit/s", s.wifi_mbps);
        wifi += t;
    }
    bar(158, "Wi-Fi", s.wifi_dbm ? (s.wifi_dbm + 90) / 60.0 : 0,
        !s.wifi_dbm ? TRACK : s.wifi_dbm < -75 ? RED : s.wifi_dbm < -67 ? AMBER : GREEN, wifi);
    if (s.has_net)
        row(185, "Traffic", "up " + rate_text(s.tx_kbps) + "     down " + rate_text(s.rx_kbps));
    else
        row(185, "Traffic", "restart RCBot3 on ROBU to get it", FAINT);
    std::string delay = h.rtt_ms >= 0 ? std::to_string((int)lround(h.rtt_ms)) + " ms round trip" : "-- ms";
    std::string lost = "lost: to ROBU " + (h.has ? loss_text(h.cmd_rx, h.cmd_expected) : std::string("--")) +
                       "    from ROBU " + loss_text(h.down_rx, h.down_expected);
    bool bad_link = h.rtt_ms > 100 || (h.has && h.cmd_expected && h.cmd_rx < 0.9 * h.cmd_expected) ||
                    (h.down_expected && h.down_rx < 0.9 * h.down_expected);
    row(202, "Delay", delay + "     " + lost, bad_link ? RED : INK);
    if (s.has_net) {
        c.text("IP", LX, 219, 11, FAINT);
        c.text(s.ip, VX, 219, 11, INK, true);
        if (!s.ssid.empty()) c.text("on " + s.ssid, VX + 10 + c.width(s.ip, 11, true), 219, 11, FAINT);
    } else {
        row(219, "IP", "--", FAINT);
    }

    // the sensors
    section(245, "Sensors");
    if (h.has && h.pings) {
        double echo = 100.0 * h.echoes / h.pings, far = 100.0 * h.far / h.pings;
        snprintf(t, sizeof(t), "echo on %.0f %% of %u pings/s    %.0f %% out of range", echo, h.pings, far);
        row(266, "Sonar", t, echo < 80 ? RED : INK, echo < 80);
    } else {
        row(266, "Sonar", h.has ? "not pinging" : "--", FAINT);
    }
    if (h.edges_l >= 0) {
        snprintf(t, sizeof(t), "L %.1f m   R %.1f m", edges_to_m(h.edges_l), edges_to_m(h.edges_r));
        std::string w = t;
        if (h.stalled) {
            row(283, "Wheels", w, INK);
            std::string st = h.stalled == 3 ? "BOTH STALLED" : h.stalled == 1 ? "LEFT STALLED" : "RIGHT STALLED";
            c.text(st, VX + c.width(w, 11) + 14, 283, 11, RED, true);
        } else {
            snprintf(t, sizeof(t), "    (%ld / %ld edges)", h.edges_l, h.edges_r);
            row(283, "Wheels", w + t);
        }
    } else {
        row(283, "Wheels", link ? "restart RCBot3 on ROBU to get the odometer" : "--", FAINT);
    }
    if (h.cam_on) {
        snprintf(t, sizeof(t), "%.0f fps   %.0f dropped/s", h.fps, h.drops_s);
        std::string cam = t;
        if (h.light >= 0) {
            snprintf(t, sizeof(t), "    light %.0f %%    motion %.1f %%", h.light * 100, h.motion * 100);
            cam += t;
        }
        row(300, "Camera", cam, h.light >= 0 && h.light < 0.12 ? AMBER : INK);
    } else {
        row(300, "Camera", "off", FAINT);
    }
}

struct Binding { const char *action, *keys, *pad; };
static const Binding BINDINGS[] = {
    {"Drive (hold)",         "W  A  S  D",       "Right stick"},
    {"Speed +/- 25",         "Up / Down",        "D-pad up / down"},
    {"Speed gears",          "1 - 6",            ""},
    {"Wheel balance",        "Left / Right",     "D-pad left / right"},
    {"Reset wheel balance",  "Q",                "Right stick click"},
    {"Straight lock (on at start)", "G",                "Right stick double press"},
    {"Move camera (hold)",   "I  K  J  L",       "Left stick"},
    {"Centre camera",        "Space, M",         "Left stick click"},
    {"Camera on / off",      "C",                "Y"},
    {"Mickey's floor map",   "B",                "B"},
    {"Overlays (cycle)",     "V",                "B, twice"},
    {"Panel: + system, hide", "X (cycles)",     "X (cycles)"},
    {"Help",                 "H, Help button",   "A"},
    {"Restart ROBU",         "F1",               "Start"},
    {"Shut down ROBU, quit", "F1 x2, F2 x2",     "Start twice"},
    {"Follow Mickey",        "",                 "LB (again: off)"},
    {"Find Mickey (drive to)", "N (again: off)",  "LT (again: off)"},
    {"Floor camera",         "F",                "RB"},
    {"Obstacle avoidance",   "O (again: remote)", "RT (again: remote)"},
    {"Record ride (on Mac)", "R",                ""},
    {"Voice control",        "T, say \"forward\"", "Left stick double press"},
    {"Stop + quit RCBot3",   "Esc",              "Back"},
};

// Help over the whole window (BGRA): every key and gamepad binding, sized to the window
static void draw_help(Canvas& c, int w, int h) {
    c.m.setTo(cv::Scalar(34, 28, 24, 232));
    // the stripe is opaque-ish like the backdrop: a filled rectangle replaces alpha, it does not blend
    const cv::Scalar white(255, 255, 255, 255), head(110, 190, 255, 255), dim(175, 175, 175, 255),
        stripe(48, 42, 38, 236);
    const int n = (int)(sizeof(BINDINGS) / sizeof(BINDINGS[0]));
    double row = std::max(17.0, std::min(30.0, (h - 110.0) / n));
    double size = std::min(18.0, row * 0.62);
    double gap = size * 2.2;
    double wa = 0, wk = 0, wp = 0;
    for (const Binding& b : BINDINGS) {
        wa = std::max(wa, c.width(b.action, size));
        wk = std::max(wk, c.width(b.keys, size, true));
        wp = std::max(wp, c.width(b.pad, size));
    }
    wk = std::max(wk, c.width("Keyboard", size));
    double table_w = wa + gap + wk + gap + wp;
    double x0 = std::max(12.0, (w - table_w) / 2), xk = x0 + wa + gap, xp = xk + wk + gap;
    double y = std::max(size * 2, (h - (n * row + size * 5.5)) / 2 + size * 1.4);
    c.text("ROBU remote controls", x0, y, size * 1.35, white, true);
    y += size * 2.1;
    c.text("Action", x0, y, size * 0.85, head, true);
    c.text("Keyboard", xk, y, size * 0.85, head, true);
    c.text("Gamepad", xp, y, size * 0.85, head, true);
    y += size * 0.6;
    c.line(x0, y, x0 + table_w, y, cv::Scalar(120, 120, 120, 255));
    for (int i = 0; i < n; i++) {
        const Binding& b = BINDINGS[i];
        if (i % 2 == 0) c.rect(x0 - 6, y + 2, table_w + 12, row, stripe);
        double base = y + row * 0.5 + size * 0.36 + 2;
        c.text(b.action, x0, base, size, white);
        c.text(b.keys, xk, base, size, white, true);
        c.text(b.pad, xp, base, size, white);
        y += row;
    }
    y += size * 1.6;
    c.text("H, Esc, A or a click closes this", x0, y, size * 0.85, dim);
}

#endif
