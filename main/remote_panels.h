// remote_panels.h: what rc_remote3 draws: the telemetry band over the video, the control panel's
// labels, the wheel speed bars, the system panel and the help screen.

#ifndef REMOTE_PANELS_H
#define REMOTE_PANELS_H

#include "remote_config.h"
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

// Labels for the control panel's bars, over them (transparent BGRA)
// mode (who drives): 0 remote control, 1 obstacle avoidance asked for (starting), 2 obstacle
// avoidance, 3 Find Mickey asked for (starting), 4 Find Mickey
static void draw_panel_text(Canvas& c, const std::string& speed, const std::string& balance,
                            const std::string& obstacle, int pan, int tilt, bool gamepad, bool link,
                            int mode, const PanelModes& pm) {
    // who drives: a badge between the gamepad light and the Help button
    static const char* mode_text[5] = {"RC MODE", "STARTING AVOIDANCE...", "OBSTACLE AVOIDANCE",
                                       "STARTING FIND MICKEY...", "FINDING MICKEY"};
    // each mode's colour (BGRA), its pale form while starting
    const cv::Scalar blue(214, 126, 28, 255), purple(191, 44, 123, 255), purple_pale(220, 150, 190, 255),
        orange(20, 120, 230, 255), orange_pale(130, 185, 245, 255), teal(140, 140, 20, 255),
        green(62, 138, 43, 255);
    mode = mode < 0 || mode > 4 ? 0 : mode;
    const cv::Scalar mode_bg[5] = {blue, purple_pale, purple, orange_pale, orange};
    c.rect(130, 273, 220, 22, mode_bg[mode]);
    c.text(mode_text[mode], 240 - c.width(mode_text[mode], 12, true) / 2, 288.5, 12,
           cv::Scalar(255, 255, 255, 255), true);
    // the four modes, one chip each with its gamepad button: lit while on, pale while starting
    struct Chip { const char* button; const char* name; int state; cv::Scalar on, pale; };
    const Chip chips[4] = {{"LB", "Follow Mickey", pm.follow, teal, teal},
                           {"LT", "Find Mickey", pm.find, orange, orange_pale},
                           {"RB", "Floor camera", pm.floor, green, green},
                           {"RT", "Avoid obstacles", pm.avoid, purple, purple_pale}};
    const double gap = 6, x0 = 16, cw = (PANEL_W - 2 * x0 - 3 * gap) / 4;
    double size = 11;   // one size for all, the largest that fits each chip
    for (const Chip& ch : chips)
        while (size > 8 && c.width(ch.button, 10, true) + 5 + c.width(ch.name, size) > cw - 10) size -= 0.5;
    for (int i = 0; i < 4; i++) {
        const Chip& ch = chips[i];
        double x = x0 + i * (cw + gap);
        bool lit = ch.state > 0;
        c.rect(x, MODES_Y, cw, MODES_H, lit ? (ch.state == 2 ? ch.on : ch.pale) : cv::Scalar(230, 226, 222, 255));
        cv::Scalar ink = lit ? cv::Scalar(255, 255, 255, 255) : with_alpha(FAINT, 255);
        double bw = c.width(ch.button, 10, true) + 5;
        double tx = x + (cw - bw - c.width(ch.name, size)) / 2;
        c.text(ch.button, tx, MODES_Y + 15, 10, ink, true);
        c.text(ch.name, tx + bw, MODES_Y + 15, size, ink);
    }
    c.text("Speed", 240, 22, 13, with_alpha(INK, 255), true);
    c.text_right(speed, 430, 22, 13, with_alpha(INK, 255));
    c.text("Wheel balance", 240, 62, 13, with_alpha(INK, 255), true);
    c.text_right(balance, 430, 62, 13, with_alpha(INK, 255));
    c.text("Obstacle", 240, 102, 13, with_alpha(INK, 255), true);
    c.text_right(obstacle, 430, 102, 13, with_alpha(INK, 255));
    c.text("Camera", 240, 142, 13, with_alpha(INK, 255), true);
    c.text_right("pan " + std::to_string(pan) + "   tilt " + std::to_string(tilt) +
                 (tilt >= (int)CAMERA_TILT_DOWN_MAX ? " (lowest)" : ""), 430, 142, 12, with_alpha(FAINT, 255));
    int level_y = 150 + 5 + (int)lround(90 * 110 / CAMERA_TILT_DOWN_MAX);
    c.text("level", 244, level_y - 3, 10, with_alpha(FAINT, 255));
    c.text("lowest " + std::to_string((int)CAMERA_TILT_DOWN_MAX), 244, 264, 10, with_alpha(FAINT, 255));
    c.text(gamepad ? "gamepad" : "no gamepad", 36, 286, 12, with_alpha(FAINT, 255));
    c.text(link ? "ROBU" : "no link", 92 + 18 - c.width(link ? "ROBU" : "no link", 11) / 2, 180, 11,
           with_alpha(FAINT, 255));
}

// Wheel speeds below the controls, when the camera is off (BGR)
static void draw_wheels(Canvas& c, bool link, double wl, double wr, double scale) {
    c.m.setTo(cv::Scalar(250, 249, 248));
    const char* names[2] = {"Left wheel", "Right wheel"};
    double v[2] = {wl, wr};
    for (int i = 0; i < 2; i++) {
        double y = 8 + i * 26;
        bool known = link && v[i] >= 0;
        c.text(names[i], 20, y + 12, 13, INK, true);
        c.rect(120, y + 1, 260, 14, TRACK);
        if (known && v[i] > 0) c.rect(120, y + 1, std::max(2.0, std::min(260.0, v[i] / scale * 260)), 14, BLUE);
        char t[16];
        snprintf(t, sizeof(t), known ? "%.1f" : "--", v[i]);
        c.text(t, 390, y + 13, 14, INK);
    }
}

// System panel (BGR): ROBU's Pi, the link, the sensors
static void draw_stats(Canvas& c, bool have, const SysInfo& s, const Health& h, bool link) {
    c.m.setTo(cv::Scalar(250, 249, 248));
    const double LX = 20, VX = 82, BW = 158, BV = VX + BW + 10;
    c.line(16, 1, PANEL_W - 16, 1, TRACK);
    c.text("ROBU's Pi", LX, 21, 14, INK, true);
    c.text_right("x / X hides", PANEL_W - 20, 21, 11, FAINT);
    char t[160];
    auto bar = [&](double y, const char* name, double frac, const cv::Scalar& col, const std::string& value) {
        c.text(name, LX, y + 10, 12, INK);
        c.rect(VX, y + 1, BW, 10, TRACK);
        c.rect(VX, y + 1, std::max(2.0, BW * std::min(1.0, std::max(0.0, frac))), 10, col);
        c.text(value, BV, y + 10, 12, INK);
    };
    auto row = [&](double y, const char* name, const std::string& value, const cv::Scalar& col = INK,
                   bool bold = false) {
        c.text(name, LX, y, 12, INK);
        c.text(value, VX, y, 12, col, bold);
    };
    auto section = [&](double y, const char* name) {
        c.line(LX, y - 13, PANEL_W - 20, y - 13, TRACK);
        c.text(name, LX, y, 13, INK, true);
    };
    if (!have) {
        c.text("No system info from ROBU (no link, or RCBot3 needs restarting)", LX, 52, 12, FAINT);
        return;
    }
    snprintf(t, sizeof(t), "up %d min", (int)(s.uptime / 60));
    c.text(t, LX + 6 + c.width("ROBU's Pi", 14, true), 21, 11, FAINT);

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
        c.text("IP", LX, 219, 12, INK);
        c.text(s.ip, VX, 219, 12, INK, true);
        if (!s.ssid.empty()) c.text("on " + s.ssid, VX + 10 + c.width(s.ip, 12, true), 219, 12, FAINT);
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
            c.text(st, VX + c.width(w, 12) + 14, 283, 12, RED, true);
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
    {"Straight lock on/off", "G",                "Right stick double press"},
    {"Move camera (hold)",   "I  K  J  L",       "Left stick"},
    {"Centre camera",        "Space, M",         "Left stick click"},
    {"Camera on / off",      "C",                "Y"},
    {"Overlays (cycle)",     "V",                "B"},
    {"System panel",         "X",                "X"},
    {"Help",                 "H, Help button",   "A"},
    {"Restart ROBU",         "F1",               "Start"},
    {"Shut down ROBU, quit", "F1 x2, F2 x2",     "Start twice"},
    {"Follow Mickey",        "",                 "LB (again: off)"},
    {"Find Mickey (drive to)", "N (again: off)",  "LT (again: off)"},
    {"Floor camera",         "F",                "RB"},
    {"Obstacle avoidance",   "O (again: remote)", "RT (again: remote)"},
    {"Record ride (on Mac)", "R",                ""},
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
