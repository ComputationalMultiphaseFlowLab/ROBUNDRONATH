// remote_config.h: rc_remote3's settings: timings, speeds, wheel balance, camera, window layout.

#ifndef REMOTE_CONFIG_H
#define REMOTE_CONFIG_H

#include <SDL.h>
#include <climits>
#include <cstdlib>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

static const Uint32 HEARTBEAT_MS = 50;       // full state at least 20 times a second
static const Uint32 CAMERA_SEND_MS = 20;     // camera-only changes: at most 50 a second
static const Uint32 RENDER_MS = 16;          // redraw at most about 60 times a second (or on new
                                             // video), and only when something shown has changed
static const Uint32 REDRAW_MS = 1000;        // ... or at least this often
static const Uint32 LINK_TIMEOUT_MS = 1000;  // no reply for this long: link shown as lost
static const int SPEED_STEP = 25, SPEED_MIN = 270, SPEED_MAX = 500;   // as WHEEL_MAX_SPEED (motor.h)
// remote control, driving ahead: something this close ahead (the sonar, the head about straight and level; the
// floor camera, if on) is shown on the video, yellow then red; with the straight lock on ROBU slows down from
// GUARD_SLOW_CM to the lowest speed at GUARD_RED_CM, and under GUARD_STOP_CM (GUARD_STOP_MS on end) stops going ahead
static const double GUARD_WARN_CM = 60, GUARD_RED_CM = 30, GUARD_SLOW_CM = 80, GUARD_STOP_CM = 18;
static const unsigned GUARD_STOP_MS = 150, GUARD_FLOOR_FRESH_MS = 400;
static const double GUARD_HALF_CM = 12;   // the floor camera: across ROBU's width (half, and some)
// a spoken move ends after this long; a spoken "look" turns the camera this far
static const Uint32 VOICE_DRIVE_MS = 1000, VOICE_TURN_MS = 400;
static const double VOICE_PAN_DEG = 30, VOICE_TILT_DEG = 15;
static const int GEAR_PWM[7] = {0, 380, 410, 440, 460, 480, 500};   // keys 1-6
static const int MAX_BALANCE = 40;          // as WHEEL_BALANCE_MAX in motor.h on ROBU
static const int BALANCE_POINTS = 5;         // as WHEEL_BALANCE_POINTS: +5 PWM per press
static const double CAMERA_DEG_PER_S = 150;  // camera speed while i/k/j/l is held
static const double CAMERA_TILT_DOWN_MAX = 129; // lowest the camera may look (larger tilt = down; 90 level),
                                                // measured on ROBU 2026-12-25; RCBot3 enforces it too
static const char* DIR_NAME[5] = {"STOP", "FORWARD", "LEFT", "RIGHT", "BACKWARD"};
static const int VIDEO_PORT = 2000;          // client.exe on ROBU streams here (UDP)
static const int VIDEO_W = 640, VIDEO_H = 480;   // the video shown at least this big, and
static const int VIDEO_MAX_H = 1080;            // as big as the screen allows, up to this tall
static const int WHEELS_Y = 328, WHEELS_H = 58;   // wheel speed strip at the bottom of the panel
static const int PANEL_W = 460, PANEL_H = WHEELS_Y + WHEELS_H;
static const double WHEEL_SCALE_MIN = 30;       // wheel bars' full scale at least (hand turning ~20)
static const int HUD_H = 62;                    // translucent telemetry band at the bottom of the video
static const int STATS_H = 324;                 // system panel (x / gamepad X) below the controls
static const Uint32 SYSTEM_STALE_MS = 3500;     // system info older than this: shown as missing
static const Uint32 PING_MS = 1000;             // round-trip delay measured this often
static const int HELP_BTN_W = 64, HELP_BTN_H = 24;   // Help button, top right of the panel
static const int HELP_BTN_X = PANEL_W - HELP_BTN_W - 16, HELP_BTN_Y = 12;
static const Uint32 START_DOUBLE_MS = 500;      // gamepad Start / F1: a second press within this shuts ROBU down
static const Uint32 RESTART_CONFIRM_MS = 3000;   // the second press must come within this

// the folder rc_remote3.exe is in: its files (models, floor_cam.txt) are found from there
static std::string exe_dir() {
    char path[PATH_MAX] = "";
#ifdef __APPLE__
    uint32_t size = sizeof(path);
    if (_NSGetExecutablePath(path, &size) != 0) path[0] = 0;
#else
    ssize_t n = readlink("/proc/self/exe", path, sizeof(path) - 1);
    path[n > 0 ? n : 0] = 0;
#endif
    char real[PATH_MAX];
    std::string p = (path[0] && realpath(path, real)) ? real : ".";
    size_t slash = p.rfind('/');
    return slash == std::string::npos ? "." : p.substr(0, slash);
}

// where development test runs are recorded, on this computer only: ~/ROBU_runs/rides. Every recording,
// simulation and model is kept under ~/ROBU_runs, outside the repo (ROBU_RUNS=<folder>: another place).
// Nothing is recorded in everyday use: only with ROBU_RECORD=1, or r pressed (rc_remote3)
static std::string runs_dir() {
    const char* r = getenv("ROBU_RUNS");
    const char* home = getenv("HOME");
    return r && *r ? r : home ? std::string(home) + "/ROBU_runs" : exe_dir() + "/ROBU_runs";
}
static std::string rides_dir() {   // (made when first needed)
    mkdir(runs_dir().c_str(), 0755);
    return runs_dir() + "/rides";
}

#endif
