// rc_remote3: drive ROBU (RCBot3) from a small window on the controller computer, and
// watch its camera with object detection in the same window.
//
// Unlike a terminal, the window gets real key-down and key-up events, so ROBU drives
// while a key is held and stops when it is released. Every change (a key pressed or
// released, speed, balance, camera) is sent at once, and the full state is repeated 20
// times a second; RCBot3 stops by itself if those packets stop arriving.
//
//   Here:     make REMOTE && ./rc_remote3.exe [host] [port]        (defaults 192.168.1.9 9100)
//
// At start the remote asks "Connect with ROBU? (y/n)". On y it starts RCBot3.exe on ROBU
// over ssh (root@host, passwordless, in /root/AutoBot18; built first if needed) and waits
// until it is listening. If RCBot3 is already running it just connects. It refuses while
// RCBot2, CRAZYBot or GETBALL is running there (they would fight over the motors).
// If it cannot connect, it does not exit but asks (one key, no Enter needed):
//   y (gamepad Y) try again,  b (gamepad B) type a new address for ROBU,  n (gamepad X) exit
// A RCBot3 started by the remote also stops when the remote closes; one that was already
// running keeps running when the window is closed (Esc or gamepad Back always stops it).
//
// Keys (same as RCBot2; the window must have focus):
//   w a s d            drive while held (the last key pressed wins); release to stop
//   up / down arrow    speed +/-25 (300-500)        1-6  speed gears 380 410 440 460 480 500
//   left / right arrow wheel balance: left / right wheel +5 PWM per press (up to 40 presses)
//   q                  reset wheel balance
//   x                  system panel on / off (ROBU's Pi: CPU, RAM, temperature, power)
//   h                  help: every key and gamepad binding (or click the Help button);
//                      h, Esc or a click closes it
//   i k j l            camera up / down / left / right while held, space (or m) centre
//   c                  camera on / off
//   v                  overlays on the video, in turn: detected objects / floor edges (the
//                      obstacle avoidance view: floor boundary, distances, horizon) / both / none
//                      (object detection pauses while its boxes are hidden)
//   r                  ride recording on / off (on at start): commands, telemetry, floor camera
//                      results and camera frames in ride_logs/<date_time>/ on this computer
//                      (ride_log.h). ROBU_RECORD=0 ./rc_remote3.exe starts with it off.
//                      Whatever r is, each wheel's power and encoder edges (RCBot3's ROBU3W, every
//                      ~10 ms of driving) go to ride_logs/wheels_<date_time>.csv (wheel_log.h), to
//                      learn how to drive straight (wheel_learn.py)
//   f                  floor camera on / off: where the floor ends in each frame (floor_vision.h),
//                      learnt against the ultrasonic sensor; once calibrated its distances go to
//                      ROBU for obstacle avoidance (calibration kept in floor_cam.txt)
//   F1, twice within 3 s   restart ROBU: RCBot3 quits (motors stop), ROBU's Pi reboots,
//                      and the remote waits for it and starts RCBot3 again
//   F2, twice within 3 s   shut ROBU down: RCBot3 quits, ROBU's Pi powers off (then its
//                      power can be switched off). Switched on again, F1 twice reconnects.
//                      (On a Mac keyboard F1/F2 may need fn, unless F1-F12 work as F keys)
//   Esc                stop ROBU and quit RCBot3 (closing the window: see above); with
//                      help open, Esc only closes help
//
// Gamepad (Logitech F310 with its back switch on D, or any gamepad SDL2 knows). It works
// together with the keyboard, and also while the window is in the background:
//   right stick        drive: up / down forward / backward, left / right turn on the spot.
//                      The speed rises with the push, from 300 (the slowest the motors turn)
//                      to the set speed at full push, slowly at first (speed ~ push^2.5) so
//                      the first part of the travel gives fine control
//   left stick         camera pan and tilt, faster the further it is pushed; click it to centre
//   D-pad up / down    set speed +/-25 (hold to repeat)
//   D-pad left / right wheel balance, as the left / right arrows (hold to repeat)
//   X                  system panel on / off, as x
//   right stick click  reset wheel balance (and the wheel speed bars' scale), as q;
//                      double press: straight lock on / off (ROBU holds its heading on the
//                      encoders driving straight ahead or back, wheel_lock.h), as g
//   Y / B              yes / no to the start questions; in the window Y turns the camera
//                      on / off and B changes the overlays, as v
//   Back               stop ROBU and quit RCBot3, as Esc
//   Start, twice       restart ROBU, as F1
//   LT + RT, held together for 1 s   shut ROBU down, as F2 twice
//   RT                 Follow Mickey on / off: the camera pans and tilts to keep the Mickey
//                      doll (found by mickey.onnx, ROBU's own model, else as a COCO teddy bear)
//                      in the middle of the video, and with no doll
//                      in view searches the room for it; ROBU itself does not move. Moving the
//                      camera by hand pauses the search; obstacle avoidance pauses it all
//                      (follow_target.h)
//   RB                 floor camera on / off, as f
//   LB (keyboard o)    obstacle avoidance: ROBU drives about on its own toward open space
//                      (RCBot3 does it; the drive controls are ignored meanwhile). LB again:
//                      back to remote control. It also ends by itself if ROBU's ultrasonic
//                      sensor stops answering or the link is lost
//   A                  help on / off (Guide too, on gamepads that send it; the F310's Mode
//                      button cannot be used: in D mode the gamepad keeps it to itself, to swap
//                      the left stick and D-pad). Gamepad buttons the remote does not use are
//                      printed in the terminal, to find out what a gamepad sends
// A held drive key wins over the right stick.
//
// Wheel speeds, live (10 times a second) from ROBU's wheel encoders, in get_speed()'s
// units; the bars' full scale grows to the fastest speed seen. With the camera on they are
// drawn over the bottom of the video in a translucent band, with ROBU's direction, the PWM
// of each wheel and the obstacle distance; with it off, below the controls.
// System panel (x / gamepad X), below the controls, from RCBot3's ROBU3S and ROBU3H packets
// once a second and what the remote measures itself:
//   ROBU's Pi: CPU use and load, the clock the firmware really runs (it halves it on
//     under-voltage) and core voltage, RAM, SD card space, temperature, power
//   link: Wi-Fi signal, link speed and traffic, round-trip delay (a ping each second),
//     packets lost each way, IP address and network name
//   sensors: ultrasound echoes per ping, odometer (encoder edges; see EDGES_PER_TURN) and
//     stalled wheels (powered, no encoder edges: also shown over the video), camera fps,
//     dropped frames, brightness and motion
// The Pi
// has no battery gauge: power shows its firmware's under-voltage flag (battery low or
// supply too weak) and whether the CPU is being throttled.
//
// Camera: at start the remote asks "Camera on? (y/n)". On y, RCBot3 starts client.exe on
// ROBU, which streams to this computer, and the remote shows the video next to the
// controls with YOLOX object detection (yolox_nano.onnx from this program's folder).
// It always shows the newest frame and drops late ones, so the picture never lags behind.
// object.txt (top three detections, as server.exe writes it) is kept up to date in the
// same folder. If server.exe is already running it receives the video instead.
//
// Needs SDL2 and OpenCV (macOS: brew install sdl2 opencv).

#include <csignal>
#include <SDL.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>
#include <sys/wait.h>
#include <poll.h>
#include <termios.h>
#include <limits.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/freetype.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "video_receiver.h"
#include "yolox_detector.h"
#include "floor_vision.h"
#include "follow_target.h"
#include "ride_log.h"
#include "wheel_log.h"
#include "avoider.h"
#include <deque>

static const char* DEFAULT_HOST = "192.168.1.9";
static const char* DEFAULT_PORT = "9100";
static const Uint32 HEARTBEAT_MS = 50;       // full state at least 20 times a second
static const Uint32 CAMERA_SEND_MS = 20;     // camera-only changes: at most 50 a second
static const Uint32 RENDER_MS = 16;          // redraw at most about 60 times a second (or on new
                                             // video), and only when something shown has changed
static const Uint32 REDRAW_MS = 1000;        // ... or at least this often
static const Uint32 LINK_TIMEOUT_MS = 1000;  // no reply for this long: link shown as lost
static const int SPEED_STEP = 25, SPEED_MIN = 300, SPEED_MAX = 500;   // as WHEEL_MAX_SPEED (GOPIFun.h)
static const int GEAR_PWM[7] = {0, 380, 410, 440, 460, 480, 500};   // as RCBot2's e then 1-6
static const int MAX_BALANCE = 40;          // as WHEEL_BALANCE_MAX in GOPIFun.h on ROBU
static const int BALANCE_POINTS = 5;         // as WHEEL_BALANCE_POINTS: +5 PWM per press
static const double CAMERA_DEG_PER_S = 150;  // camera speed while i/k/j/l is held
static const double CAMERA_TILT_DOWN_MAX = 129; // lowest the camera may look (larger tilt = down; 90 level),
                                                // measured on ROBU 2026-12-25; RCBot3 enforces it too
static const char* DIR_NAME[5] = {"STOP", "FORWARD", "LEFT", "RIGHT", "BACKWARD"};
static const int VIDEO_PORT = 2000;          // client.exe on ROBU streams here (UDP)
static const int VIDEO_W = 640, VIDEO_H = 480;   // the video shown at least this big, and
static const int VIDEO_MAX_H = 1080;            // as big as the screen allows, up to this tall
static const int PANEL_W = 460, PANEL_H = 356;
static const int WHEELS_Y = 298, WHEELS_H = 58;   // wheel speed strip at the bottom of the panel
static const double WHEEL_SCALE_MIN = 30;       // wheel bars' full scale at least (hand turning ~20)
static const int HUD_H = 62;                    // translucent telemetry band at the bottom of the video
static const int STATS_H = 314;                 // system panel (x / gamepad X) below the controls
static const Uint32 SYSTEM_STALE_MS = 3500;     // system info older than this: shown as missing
static const Uint32 PING_MS = 1000;             // round-trip delay measured this often
// odometer: encoder edges to distance. ASSUMED: a 20-slot encoder disc (both edges of each
// slot counted: 40 a turn) and 65 mm wheels, the usual robot-kit parts; measure and correct
static const double EDGES_PER_TURN = 40, WHEEL_DIAMETER_MM = 65;
static const int HELP_BTN_W = 64, HELP_BTN_H = 22;   // Help button, bottom right of the controls
static const int HELP_BTN_X = PANEL_W - HELP_BTN_W - 30, HELP_BTN_Y = 273;
static const Uint32 SHUTDOWN_HOLD_MS = 1000;    // gamepad LT + RT held this long: shut ROBU down
static const char* ROBU_USER = "root";
static const char* ROBU_DIR = "/root/AutoBot18";
// gamepad
static const double STICK_DEADZONE = 0.15;   // stick travel ignored around the centre
static const double DRIVE_EXPO = 2.5;        // drive speed ~ push^2.5: gentle first part of the travel
static const double DRIVE_SWITCH = 1.3;      // a stick on a diagonal keeps its direction until the
                                             // other axis is this much larger (no flicker)
static const double CAMERA_EXPO = 2.0;       // camera speed ~ push^2
static const Uint32 DPAD_REPEAT_DELAY_MS = 400, DPAD_REPEAT_MS = 100;
static const Uint32 DOUBLE_PRESS_MS = 400;      // right stick: a second click within this toggles the straight lock
// restart
static const Uint32 RESTART_CONFIRM_MS = 3000;   // the second press must come within this
static const int RESTART_DOWN_S = 15;           // after the reboot command: ROBU is going down
static const int RESTART_WAIT_S = 180;          // then give up if ROBU is not back after this

// One gamepad, opened when it is plugged in (also when it already was at start)
struct Gamepad {
    SDL_GameController* gc = nullptr;
    SDL_JoystickID id = -1;

    void handle(const SDL_Event& e) {
        if (e.type == SDL_CONTROLLERDEVICEADDED && !gc) {
            gc = SDL_GameControllerOpen(e.cdevice.which);
            if (!gc) return;
            id = SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(gc));
            const char* name = SDL_GameControllerName(gc);
            printf("Gamepad connected: %s\n", name ? name : "unnamed");
            fflush(stdout);
        } else if (e.type == SDL_CONTROLLERDEVICEREMOVED && gc && e.cdevice.which == id) {
            SDL_GameControllerClose(gc);
            gc = nullptr;
            id = -1;
            printf("Gamepad disconnected: keyboard control only\n");
            fflush(stdout);
            for (int i = 0; i < SDL_NumJoysticks() && !gc; i++) {   // another one still plugged in?
                if (!SDL_IsGameController(i)) continue;
                SDL_Event added = {};
                added.type = SDL_CONTROLLERDEVICEADDED;
                added.cdevice.which = i;
                handle(added);
            }
        }
    }
    // true for a button press of this gamepad
    bool pressed(const SDL_Event& e, SDL_GameControllerButton b) const {
        return gc && e.type == SDL_CONTROLLERBUTTONDOWN && e.cbutton.which == id &&
               e.cbutton.button == b;
    }
    bool held(SDL_GameControllerButton b) const {
        return gc && SDL_GameControllerGetButton(gc, b);
    }
    // -1..1 (sticks: up and left negative)
    double axis(SDL_GameControllerAxis a) const {
        if (!gc) return 0;
        return std::max(-1.0, SDL_GameControllerGetAxis(gc, a) / 32767.0);
    }
};

// 0 inside the dead zone, then 0..1 over the rest of the stick's travel
static double stick_push(double v) {
    return std::min(1.0, std::max(0.0, (std::fabs(v) - STICK_DEADZONE) / (1 - STICK_DEADZONE)));
}

// y/n typed in the terminal, or Y/B on the gamepad: 1 yes, 0 no, -1 Ctrl-C (SDL2 turns
// Ctrl-C into a quit event once it has started)
static int ask_yes_no(const char* question, bool without_terminal, Gamepad& pad) {
    if (!isatty(STDIN_FILENO)) return without_terminal ? 1 : 0;
    printf("%s (y/n%s) ", question, pad.gc ? ", or Y/B on the gamepad" : "");
    fflush(stdout);
    for (;;) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            pad.handle(e);
            if (e.type == SDL_QUIT) { printf("\n"); return -1; }
            if (pad.pressed(e, SDL_CONTROLLER_BUTTON_Y)) { printf("y (gamepad)\n"); return 1; }
            if (pad.pressed(e, SDL_CONTROLLER_BUTTON_B)) { printf("n (gamepad)\n"); return 0; }
        }
        struct pollfd in = {STDIN_FILENO, POLLIN, 0};
        if (poll(&in, 1, 20) > 0) {
            char answer[16] = "";
            if (!fgets(answer, sizeof(answer), stdin)) return 0;
            return answer[0] == 'y' || answer[0] == 'Y' ? 1 : 0;
        }
    }
}

// One key from the terminal (no Enter needed) or a gamepad button, after a failed
// connection: 'y' (Y) try again, 'b' (B) new address, 'n' (X) exit; -1 on Ctrl-C.
static int wait_choice(Gamepad& pad) {
    struct termios old_tio, raw_tio;
    bool tty = tcgetattr(STDIN_FILENO, &old_tio) == 0;
    if (tty) {
        raw_tio = old_tio;
        raw_tio.c_lflag &= ~(ICANON | ECHO);
        raw_tio.c_cc[VMIN] = 1;
        raw_tio.c_cc[VTIME] = 0;
        tcflush(STDIN_FILENO, TCIFLUSH);      // keys typed earlier do not count
        tcsetattr(STDIN_FILENO, TCSANOW, &raw_tio);
    }
    int choice = 0;
    while (!choice) {
        SDL_Event e;
        while (!choice && SDL_PollEvent(&e)) {
            pad.handle(e);
            if (e.type == SDL_QUIT) choice = -1;
            else if (pad.pressed(e, SDL_CONTROLLER_BUTTON_Y)) choice = 'y';
            else if (pad.pressed(e, SDL_CONTROLLER_BUTTON_B)) choice = 'b';
            else if (pad.pressed(e, SDL_CONTROLLER_BUTTON_X)) choice = 'n';
        }
        struct pollfd in = {STDIN_FILENO, POLLIN, 0};
        if (!choice && poll(&in, 1, 20) > 0) {
            char c;
            if (read(STDIN_FILENO, &c, 1) != 1) choice = 'n';
            else if (c == 'y' || c == 'Y') choice = 'y';
            else if (c == 'b' || c == 'B') choice = 'b';
            else if (c == 'n' || c == 'N' || c == 'x' || c == 'X') choice = 'n';
        }
    }
    if (tty) tcsetattr(STDIN_FILENO, TCSANOW, &old_tio);
    return choice;
}

// After a failed connection: true to try again (host may have been changed), false to exit.
static bool ask_after_failure(Gamepad& pad, std::string& host) {
    if (!isatty(STDIN_FILENO)) return false;   // nobody to ask
    for (;;) {
        printf("\nCould not connect to ROBU at %s. What now?\n"
               "  y  (gamepad Y)  try again\n"
               "  b  (gamepad B)  enter a new address for ROBU\n"
               "  n  (gamepad X)  exit\n", host.c_str());
        fflush(stdout);
        int c = wait_choice(pad);
        if (c == 'y') { printf("Trying again...\n"); return true; }
        if (c != 'b') { printf("Exiting.\n"); return false; }
        printf("New address for ROBU (type it here, then Enter; just Enter keeps %s): ", host.c_str());
        fflush(stdout);
        char line[256];
        if (!fgets(line, sizeof(line), stdin)) return false;
        std::string addr(line);
        addr.erase(0, addr.find_first_not_of(" \t\r\n"));
        addr.erase(addr.find_last_not_of(" \t\r\n") + 1);
        if (addr.empty()) continue;
        struct addrinfo hints, *res = nullptr;
        memset(&hints, 0, sizeof(hints));
        hints.ai_family = AF_INET;
        int err = getaddrinfo(addr.c_str(), nullptr, &hints, &res);
        if (err != 0) {
            printf("Cannot use \"%s\": %s\n", addr.c_str(), gai_strerror(err));
            continue;
        }
        freeaddrinfo(res);
        host = addr;
        printf("Connecting to ROBU at %s...\n", host.c_str());
        return true;
    }
}

// Starts RCBot3.exe on ROBU over ssh unless it is already running.
// Returns false if it cannot run; sets started when this call started it.
static bool start_rcbot3(const char* host, const char* port, bool& started) {
    started = false;
    // no single quotes inside: the whole script travels in single quotes
    std::string script =
        std::string("cd ") + ROBU_DIR + " || exit 1\n"
        "if pgrep -x RCBot3.exe >/dev/null; then echo RCBOT3_ALREADY; exit 0; fi\n"
        "busy=$(pgrep -lx \"RCBot2.exe|CRAZYBot.exe|GETBALL.exe\" | tr \"\\n\" \" \")\n"
        "if [ -n \"$busy\" ]; then echo \"RCBOT3_BUSY $busy\"; exit 0; fi\n"
        "if [ ! RCBot3.exe -nt RCBot3.cpp ]; then echo \"Building RCBot3 on ROBU (about a minute)...\";"
        " make RCBOT3 >/tmp/rcbot3_build.log 2>&1 || { echo RCBOT3_BUILD_FAILED; exit 0; }; fi\n"
        "if [ ! -x client.exe ]; then echo \"Building client.exe on ROBU...\";"
        " make client >/tmp/client_build.log 2>&1; fi\n"
        "nohup ./RCBot3.exe " + port + " >/tmp/rcbot3.log 2>&1 </dev/null &\n"
        "pid=$!\n"
        "for i in $(seq 75); do\n"
        "  if grep -q listening /tmp/rcbot3.log; then echo RCBOT3_STARTED; exit 0; fi\n"
        "  kill -0 $pid 2>/dev/null || break\n"
        "  sleep 0.2\n"
        "done\n"
        "echo RCBOT3_FAILED; tail -5 /tmp/rcbot3.log\n";
    std::string cmd = std::string("ssh -o BatchMode=yes -o ConnectTimeout=5 -o LogLevel=ERROR ") +
                      ROBU_USER + "@" + host + " '" + script + "' 2>&1";
    printf("Starting RCBot3 on ROBU (%s)...\n", host);
    fflush(stdout);
    FILE* p = popen(cmd.c_str(), "r");
    if (!p) {
        perror("ssh");
        return false;
    }
    bool ok = false;
    char line[512];
    while (fgets(line, sizeof(line), p)) {
        if (!strncmp(line, "RCBOT3_ALREADY", 14)) {
            printf("RCBot3 is already running on ROBU: connecting to it.\n");
            ok = true;
        } else if (!strncmp(line, "RCBOT3_STARTED", 14)) {
            printf("RCBot3 started on ROBU (log: /tmp/rcbot3.log there).\n");
            ok = started = true;
        } else if (!strncmp(line, "RCBOT3_BUSY", 11)) {
            printf("Not starting RCBot3: ROBU is running%s"
                   "Stop that program first; two programs must not drive the motors at once.\n",
                   line + 11);
        } else if (!strncmp(line, "RCBOT3_BUILD_FAILED", 19)) {
            printf("Building RCBot3 on ROBU failed: see /tmp/rcbot3_build.log there.\n");
        } else if (!strncmp(line, "RCBOT3_FAILED", 13)) {
            printf("RCBot3 did not start on ROBU. Its last output:\n");
        } else {
            printf("  %s", line);
        }
    }
    int status = pclose(p);
    if (!ok && status != 0 && WIFEXITED(status) && WEXITSTATUS(status) == 255)
        printf("Cannot reach ROBU over ssh (%s@%s). Is ROBU on and on the network?\n",
               ROBU_USER, host);
    fflush(stdout);
    return ok;
}

static int open_socket(const char* host, const char* port) {
    struct addrinfo hints, *res = nullptr;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    int err = getaddrinfo(host, port, &hints, &res);
    if (err != 0) {
        fprintf(stderr, "Cannot resolve %s: %s\n", host, gai_strerror(err));
        return -1;
    }
    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd >= 0) {   // ahead of other traffic: Wi-Fi (WMM) sends expedited packets (DSCP EF) first
        int tos = 0xb8;
        setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
    }
    if (fd >= 0 && connect(fd, res->ai_addr, res->ai_addrlen) != 0) {
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);
    if (fd < 0) perror("UDP socket");
    return fd;
}

// true if raw joystick button `raw` is bound to one of the gamepad's buttons
static bool raw_button_mapped(SDL_GameController* gc, int raw) {
    for (int b = 0; b < SDL_CONTROLLER_BUTTON_MAX; b++) {
        SDL_GameControllerButtonBind bind =
            SDL_GameControllerGetBindForButton(gc, (SDL_GameControllerButton)b);
        if (bind.bindType == SDL_CONTROLLER_BINDTYPE_BUTTON && bind.value.button == raw) return true;
    }
    for (int a = 0; a < SDL_CONTROLLER_AXIS_MAX; a++) {   // digital triggers are buttons bound to axes
        SDL_GameControllerButtonBind bind =
            SDL_GameControllerGetBindForAxis(gc, (SDL_GameControllerAxis)a);
        if (bind.bindType == SDL_CONTROLLER_BINDTYPE_BUTTON && bind.value.button == raw) return true;
    }
    return false;
}

// Runs a command on ROBU over ssh; true if it ran and exited with 0.
static bool ssh_ok(const std::string& host, const std::string& command) {
    std::string cmd = std::string("ssh -o BatchMode=yes -o ConnectTimeout=5 -o LogLevel=ERROR ") +
                      ROBU_USER + "@" + host + " '" + command + "' 2>&1";
    FILE* p = popen(cmd.c_str(), "r");   // popen, not system(): system() blocks Ctrl-C meanwhile
    if (!p) return false;
    char line[256];
    while (fgets(line, sizeof(line), p)) {}
    int status = pclose(p);
    return status != -1 && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

// Restart ROBU (F1 / gamepad Start, pressed twice): reboot its Pi over ssh, wait until it
// is back, start RCBot3 again. Shut ROBU down (F2 twice / gamepad LT + RT held): power its Pi off.
// After a shutdown, a restart skips the reboot: it waits for ROBU to be switched on again.
// On its own thread, so the window keeps responding. It is never freed: one still running
// when the remote quits is simply abandoned.
struct Restart {
    enum { IDLE, REBOOTING, DOWN, WAITING, STARTING, DONE, FAILED, POWERING_OFF, OFF };
    enum Action { REBOOT, POWER_OFF, RECONNECT };
    std::atomic<int> state{IDLE};
    std::atomic<bool> started_rcbot3{false};
    std::string host, port;
    Action action = REBOOT;
    static const char* text(int s) {
        switch (s) {
        case REBOOTING:    return "rebooting";
        case DOWN:         return "going down";
        case WAITING:      return "waiting for it to come back";
        case STARTING:     return "starting RCBot3";
        case DONE:         return "back";
        case FAILED:       return "failed (see terminal)";
        case POWERING_OFF: return "shutting down";
        case OFF:          return "shut down";
        }
        return "";
    }
    bool busy() const {
        int s = state;
        return s != IDLE && s != DONE && s != FAILED && s != OFF;
    }
    void begin(const char* h, const char* p, Action a) {
        host = h;
        port = p;
        action = a;
        started_rcbot3 = false;
        state = a == POWER_OFF ? POWERING_OFF : a == REBOOT ? REBOOTING : WAITING;
        std::thread([this] { run(); }).detach();
    }
    void run() {
        if (action == POWER_OFF) {
            printf("Shutting ROBU down...\n");
            fflush(stdout);
            if (!ssh_ok(host, "sync; (sleep 1; poweroff) >/dev/null 2>&1 &")) {
                printf("Cannot reach ROBU over ssh to shut it down.\n");
                fflush(stdout);
                state = FAILED;
                return;
            }
            // the Pi is off when it stops answering ping-less ssh; give it time to halt
            std::this_thread::sleep_for(std::chrono::seconds(RESTART_DOWN_S));
            printf("ROBU is shut down: wait until its green light stops blinking, then switch\n"
                   "off its power. To drive again: switch it on and press F1 (or Start) twice.\n");
            fflush(stdout);
            state = OFF;
            return;
        }
        if (action == REBOOT) {
            printf("Restarting ROBU: rebooting its Pi...\n");
            fflush(stdout);
            if (!ssh_ok(host, "sync; (sleep 1; reboot) >/dev/null 2>&1 &")) {
                printf("Cannot reach ROBU over ssh to restart it.\n");
                fflush(stdout);
                state = FAILED;
                return;
            }
            state = DOWN;
            std::this_thread::sleep_for(std::chrono::seconds(RESTART_DOWN_S));
        }
        state = WAITING;
        printf("Waiting for ROBU to come back...\n");
        fflush(stdout);
        auto t0 = std::chrono::steady_clock::now();
        bool up = false;
        while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(RESTART_WAIT_S)) {
            if ((up = ssh_ok(host, "true"))) break;
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
        if (!up) {
            printf("ROBU did not come back within %d s.\n", RESTART_DOWN_S + RESTART_WAIT_S);
            fflush(stdout);
            state = FAILED;
            return;
        }
        state = STARTING;
        bool started = false;
        bool ok = start_rcbot3(host.c_str(), port.c_str(), started);
        started_rcbot3 = started;
        state = ok ? DONE : FAILED;
    }
};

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

static int key_direction(SDL_Keycode k) {
    switch (k) {
    case SDLK_w: return 1;
    case SDLK_a: return 2;
    case SDLK_d: return 3;
    case SDLK_s: return 4;
    }
    return 0;
}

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

// ROBU's Pi, from RCBot3's ROBU3S packets
struct SysInfo {
    double cpu = 0, load1 = 0, ram_used = 0, ram_total = 0, temp = 0, uptime = 0;
    unsigned throttled = 0;
    int wifi_dbm = 0, wifi_link = 0;
    bool has_net = false;                      // the fields below (newer RCBot3)
    double wifi_mbps = 0, tx_kbps = 0, rx_kbps = 0;
    std::string ip, ssid;
};
// ROBU3H (once a second from RCBot3) and what the remote measures itself
struct Health {
    bool has = false;                          // a recent ROBU3H
    double arm_mhz = 0, arm_max_mhz = 0, core_v = 0, sd_used = 0, sd_total = 0;
    unsigned pings = 0, echoes = 0, far = 0, cmd_rx = 0, cmd_expected = 0;
    double rtt_ms = -1;                        // last round trip, -1 none recent
    int down_rx = 0, down_expected = 0;        // telemetry received / sent in the last second
    long edges_l = -1, edges_r = -1;           // encoder edges since RCBot3 started, -1 unknown
    int stalled = 0;                           // bit 1 left, bit 2 right
    bool cam_on = false;
    double fps = 0, drops_s = 0, light = -1, motion = -1;   // light, motion: 0-1, -1 unknown
};
static std::string loss_text(unsigned got, unsigned expected) {
    if (!expected) return "--";
    char t[16];
    snprintf(t, sizeof(t), "%.0f %%", 100.0 * (expected - std::min(got, expected)) / expected);
    return t;
}
static double edges_to_m(long edges) { return edges / EDGES_PER_TURN * M_PI * WHEEL_DIAMETER_MM / 1000; }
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

// Labels for the control panel's bars, over them (transparent BGRA)
// mode: 0 remote control, 1 obstacle avoidance asked for (starting), 2 obstacle avoidance
static void draw_panel_text(Canvas& c, const std::string& speed, const std::string& balance,
                            const std::string& obstacle, int pan, int tilt, bool gamepad, bool link,
                            int mode) {
    // which mode is active: a badge between the gamepad light and the Help button
    const char* mode_text[3] = {"RC MODE", "STARTING AVOIDANCE...", "OBSTACLE AVOIDANCE"};
    cv::Scalar mode_bg = mode == 0 ? cv::Scalar(214, 126, 28, 255) : mode == 1 ? cv::Scalar(220, 150, 190, 255)
                                                                         : cv::Scalar(191, 44, 123, 255);
    c.rect(130, 273, 220, 22, mode_bg);
    c.text(mode_text[mode], 240 - c.width(mode_text[mode], 12, true) / 2, 288.5, 12,
           cv::Scalar(255, 255, 255, 255), true);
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
    {"Restart ROBU",         "F1 twice",         "Start twice"},
    {"Shut down ROBU",       "F2 twice",         "LT + RT, hold 1 s"},
    {"Obstacle avoidance",   "O (again: remote)", "LB (again: remote)"},
    {"Floor camera",         "F",                "RB"},
    {"Follow Mickey",        "",                 "RT (again: off)"},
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

// Object detection on its own thread, always on the newest frame
struct DetectionWorker {
    YoloxDetector detector;
    std::thread thread;
    std::atomic<bool> running{false};
    std::atomic<bool> enabled{true};    // off: frames are skipped (no CPU), no boxes
    std::mutex mutex;
    std::vector<Detection> found;   // guarded by mutex
    double ms = 0;                  // guarded by mutex (both looks)
    // Follow Mickey's second, magnified look (follow.zoom()): asked for by the main loop, run on the
    // same frame after the whole-frame look; its boxes go only to the follower, never into found
    bool zoom_on = false;           // guarded by mutex
    // ROBU's own Mickey model (mickey.onnx, if there): while Follow Mickey is on it looks at the
    // whole frame instead of the magnified look (it finds the doll far, from behind, held up)
    YoloxDetector mickey;
    bool has_mickey = false;        // set before start(), then only read
    bool mickey_on = false;         // guarded by mutex: asked for by the main loop
    bool mickey_done = false;       // guarded by mutex: zoom_found holds the Mickey model's boxes
    cv::Rect zoom_roi, zoom_done;   // guarded by mutex: asked for; looked at with zoom_found
    std::vector<Detection> zoom_found;   // guarded by mutex

    void start(VideoReceiver& video, const std::string& object_txt) {
        running = true;
        thread = std::thread([this, &video, object_txt] {
            cv::Mat frame;
            uint64_t seen = 0;
            unsigned mickey_turn = 0;   // whole frame / magnified, in turn
            while (running) {
                if (!video.wait_newer(frame, seen, 100)) continue;
                if (!enabled) {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (!found.empty() || ms != 0) {   // just turned off: forget the old results
                        found.clear();
                        ms = 0;
                        write_object_txt(object_txt, found);
                    }
                    continue;
                }
                auto t0 = std::chrono::steady_clock::now();
                // all 80 classes: any of them can be in ROBU's way (only VOC ones go into object.txt)
                std::vector<Detection> d = detector.detect(frame, 0.3f, true);
                write_object_txt(object_txt, d);
                bool zoom, mk;
                cv::Rect roi;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    zoom = zoom_on;
                    roi = zoom_roi;
                    mk = mickey_on && has_mickey;
                }
                std::vector<Detection> z;
                // the Mickey model (boxes: COCO 77, the follower's class): the whole frame, and when
                // the follower asks for a magnified look (a far or lost doll), that instead on every
                // other frame, so this thread stays at two looks (~20 ms) and found stays fresh
                if (mk) {
                    if (zoom && (mickey_turn++ & 1)) z = mickey.detect_in(frame, roi, 0.25f, true);
                    else { z = mickey.detect(frame, 0.25f, true); zoom = false; }
                } else if (zoom) z = detector.detect_in(frame, roi, 0.3f, true);
                double took = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0).count();
                std::lock_guard<std::mutex> lock(mutex);
                found.swap(d);
                zoom_found.swap(z);
                zoom_done = zoom ? roi : cv::Rect();
                mickey_done = mk;
                ms = took;
            }
        });
    }
    void stop() {
        running = false;
        if (thread.joinable()) thread.join();
    }
};

int main(int argc, char** argv) {
    // a write to a closed pipe or socket must not end the remote (it did mid-drive, 2026-12-26:
    // SIGPIPE at 216 s of an obstacle avoidance test): the write just fails
    signal(SIGPIPE, SIG_IGN);
    std::string host_name = argc > 1 ? argv[1] : DEFAULT_HOST;   // can change: see ask_after_failure
    const char* port = argc > 2 ? argv[2] : DEFAULT_PORT;

    // gamepad first, so it can answer the questions below. On macOS SDL2's MFi backend
    // claims gamepads like the F310 but reports none to this program: use IOKit's.
    SDL_SetHint(SDL_HINT_JOYSTICK_MFI, "0");
    SDL_SetHint(SDL_HINT_JOYSTICK_HIDAPI, "0");   // it cannot drive the F310 and costs ~10% of a core
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    if (SDL_Init(SDL_INIT_GAMECONTROLLER) != 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    Gamepad pad;
    for (int i = 0; i < 30 && !pad.gc; i++) {   // a connected gamepad shows up within ~0.3 s
        SDL_Event e;
        while (SDL_PollEvent(&e)) pad.handle(e);
        if (!pad.gc) SDL_Delay(10);
    }
    if (!pad.gc) printf("No gamepad (keyboard only; a gamepad plugged in later is used too)\n");

    if (ask_yes_no("Connect with ROBU?", true, pad) != 1) {
        printf("Not connecting.\n");
        return 0;
    }
    bool own_rcbot3 = false;   // true: this remote started RCBot3, so it also stops it
    int sock = -1;
    for (;;) {   // connect; on failure ask: try again, new address, or exit
        sock = open_socket(host_name.c_str(), port);
        if (sock >= 0 && start_rcbot3(host_name.c_str(), port, own_rcbot3)) break;
        if (sock >= 0) close(sock);
        sock = -1;
        if (!ask_after_failure(pad, host_name)) return 1;
    }
    const char* host = host_name.c_str();   // fixed from here on

    bool camera = false;              // asked ROBU to stream
    VideoReceiver video;              // camera: receive and analyse the video here
    DetectionWorker detection;
    bool show_video = false, detecting = false;
    std::string dir = exe_dir();
    RideLog ride;   // recording of the drive, on this computer only (ride_log.h); r: on / off
    WheelLog wheel_log(dir + "/ride_logs");   // every wheel sample, always (wheel_log.h): net thread only
    int ox = 0, win_w = PANEL_W, win_h = PANEL_H;   // the control panel sits right of the video
    int vid_w = VIDEO_W, vid_h = VIDEO_H;            // the video's size in the window (see below)
    bool video_waiting = true;                       // no frame since the camera came on
    bool stats_on = false;            // system panel below the controls (x / gamepad X)
    SDL_Window* win = nullptr;
    SDL_Renderer* ren = nullptr;
    SDL_Texture* tex = nullptr;
    int tex_w = 0, tex_h = 0;
    auto upload = [&](const cv::Mat& img) {
        if (!tex || img.cols != tex_w || img.rows != tex_h) {
            if (tex) SDL_DestroyTexture(tex);
            tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_BGR24, SDL_TEXTUREACCESS_STREAMING,
                                    img.cols, img.rows);
            tex_w = img.cols;
            tex_h = img.rows;
        }
        if (tex) SDL_UpdateTexture(tex, nullptr, img.data, (int)img.step);
    };
    // window size: video left of the panel when it is shown here
    // panel: the controls, then (camera off) the wheel speeds, then the system panel if on;
    // with the camera on, the wheel speeds and telemetry are drawn over the video instead
    auto panel_h = [&] {
        return WHEELS_Y + (show_video ? 0 : WHEELS_H) + (stats_on ? STATS_H : 0);
    };
    auto layout = [&] {
        ox = show_video ? vid_w : 0;
        win_w = ox + PANEL_W;
        win_h = show_video ? std::max(vid_h, panel_h()) : panel_h();
        if (show_video) video_waiting = true;
        if (!win) return;
        SDL_SetWindowSize(win, win_w, win_h);
        SDL_SetWindowPosition(win, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
    };
    // camera on: ROBU streams here (asked for in every packet), shown with object detection
    // The receiver and detection start the first time and then keep running: with the camera
    // off ROBU sends nothing, so they only wait (no CPU), and off / on again costs no pause.
    bool video_started = false, video_ok = false;
    auto camera_on = [&] {
        if (camera) return;
        camera = true;
        ride.event(SDL_GetTicks(), "camera on");
        printf("Camera on\n");
        fflush(stdout);
        if (video_started) {
            show_video = video_ok;
            layout();
            return;
        }
        video_started = true;
        std::string error;
        show_video = video_ok = video.start(VIDEO_PORT, error);
        if (!show_video)
            printf("Camera: cannot show the video here: %s\n"
                   "        ROBU still streams to this computer.\n", error.c_str());
        else if (!detection.detector.load(dir + "/" + YOLOX_MODEL))
            printf("Camera: %s/%s not found: video without object detection\n", dir.c_str(),
                   YOLOX_MODEL);
        else {
            printf("Object detection: %s on the %s\n", YOLOX_MODEL, detection.detector.backend());
            std::string mk = dir + "/" + MICKEY_MODEL;
            if (access(mk.c_str(), R_OK) == 0 && detection.mickey.load(mk)) {
                detection.has_mickey = true;
                printf("Follow Mickey: %s (ROBU's own Mickey model) on the %s\n", MICKEY_MODEL,
                       detection.mickey.backend());
            }
            detection.start(video, dir + "/object.txt");
            detecting = true;
        }
        fflush(stdout);
        layout();
    };
    // camera off: ROBU stops client.exe; the window goes back to the panel
    auto camera_off = [&] {
        if (!camera) return;
        camera = false;
        show_video = false;
        ride.event(SDL_GetTicks(), "camera off");
        printf("Camera off\n");
        fflush(stdout);
        layout();
    };

    // floor camera (floor_vision.h): where the floor ends in each frame, drawn over the video and,
    // once calibrated, used by obstacle avoidance (avoider.h, here). The calibration is learnt
    // here from the ultrasonic distance and kept in floor_cam.txt beside rc_remote3.exe.
    FloorVision floorv;
    FloorCal floor_cal;
    FloorCalibrator floor_calib(dir + "/floor_cam.txt");
    bool floor_on = true;
    double floor_sonar = -1;   // what the floor camera was told for the last frame (for the ride log)
    int floor_objects = 0;
    if (floor_calib.load(floor_cal)) printf("Floor camera %s\n", floor_calib.status(floor_cal).c_str());
    else printf("Floor camera: not calibrated yet; it learns from ROBU's ultrasonic sensor while the camera is on\n");
    auto toggle_floor = [&] {
        floor_on = !floor_on;
        ride.event(SDL_GetTicks(), "floor camera %s", floor_on ? "on" : "off");
        printf("Floor camera %s\n", floor_on ? "on" : "off (ROBU avoids obstacles by ultrasound only)");
        fflush(stdout);
    };


    int want_camera = ask_yes_no("Camera on?", false, pad);
    if (want_camera < 0) {   // Ctrl-C: a RCBot3 this remote started stops too
        if (own_rcbot3) {
            const char* quit = "ROBU3 1 0 0 0 90 90 1 0";
            for (int i = 0; i < 3; i++) send(sock, quit, strlen(quit), 0);
            printf("RCBot3 told to quit. ");
        }
        printf("Remote closed.\n");
        return 0;
    }
    if (want_camera) camera_on();
    layout();

    if (SDL_InitSubSystem(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        return 1;
    }
    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "1");   // smooth video scaling
    // the video as big as fits on the screen beside the panel (4:3, as ROBU's camera)
    SDL_Rect usable;
    if (SDL_GetDisplayUsableBounds(0, &usable) == 0) {
        int h = std::min(usable.h - 40, (usable.w - PANEL_W - 16) * 3 / 4);   // 40: title bar
        vid_h = std::max(VIDEO_H, std::min(VIDEO_MAX_H, h)) / 4 * 4;
        vid_w = vid_h * 4 / 3;
    }
    load_fonts();
    layout();
    win = SDL_CreateWindow("ROBU remote", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                           win_w, win_h, SDL_WINDOW_ALLOW_HIGHDPI);
    // no vsync: the loop must not sit waiting for the display while keys are pressed
    ren = win ? SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED) : nullptr;
    if (!ren) {
        fprintf(stderr, "SDL window: %s\n", SDL_GetError());
        return 1;
    }
    layout();

    printf("Sending to ROBU at %s:%s (UDP). Click the ROBU remote window, then:\n", host, port);
    printf("  hold w a s d to drive (release to stop)\n");
    printf("  up/down speed +/-25, 1-6 speed gears, left/right wheel balance, q reset balance\n");
    printf("  hold i k j l to move the camera, space centre,\n  c camera on/off, v overlays (objects / floor edges / both / none), f floor camera on/off\n");
    printf("  r ride recording on/off (saved on this computer, in %s/ride_logs)\n", dir.c_str());
    printf("  x system panel on/off, h help (or click Help), o obstacle avoidance on/off\n");
    printf("Gamepad (works with the window in the background too):\n");
    printf("  right stick drive (push further = faster, up to the set speed),\n  left stick camera (click: centre)\n");
    printf("  D-pad up/down speed +/-25, D-pad left/right wheel balance,\n  right stick click reset balance (double press: straight lock), X system panel on/off,\n  Y camera on/off, B overlays, Back = Esc,\n  LB obstacle avoidance on/off, RB floor camera on/off\n");
    printf("F1 or gamepad Start, pressed twice: restart ROBU (reboot, then reconnect)\n");
    printf("F2 pressed twice, or gamepad LT + RT held 1 s: shut ROBU down (power off its Pi)\n");
    printf("Gamepad A: help\n");
    printf(own_rcbot3 ? "Esc (or Back) or closing the window stops ROBU and quits RCBot3\n"
                      : "Esc (or Back) stops ROBU and quits RCBot3; closing the window only closes the remote\n");
    fflush(stdout);

    auto toggle_recording = [&] {
        if (ride.on()) {
            ride.event(SDL_GetTicks(), "recording stopped");
            printf("Recording stopped: %s\n", ride.folder().c_str());
            ride.stop();
        } else if (ride.start(dir + "/ride_logs", SDL_GetTicks())) {
            printf("Recording to %s (r: stop)\n", ride.folder().c_str());
        } else {
            printf("Recording: cannot create a folder in %s/ride_logs\n", dir.c_str());
        }
        fflush(stdout);
    };
    const char* rec_env = getenv("ROBU_RECORD");
    if (!rec_env || strcmp(rec_env, "0") != 0) toggle_recording();
    Uint32 ride_flushed = 0;

    std::vector<int> held;      // direction keys currently down, in the order pressed
    int speed = 500, balance = 0;
    double pan = 90, tilt = 90;
    FollowTarget follow;                      // Follow Mickey (gamepad RT): the camera keeps the doll in the middle
    bool rt_down = false;                     // gamepad RT held (its press toggles Follow Mickey)
    unsigned int seq = 0;
    Uint32 last_send = 0, last_telemetry = 0, last_frame = SDL_GetTicks(), last_render = 0;
    char last_shown[400] = "";                // what the window last showed, to skip identical redraws
    bool exposed = false;
    int wait_ms = 4;                          // how long the loop may sleep waiting for an event
    int sent_dir = -1, sent_speed = -1, sent_balance = 99, sent_pan = -1, sent_tilt = -1;
    bool sent_camera = false;
    bool auto_req = false, sent_auto = false;   // obstacle avoidance asked for (gamepad LB)
    bool wheel_lock = false, sent_lock = false;  // straight lock asked for (right stick double press, g)
    Uint32 rstick_last = 0;                     // the last right stick click (double press)
    int robu_lock = 0;                          // RCBot3's lock: 0 off, 1 on, 2 holding a straight drive
    double robu_lock_edges = 0;                 // how far off it is (edges, + right wheel behind)
    Uint32 auto_req_since = 0;
    int robu_auto = 0;                        // RCBot3's obstacle avoidance: 0 off, 1 driving, 2 stopping,
                                              // 3 scanning, 4 turning, 5 backing up
    int stick_dir = 0;                        // right stick's direction, kept across loops
    int dpad_button = -1;                     // D-pad button held, for repeat
    Uint32 dpad_next = 0;
    int robu_dir = 0, robu_left = 0, robu_right = 0;
    double robu_dist = -1;
    int robu_cam = 0;                         // 0 off, 1 streaming, 2 asked for but not running
    double wheel_left = -1, wheel_right = -1;   // wheel speeds from ROBU, -1 unknown (older RCBot3)
    double wheel_scale = WHEEL_SCALE_MIN;
    uint64_t shown = 0;
    char last_title[200] = "";
    bool running = true, quit_robu = false;
    // test run: ROBU_AUTO_TEST=<seconds> turns the camera on, starts obstacle avoidance once the
    // floor camera has had 8 s to learn the floor, and after that many seconds goes back to
    // remote control and closes the remote (the ride is recorded as usual). Keys still work.
    const char* test_env = getenv("ROBU_AUTO_TEST");
    unsigned test_secs = test_env ? (unsigned)std::max(0, atoi(test_env)) : 0;
    unsigned test_cam_at = 0, test_auto_at = 0, test_done = 0;
    int test_restarts = 0;
    bool test_cam_asked = false;
    if (test_secs) printf("Test run: obstacle avoidance for %u s, then the remote closes\n", test_secs);
    // ROBU_FOLLOW=1: start with Follow Mickey on, and the camera on once ROBU is connected (as RT, Y)
    const char* follow_env = getenv("ROBU_FOLLOW");
    bool follow_env_cam = follow_env && strcmp(follow_env, "0") != 0;
    if (follow_env_cam) {
        follow.toggle(SDL_GetTicks());
        printf("Follow Mickey on from the start (ROBU_FOLLOW; RT turns it off)\n");
    }

    // ---- obstacle avoidance, decided here (avoider.h) so ROBU's Pi stays free. A thread of its own
    // takes each packet from ROBU as it arrives and answers each telemetry (every 20 ms, and at
    // once on each ultrasonic reading) with ROBU's next step (ROBU3B), without waiting for the video
    // or the drawing; the main loop gets the packets after it. ROBU carries out each step itself:
    // turns and back-ups end on its encoders, and it stops on a close reading by itself. ----
    std::mutex net_mutex, av_mutex;
    std::deque<std::string> net_queue;      // packets for the main loop
    Avoider avoider;                        // under av_mutex
    unsigned robu_clock = 0;                // ROBU's millis() in its last telemetry ...
    Uint32 robu_clock_at = 0;               // ... and when it arrived (under av_mutex)
    std::atomic<bool> net_run{true}, brain_want{false};
    std::atomic<int> brain_code{0};         // the avoider's state for the panel: 0 off
    Uint32 body_moved_at = 0;               // ROBU last turned or backed up (main loop)
    avoider.log = [&](const char* text) {
        std::string t(text);
        while (!t.empty() && (t.back() == '\n' || t.back() == '\r')) t.pop_back();
        ride.event(SDL_GetTicks(), "avoider: %s", t.c_str());
    };
    std::thread net([&] {
        unsigned bseq = 0, last_pings = 0;
        int last_done = -1;
        Uint32 last_tele = 0;
        bool was_on = false, sent_on = false;
        auto send_step = [&](Uint32 now) {   // under av_mutex
            bool on = avoider.on();
            char m[128];
            int n = snprintf(m, sizeof(m), "ROBU3B %u %d %d %d %d %d %.1f %d %.1f %u", ++bseq, on ? avoider.goal : -1,
                             avoider.dir, avoider.speed, avoider.balance, avoider.pan, avoider.limit_edges,
                             avoider.coast_ms, avoider.stop_cm, robu_clock);
            for (int i = 0; i < (on ? 1 : 3); i++) send(sock, m, n, 0);   // "off" three times: it must arrive
            ride.step(now, bseq, avoider.code(), avoider.dir, avoider.speed, avoider.balance, avoider.pan,
                      on ? avoider.goal : -1, avoider.limit_edges, avoider.coast_ms, avoider.stop_cm);
            sent_on = on;
        };
        while (net_run) {
            pollfd pfd = {sock, POLLIN, 0};
            int ready = poll(&pfd, 1, 20);
            Uint32 now = SDL_GetTicks();
            char buf[512];
            ssize_t n;
            while (ready > 0 && (n = recv(sock, buf, sizeof(buf) - 1, MSG_DONTWAIT)) > 0) {
                buf[n] = 0;
                if (!strncmp(buf, "ROBU3W ", 7)) {   // wheel samples: to the file, not the main loop
                    wheel_log.packet(buf, now);
                    continue;
                }
                if (!strncmp(buf, "ROBU3T ", 7)) {
                    int d, l, r, cam, st, au, hp, ht, dg, dw;
                    double dist, wl, wr, cm;
                    unsigned ts, still, ms, pings, ping_t;
                    long el, er;
                    if (sscanf(buf, "ROBU3T %d %d %d %lf %d %lf %lf %u %ld %ld %d %d %d %d %u %u %u %lf %u %d %d", &d, &l,
                               &r, &dist, &cam, &wl, &wr, &ts, &el, &er, &st, &au, &hp, &ht, &still, &ms, &pings, &cm,
                               &ping_t, &dg, &dw) == 21) {
                        last_tele = now;
                        std::lock_guard<std::mutex> lock(av_mutex);
                        robu_clock = ms;
                        robu_clock_at = now;
                        bool want = brain_want;
                        if (!want) was_on = false;
                        if (want && !avoider.on() && !was_on) {   // on (once per request: if it stops
                            last_done = dg;                        // itself, LB again starts it)
                            last_pings = pings;
                            avoider.start(ms);
                        }
                        if (!want && avoider.on()) avoider.stop("back to remote control");
                        if (avoider.on()) {
                            was_on = true;
                            bool fresh = pings != last_pings;
                            last_pings = pings;
                            if (dg >= 0 && dg != last_done) {
                                last_done = dg;
                                avoider.robu_done(dg, dw, ms);
                            }
                            avoider.step(ms, fresh, cm, ping_t, el, er, hp, d);
                        }
                        if (avoider.on() || sent_on) send_step(now);
                        brain_code = avoider.on() ? avoider.code() : 0;
                    }
                }
                std::lock_guard<std::mutex> lock(net_mutex);
                net_queue.emplace_back(buf);
                if (net_queue.size() > 2000) net_queue.pop_front();   // main loop stuck: keep the newest
            }
            if (last_tele && now - last_tele > (unsigned)AUTO_LINK_MS) {
                std::lock_guard<std::mutex> lock(av_mutex);
                if (avoider.on()) {
                    avoider.stop("no telemetry from ROBU");
                    brain_code = 0;
                }
                if (sent_on) send_step(now);
            }
        }
    });
    bool help_shown = false;
    SysInfo sys;
    Uint32 sys_rx = 0;                         // when the last ROBU3S arrived, 0 = never
    Health health;
    Uint32 health_rx = 0;                      // when the last ROBU3H arrived
    unsigned stats_version = 0;                // changes whenever the system panel's data does
    unsigned ping_id = 0;
    Uint64 ping_sent = 0;                      // SDL performance counter at the last ping
    Uint32 last_ping = 0, rtt_at = 0;
    unsigned tseq_first = 0, tseq_newest = 0, tseq_rx = 0;   // telemetry numbering, this second
    bool tseq_counting = false;
    Uint32 tseq_window = 0;
    cv::Mat small_prev;                        // previous frame, 80 x 60 grey: camera motion
    Uint32 cam_window = 0;
    uint64_t skipped_before = 0;
    // text and bars, drawn with OpenCV, redrawn only when they change (see CachedTexture)
    CachedTexture hud_t, stats_t, help_t, help_btn_t, wheels_t, panel_t, info_t, waiting_t;
    std::vector<Detection> video_found;       // the shown frame's detections, in frame pixels
    cv::Rect zoom_shown;                      // Follow Mickey's magnified look at it (empty: none)
    FloorResult floor_res;                    // the shown frame's floor boundary
    Uint32 floor_sample_at = 0;
    double floor_sample_d = -1;               // the ultrasonic distance of the last calibration sample
    int robu_pan = -1, robu_tilt = -1;        // where ROBU's head is (-1: older RCBot3)
    unsigned robu_still = 0;                  // ... and how long it has been there (ms)
    Uint32 robu_still_at = 0;                 // when that was reported
    int frame_w = VIDEO_W, frame_h = VIDEO_H;
    std::string video_info;
    Uint32 triggers_since = 0;                // since when LT + RT are both held, 0 = not
    bool triggers_fired = false;              // ... and the shutdown they asked for has started
    auto toggle_stats = [&] {
        stats_on = !stats_on;
        printf("System panel %s\n", stats_on ? "on" : "off");
        fflush(stdout);
        layout();
    };
    Restart* restart = new Restart;           // never freed: see Restart
    bool restarting = false;                  // a restart or shutdown is running
    bool robu_off = false;                    // ROBU was shut down: nothing is sent
    Uint32 restart_armed = 0;                 // time of the first F1 / F2 press, 0 = none
    bool armed_shutdown = false;              // what that first press was for

    // restart (or reconnect after a shutdown), or shut down, now
    auto power_now = [&](bool shutdown) {
        restart_armed = 0;
        held.clear();
        // stop now and let RCBot3 quit cleanly (motors off, camera off, pins released)
        if (!robu_off) {
            for (int i = 0; i < 3; i++) {
                char msg[80];
                int n = snprintf(msg, sizeof(msg), "ROBU3 %u 0 %d %d %d %d 1 0", ++seq, speed, balance,
                                 (int)lround(pan), (int)lround(tilt));
                send(sock, msg, n, 0);
            }
        }
        restarting = true;
        restart->begin(host, port, shutdown ? Restart::POWER_OFF
                                            : robu_off ? Restart::RECONNECT : Restart::REBOOT);
        robu_off = false;
    };

    // F1 / Start restart, F2 shut down: the first press arms, a second press of the same one
    // within RESTART_CONFIRM_MS does it
    auto request_power = [&](bool shutdown) {
        Uint32 t = SDL_GetTicks();
        if (restarting) return;
        if (shutdown && robu_off) return;     // already off
        if (!restart_armed || armed_shutdown != shutdown || t - restart_armed > RESTART_CONFIRM_MS) {
            restart_armed = t ? t : 1;
            armed_shutdown = shutdown;
            if (shutdown)
                printf("Press F2 again within %u s to SHUT DOWN ROBU (gamepad: hold LT + RT)\n",
                       RESTART_CONFIRM_MS / 1000);
            else
                printf("Press F1 (or gamepad Start) again within %u s to %s\n",
                       RESTART_CONFIRM_MS / 1000, robu_off ? "reconnect to ROBU once it is switched on"
                                                           : "restart ROBU");
            fflush(stdout);
            return;
        }
        power_now(shutdown);
    };

    // obstacle avoidance on / off (gamepad LB, key o)
    auto toggle_auto = [&](const char* key) {
        auto_req = !auto_req;
        auto_req_since = SDL_GetTicks();
        ride.event(auto_req_since, "obstacle avoidance %s (%s)", auto_req ? "on" : "off", key);
        if (auto_req) printf("Obstacle avoidance on (%s again: back to remote control)\n", key);
        else printf("Back to remote control\n");
        fflush(stdout);
    };

    // overlays on the video, chosen with B (keyboard v) in both modes: detected objects, the
    // avoidance view (floor boundary, its distances, horizon), both, or neither. Object
    // detection pauses only while its boxes are hidden and the floor camera is off (with the
    // floor camera on it keeps finding objects: their feet place obstacles). The floor camera
    // keeps working for obstacle avoidance whether or not its view is shown.
    static const char* OVERLAY_NAME[4] = {"objects", "floor edges", "objects + floor edges", "none"};
    int overlay = 2;                    // 0 objects, 1 avoidance view, 2 both, 3 none
    auto press_b = [&] {   // gamepad B, keyboard v
        if (!camera) return;
        overlay = (overlay + 1) % 4;
        ride.event(SDL_GetTicks(), "overlay %s", OVERLAY_NAME[overlay]);
        printf("Overlay: %s\n", OVERLAY_NAME[overlay]);
        fflush(stdout);
    };

    // D-pad: speed and wheel balance, like the arrow keys
    auto dpad = [&](int b) {
        if (b == SDL_CONTROLLER_BUTTON_DPAD_UP)    speed = std::min(SPEED_MAX, std::max(SPEED_MIN, speed + SPEED_STEP));
        if (b == SDL_CONTROLLER_BUTTON_DPAD_DOWN)  speed = std::max(SPEED_MIN, speed - SPEED_STEP);
        if (b == SDL_CONTROLLER_BUTTON_DPAD_LEFT)  balance = std::min(MAX_BALANCE, balance + 1);
        if (b == SDL_CONTROLLER_BUTTON_DPAD_RIGHT) balance = std::max(-MAX_BALANCE, balance - 1);
    };

    while (running) {
        SDL_Event e;
        // sleep until an event arrives: at most 4 ms while something moves (camera motion,
        // driving, video), else until the next heartbeat. A key or the stick wakes it at once.
        bool have = SDL_WaitEventTimeout(&e, wait_ms);
        while (have) {
            pad.handle(e);
            if (e.type == SDL_CONTROLLERBUTTONDOWN && pad.gc && e.cbutton.which == pad.id) {
                int b = e.cbutton.button;
                if (b == SDL_CONTROLLER_BUTTON_DPAD_UP || b == SDL_CONTROLLER_BUTTON_DPAD_DOWN ||
                    b == SDL_CONTROLLER_BUTTON_DPAD_LEFT || b == SDL_CONTROLLER_BUTTON_DPAD_RIGHT) {
                    dpad(b);
                    dpad_button = b;
                    dpad_next = SDL_GetTicks() + DPAD_REPEAT_DELAY_MS;
                } else if (b == SDL_CONTROLLER_BUTTON_X) toggle_stats();
                else if (b == SDL_CONTROLLER_BUTTON_RIGHTSTICK) {
                    balance = 0;   // a click resets the balance; a second one soon after toggles the lock
                    wheel_scale = WHEEL_SCALE_MIN;
                    Uint32 t = SDL_GetTicks();
                    if (rstick_last && t - rstick_last <= DOUBLE_PRESS_MS) {
                        wheel_lock = !wheel_lock;
                        rstick_last = 0;
                        printf("Straight lock %s\n", wheel_lock ? "on" : "off");
                        fflush(stdout);
                    } else rstick_last = t;
                }
                else if (b == SDL_CONTROLLER_BUTTON_LEFTSTICK) { pan = 90; tilt = 90; follow.manual(SDL_GetTicks()); }
                else if (b == SDL_CONTROLLER_BUTTON_Y) { if (camera) camera_off(); else camera_on(); }
                else if (b == SDL_CONTROLLER_BUTTON_B) press_b();
                else if (b == SDL_CONTROLLER_BUTTON_BACK) { quit_robu = true; running = false; }
                else if (b == SDL_CONTROLLER_BUTTON_LEFTSHOULDER) toggle_auto("LB");
                else if (b == SDL_CONTROLLER_BUTTON_RIGHTSHOULDER) toggle_floor();
                else if (b == SDL_CONTROLLER_BUTTON_START) request_power(false);
                else if (b == SDL_CONTROLLER_BUTTON_A || b == SDL_CONTROLLER_BUTTON_GUIDE) help_shown = !help_shown;
                else {
                    printf("Gamepad button %s pressed (not used)\n",
                           SDL_GameControllerGetStringForButton((SDL_GameControllerButton)b));
                    fflush(stdout);
                }
            } else if (e.type == SDL_JOYBUTTONDOWN && pad.gc && e.jbutton.which == pad.id &&
                       !raw_button_mapped(pad.gc, e.jbutton.button)) {
                printf("Gamepad raw button %d pressed (not mapped to any gamepad button)\n",
                       e.jbutton.button);
                fflush(stdout);
            } else if (e.type == SDL_CONTROLLERBUTTONUP && e.cbutton.button == dpad_button) {
                dpad_button = -1;
            } else if (e.type == SDL_MOUSEBUTTONDOWN && e.button.button == SDL_BUTTON_LEFT) {
                int mx = e.button.x, my = e.button.y;
                int bx = ox + HELP_BTN_X, by = HELP_BTN_Y;
                if (help_shown) help_shown = false;   // a click anywhere closes help
                else if (mx >= bx && mx < bx + HELP_BTN_W && my >= by && my < by + HELP_BTN_H) help_shown = true;
            } else if (e.type == SDL_QUIT) running = false;
            else if (e.type == SDL_WINDOWEVENT && e.window.event == SDL_WINDOWEVENT_EXPOSED) exposed = true;
            else if (e.type == SDL_WINDOWEVENT && e.window.event == SDL_WINDOWEVENT_FOCUS_LOST) {
                held.clear();   // key-ups are lost without focus: stop rather than run on
            } else if (e.type == SDL_KEYDOWN) {
                SDL_Keycode k = e.key.keysym.sym;
                bool repeat = e.key.repeat;
                int d = key_direction(k);
                if (d) {
                    if (!repeat) {
                        held.erase(std::remove(held.begin(), held.end(), d), held.end());
                        held.push_back(d);
                    }
                }
                // speed and balance follow key repeat, like RCBot2 in a terminal
                else if (k == SDLK_UP)    speed = std::min(SPEED_MAX, std::max(SPEED_MIN, speed + SPEED_STEP));
                else if (k == SDLK_DOWN)  speed = std::max(SPEED_MIN, speed - SPEED_STEP);
                else if (k == SDLK_LEFT)  balance = std::min(MAX_BALANCE, balance + 1);
                else if (k == SDLK_RIGHT) balance = std::max(-MAX_BALANCE, balance - 1);
                else if (repeat) { /* ignore */ }
                else if (k >= SDLK_1 && k <= SDLK_6) speed = GEAR_PWM[k - SDLK_0];
                else if (k == SDLK_q) { balance = 0; wheel_scale = WHEEL_SCALE_MIN; }
                else if (k == SDLK_g) {
                    wheel_lock = !wheel_lock;
                    balance = 0;   // as the double press: the balance would steer the lock
                    printf("Straight lock %s\n", wheel_lock ? "on" : "off");
                    fflush(stdout);
                }
                else if (k == SDLK_SPACE || k == SDLK_m) { pan = 90; tilt = 90; follow.manual(SDL_GetTicks()); }
                else if (k == SDLK_c) { if (camera) camera_off(); else camera_on(); }
                else if (k == SDLK_v) press_b();
                else if (k == SDLK_ESCAPE) {
                    if (help_shown) help_shown = false;   // Esc closes help first, not RCBot3
                    else { quit_robu = true; running = false; }
                }
                else if (k == SDLK_h) help_shown = !help_shown;
                else if (k == SDLK_x) toggle_stats();
                else if (k == SDLK_o && !repeat) toggle_auto("o");
                else if (k == SDLK_f && !repeat) toggle_floor();
                else if (k == SDLK_r && !repeat) toggle_recording();
                else if (k == SDLK_F1) request_power(false);
                else if (k == SDLK_F2) request_power(true);
            } else if (e.type == SDL_KEYUP) {
                int d = key_direction(e.key.keysym.sym);
                if (d) held.erase(std::remove(held.begin(), held.end(), d), held.end());
            }
            have = SDL_PollEvent(&e);
        }
        Uint32 now = SDL_GetTicks();
        if (dpad_button >= 0 && now >= dpad_next) {   // D-pad held: repeat
            if (pad.held((SDL_GameControllerButton)dpad_button)) dpad(dpad_button);
            else dpad_button = -1;
            dpad_next = now + DPAD_REPEAT_MS;
        }

        // right stick: the larger axis gives the direction (with hysteresis on diagonals),
        // the push gives the speed: 300 just outside the dead zone, the set speed at full push
        double sx = pad.axis(SDL_CONTROLLER_AXIS_RIGHTX), sy = -pad.axis(SDL_CONTROLLER_AXIS_RIGHTY);
        double ax = std::fabs(sx), ay = std::fabs(sy);
        int stick_speed = 0;
        if (std::max(ax, ay) <= STICK_DEADZONE) {
            stick_dir = 0;
        } else {
            bool vertical = stick_dir == 1 || stick_dir == 4 ? ax <= ay * DRIVE_SWITCH
                          : stick_dir == 2 || stick_dir == 3 ? ay > ax * DRIVE_SWITCH
                          : ay >= ax;
            stick_dir = vertical ? (sy > 0 ? 1 : 4) : (sx < 0 ? 2 : 3);
            double curve = std::pow(stick_push(vertical ? ay : ax), DRIVE_EXPO);
            stick_speed = SPEED_MIN + 5 * (int)lround((speed - SPEED_MIN) * curve / 5);
        }
        // a held drive key wins over the stick
        int dir = !held.empty() ? held.back() : stick_dir;
        int drive_speed = held.empty() && stick_dir ? stick_speed : speed;

        // camera: moves at a steady rate while i/k/j/l are held, and with the left stick
        double dt = (now - last_frame) / 1000.0;
        last_frame = now;
        const Uint8* keys = SDL_GetKeyboardState(nullptr);
        double step = CAMERA_DEG_PER_S * dt;
        if (keys[SDL_SCANCODE_I]) tilt -= step;
        if (keys[SDL_SCANCODE_K]) tilt += step;
        if (keys[SDL_SCANCODE_J]) pan += step;   // larger pan = ROBU's left
        if (keys[SDL_SCANCODE_L]) pan -= step;
        double lx = pad.axis(SDL_CONTROLLER_AXIS_LEFTX), ly = pad.axis(SDL_CONTROLLER_AXIS_LEFTY);
        pan -= std::copysign(std::pow(stick_push(lx), CAMERA_EXPO), lx) * step;   // stick left: pan left
        tilt += std::copysign(std::pow(stick_push(ly), CAMERA_EXPO), ly) * step;  // stick up: camera up
        // the camera moved by hand: Follow Mickey's search waits a while, so as not to fight it
        if (keys[SDL_SCANCODE_I] || keys[SDL_SCANCODE_K] || keys[SDL_SCANCODE_J] || keys[SDL_SCANCODE_L] ||
            stick_push(lx) > 0 || stick_push(ly) > 0)
            follow.manual(now);
        pan = std::min(180.0, std::max(0.0, pan));
        tilt = std::min(CAMERA_TILT_DOWN_MAX, std::max(0.0, tilt));
        int ipan = (int)lround(pan), itilt = (int)lround(tilt);

        // restart or shutdown in progress, or ROBU shut down: send nothing (RCBot3 is gone)
        if (restart_armed && now - restart_armed > RESTART_CONFIRM_MS) restart_armed = 0;
        // gamepad RT pressed on its own: Follow Mickey on / off. Pressed while LT is held it starts
        // the shutdown hold below instead, and toggles nothing
        bool rt = pad.axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 0.5;
        if (rt && !rt_down && pad.axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT) <= 0.5) {
            follow.toggle(now);
            ride.event(now, "follow Mickey %s (RT)", follow.on ? "on" : "off");
            printf("Follow Mickey %s\n", follow.on ? "on: the camera follows the doll (RT again: off)" : "off");
            if (follow.on && !camera) printf("  (the camera is off: Y turns it on)\n");
            fflush(stdout);
        }
        rt_down = rt;
        // gamepad LT + RT held together for SHUTDOWN_HOLD_MS: shut ROBU down
        // (F310: digital triggers, reported as trigger axes at full travel)
        bool triggers = pad.axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT) > 0.5 &&
                        pad.axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 0.5;
        if (!triggers) {
            triggers_since = 0;
            triggers_fired = false;
        } else if (!triggers_since) {
            triggers_since = now ? now : 1;
            if (!restarting && !robu_off) {
                printf("Keep holding LT + RT to shut ROBU down\n");
                fflush(stdout);
            }
        } else if (!triggers_fired && now - triggers_since >= SHUTDOWN_HOLD_MS) {
            triggers_fired = true;
            if (!restarting && !robu_off) {
                printf("LT + RT held: shutting ROBU down\n");
                fflush(stdout);
                help_shown = false;
                power_now(true);
            }
        }
        if (restarting) {
            int st = restart->state;
            if (st == Restart::DONE || st == Restart::FAILED || st == Restart::OFF) {
                restarting = false;
                if (st == Restart::OFF) {
                    robu_off = true;
                    own_rcbot3 = false;   // nothing left on ROBU to stop
                } else if (st == Restart::DONE) {
                    if (restart->started_rcbot3) own_rcbot3 = true;
                    printf("ROBU restarted: driving again\n");
                } else if (restart->action == Restart::POWER_OFF) {
                    printf("ROBU shutdown did not happen; the remote keeps trying to reach RCBot3\n");
                } else {
                    printf("ROBU restart did not finish; the remote keeps trying to reach RCBot3\n");
                }
                fflush(stdout);
                held.clear();
            }
        }

        // send at once on a change of direction, within 20 ms on other changes (the stick's
        // speed changes continuously), else as a heartbeat
        // RCBot3 left obstacle avoidance by itself (sensor, link): the next LB starts it again
        bool link_up = last_telemetry && now - last_telemetry < LINK_TIMEOUT_MS;
        if (auto_req && link_up && robu_auto == 0 && now - auto_req_since > 1500) {
            auto_req = false;
            printf("ROBU left obstacle avoidance (see its log): back to remote control\n");
            fflush(stdout);
        }
        if (test_secs) {
            if (!camera && link_up && !test_cam_asked) { camera_on(); test_cam_asked = true; }
            if (!test_auto_at && link_up && robu_cam == 1) {
                if (!test_cam_at) test_cam_at = now;
                if (now - test_cam_at > 8000) {
                    test_auto_at = now;
                    if (!auto_req) toggle_auto("test");
                }
            }
            if (test_auto_at && !test_done) {
                if (now - test_auto_at > test_secs * 1000) {
                    if (auto_req) toggle_auto("test end");
                    test_done = now;
                } else if (!auto_req && test_restarts < 5 && now - auto_req_since > 3000) {
                    test_restarts++;   // ROBU left it by itself: again (its reason is in the log)
                    toggle_auto("test again");
                }
            }
            if (test_done && now - test_done > 1500) running = false;
        }
        // ROBU_FOLLOW=1: the camera turned on once the link is up (Follow Mickey is on from the start)
        if (follow_env_cam && !camera && link_up) { camera_on(); follow_env_cam = false; }
        bool other_changed = drive_speed != sent_speed || balance != sent_balance ||
                             ipan != sent_pan || itilt != sent_tilt || camera != sent_camera ||
                             auto_req != sent_auto || wheel_lock != sent_lock;
        if (!restarting && !robu_off && (dir != sent_dir || (other_changed && now - last_send >= CAMERA_SEND_MS) ||
            now - last_send >= HEARTBEAT_MS)) {
            last_send = now;
            char msg[80];
            // snap, a quick head for Follow Mickey (RCBot3 moves it nearly straight there); last field:
            // the straight lock
            int n = snprintf(msg, sizeof(msg), "ROBU3 %u %d %d %d %d %d 0 %d %d %d %d", ++seq, dir,
                             drive_speed, balance, ipan, itilt, camera ? 1 : 0, auto_req ? 1 : 0,
                             follow.snap() && !auto_req ? 1 : 0, wheel_lock ? 1 : 0);
            send(sock, msg, n, 0);
            ride.cmd(now, seq, dir, drive_speed, balance, ipan, itilt, camera, auto_req);
            sent_dir = dir;
            sent_speed = drive_speed;
            sent_balance = balance;
            sent_pan = ipan;
            sent_tilt = itilt;
            sent_camera = camera;
            sent_auto = auto_req;
            sent_lock = wheel_lock;
        }
        bool moving = show_video || !held.empty() || stick_dir || dpad_button >= 0 ||
                      stick_push(lx) > 0 || stick_push(ly) > 0 || keys[SDL_SCANCODE_I] ||
                      keys[SDL_SCANCODE_K] || keys[SDL_SCANCODE_J] || keys[SDL_SCANCODE_L];
        wait_ms = moving ? 4 : (int)std::max<Sint32>(1, (Sint32)HEARTBEAT_MS - (Sint32)(now - last_send));
        if (triggers_since && !triggers_fired)   // wake when the hold is long enough
            wait_ms = std::min(wait_ms, (int)std::max<Sint32>(1, (Sint32)(SHUTDOWN_HOLD_MS + 1) - (Sint32)(now - triggers_since)));

        brain_want = auto_req && !restarting && !robu_off;
        std::deque<std::string> packets;   // from the network thread (it answered telemetry already)
        {
            std::lock_guard<std::mutex> lock(net_mutex);
            packets.swap(net_queue);
        }
        for (std::string& packet : packets) {
            const char* buf = packet.c_str();
            if (!strncmp(buf, "ROBU3S ", 7)) {   // ROBU's Pi, once a second
                SysInfo si;
                int used = 0;
                if (sscanf(buf, "ROBU3S %lf %lf %lf %lf %lf %x %d %d %lf%n", &si.cpu, &si.load1,
                           &si.ram_used, &si.ram_total, &si.temp, &si.throttled, &si.wifi_dbm,
                           &si.wifi_link, &si.uptime, &used) == 9) {
                    // newer RCBot3: link speed, traffic, address, network name (rest of line)
                    char ip[48] = "";
                    int more = 0;
                    if (sscanf(buf + used, " %lf %lf %lf %47s %n", &si.wifi_mbps, &si.tx_kbps,
                               &si.rx_kbps, ip, &more) == 4) {
                        si.has_net = true;
                        si.ip = ip;
                        if (more > 0) si.ssid = buf + used + more;
                        while (!si.ssid.empty() && (si.ssid.back() == '\n' || si.ssid.back() == '\r'))
                            si.ssid.pop_back();
                    }
                    sys = si;
                    ride.system(now, si.cpu, si.temp, si.throttled, si.wifi_dbm, health.arm_mhz, health.core_v);
                    sys_rx = now;
                    stats_version++;
                }
                continue;
            }
            if (!strncmp(buf, "ROBU3H ", 7)) {   // health, once a second
                Health& h = health;
                if (sscanf(buf, "ROBU3H %lf %lf %lf %lf %lf %u %u %u %u %u", &h.arm_mhz, &h.arm_max_mhz,
                           &h.core_v, &h.sd_used, &h.sd_total, &h.pings, &h.echoes, &h.far, &h.cmd_rx,
                           &h.cmd_expected) == 10) {
                    h.has = true;
                    health_rx = now;
                    stats_version++;
                }
                continue;
            }
            if (!strncmp(buf, "ROBU3Q ", 7)) {   // ping answered
                unsigned id = 0;
                if (sscanf(buf, "ROBU3Q %u", &id) == 1 && id == ping_id && ping_sent) {
                    health.rtt_ms = (SDL_GetPerformanceCounter() - ping_sent) * 1000.0 / SDL_GetPerformanceFrequency();
                    rtt_at = now;
                    ping_sent = 0;
                    stats_version++;
                }
                continue;
            }
            int cam = 0, stalled = 0, autostate = 0, hpan = -1, htilt = -1, done_goal = -1, done_why = 0;
            unsigned hstill = 0, rms = 0, pings = 0, ping_t = 0;
            double wl = -1, wr = -1, reading = -1;
            unsigned ts = 0;
            long el = -1, er = -1;
            int lock_state = 0;
            double lock_edges = 0;
            int got = sscanf(buf, "ROBU3T %d %d %d %lf %d %lf %lf %u %ld %ld %d %d %d %d %u %u %u %lf %u %d %d %d %lf", &robu_dir,
                             &robu_left, &robu_right, &robu_dist, &cam, &wl, &wr, &ts, &el, &er, &stalled, &autostate,
                             &hpan, &htilt, &hstill, &rms, &pings, &reading, &ping_t, &done_goal, &done_why,
                             &lock_state, &lock_edges);
            if (got >= 4) {
                robu_lock = got >= 23 ? lock_state : 0;   // older RCBot3: no lock
                robu_lock_edges = got >= 23 ? lock_edges : 0;
            }
            if (got >= 4) {
                last_telemetry = now;
                robu_cam = got >= 5 ? cam : 0;
                wheel_left = got >= 7 ? wl : -1;
                wheel_right = got >= 7 ? wr : -1;
                wheel_scale = std::max(wheel_scale, 1.2 * std::max(wl, wr));
                robu_auto = brain_code;   // obstacle avoidance runs here now (ROBU's field: steps arriving)
                if (robu_dir >= 2) body_moved_at = now;
                robu_pan = got >= 15 ? hpan : -1;
                robu_tilt = got >= 15 ? htilt : -1;
                robu_still = got >= 15 ? hstill : 0;
                robu_still_at = now;
                follow.head(now, robu_pan, robu_tilt);   // Follow Mickey: where the head was, frame by frame
                ride.tele(now, robu_dir, robu_left, robu_right, robu_dist, robu_cam, wheel_left, wheel_right,
                          got >= 11 ? el : -1, got >= 11 ? er : -1, got >= 11 ? stalled : 0, robu_auto, robu_pan,
                          robu_tilt, robu_still, rms, pings, reading, ping_t, done_goal, done_why);
                if (got >= 11) {   // newer RCBot3: numbered, odometer, stall
                    if (!tseq_counting || ts <= tseq_newest) {   // first, or RCBot3 restarted
                        tseq_first = ts;
                        tseq_rx = 0;
                        tseq_counting = true;
                        tseq_window = now;
                    }
                    tseq_rx++;
                    tseq_newest = ts;
                    if (health.stalled != stalled || health.edges_l != el || health.edges_r != er) stats_version++;
                    health.edges_l = el;
                    health.edges_r = er;
                    health.stalled = stalled;
                }
            }
        }
        bool link = last_telemetry && now - last_telemetry < LINK_TIMEOUT_MS;
        // loss from ROBU: telemetry received against its numbers, each second
        if (tseq_counting && now - tseq_window >= 1000) {
            health.down_rx = tseq_rx;
            health.down_expected = tseq_newest + 1 - tseq_first;
            tseq_first = tseq_newest + 1;
            tseq_rx = 0;
            tseq_window = now;
            stats_version++;
        }
        if (!link) {
            tseq_counting = false;
            health.down_expected = 0;
            health.stalled = 0;
        }
        if (health.has && now - health_rx > SYSTEM_STALE_MS) { health.has = false; stats_version++; }
        if (health.rtt_ms >= 0 && now - rtt_at > 3 * PING_MS) { health.rtt_ms = -1; stats_version++; }
        if (ride.on() && now - ride_flushed >= 1000) { ride.flush(); ride_flushed = now; }
        // round-trip delay: a ping each second, answered by RCBot3 at once
        if (!restarting && !robu_off && now - last_ping >= PING_MS) {
            last_ping = now;
            char msg[32];
            int n = snprintf(msg, sizeof(msg), "ROBU3P %u", ++ping_id);
            ping_sent = SDL_GetPerformanceCounter();
            send(sock, msg, n, 0);
        }

        // newest video frame, with the newest detections drawn on it
        bool new_frame = false;
        if (show_video) {
            cv::Mat frame;
            if (video.latest(frame, shown)) {
                new_frame = true;
                video_waiting = false;
                char info[96];
                frame_w = frame.cols;
                frame_h = frame.rows;
                video_found.clear();
                zoom_shown = cv::Rect();
                // objects are found while their boxes are shown, and while the floor camera works
                // (their feet place obstacles): only with neither does detection pause
                if (detecting) detection.enabled = overlay == 0 || overlay == 2 || floor_on || follow.on;
                if (detecting && detection.enabled) {
                    double ms;
                    std::vector<Detection> follow_found;   // the whole frame's boxes and the magnified look's
                    {
                        std::lock_guard<std::mutex> lock(detection.mutex);
                        video_found = detection.found;
                        ms = detection.ms;
                        if (detection.mickey_done) {   // the Mickey model's boxes alone: it knows the doll
                            follow_found = detection.zoom_found;
                        } else {
                            follow_found = video_found;
                            follow_found.insert(follow_found.end(), detection.zoom_found.begin(),
                                                detection.zoom_found.end());
                        }
                        zoom_shown = detection.zoom_done;
                    }
                    snprintf(info, sizeof(info), "video %.0f fps    detection %.0f ms    %zu objects",
                             video.fps(), ms, video_found.size());
                    // Follow Mickey: turn the camera toward the doll (sent with the next command).
                    // Not during obstacle avoidance: the avoider owns the head then
                    cv::Rect zr;
                    bool zoom = false;
                    if (!auto_req && !robu_auto) {
                        follow.update(follow_found, frame_w, frame_h, floor_cal.f, now, pan, tilt,
                                      CAMERA_TILT_DOWN_MAX);
                        follow.frame(frame, now);   // does the picture turn with the head? (servo power)
                        zoom = follow.zoom(now, frame_w, frame_h, floor_cal.f, zr);
                    }
                    {
                        std::lock_guard<std::mutex> lock(detection.mutex);
                        detection.zoom_on = zoom;
                        detection.zoom_roi = zr;
                        detection.mickey_on = follow.on && !auto_req && !robu_auto;
                    }
                } else {
                    snprintf(info, sizeof(info), "video %.0f fps", video.fps());
                }
                video_info = info;   // drawn at the top, over the video
                video_info += std::string("    overlay: ") + OVERLAY_NAME[overlay];
                std::string fs = follow.status(now, camera, auto_req || robu_auto);
                if (!fs.empty()) video_info += "    " + fs;
                upload(frame);
                // floor camera: where the floor ends; learn the calibration; send the distances
                floor_res = FloorResult();
                if (floor_on) {
                    bool telemetry_fresh = link && robu_pan >= 0 && now - robu_still_at < 300;
                    bool level = telemetry_fresh && std::abs(robu_tilt - 90) <= 1;
                    bool ahead = level && std::abs(robu_pan - 90) <= 1;
                    unsigned still = telemetry_fresh ? robu_still + (now - robu_still_at) : 0;
                    // the ultrasonic sensor sits on the head with the camera: with the head level and
                    // still (any pan) its distance tells the floor camera what is floor (to learn its
                    // surfaces from) and checks the edges it finds; detected objects place their feet
                    FloorHints hints;
                    bool sonar_ok = level && still >= 300 && robu_dist >= 25 && robu_dist <= 250;
                    hints.floor_ahead = level && still >= 300 && robu_dist >= 60;
                    if (sonar_ok && floor_cal.ok()) {
                        hints.floor_below = floor_cal.row_at(robu_dist);
                        hints.sonar_cm = robu_dist;
                    }
                    for (const Detection& d : video_found) hints.objects.push_back({d.box, d.score, class_name(d)});
                    floor_res = floorv.analyse(frame, floor_cal, hints);
                    floor_sonar = hints.sonar_cm;
                    floor_objects = (int)hints.objects.size();
                    // calibration: ROBU and its head still, something 25-200 cm ahead
                    bool stopped = robu_dir == 0 && wheel_left <= 1 && wheel_right <= 1;
                    if (ahead && still >= 500 && stopped && robu_dist >= 25 && robu_dist <= 200 &&
                        now - floor_sample_at >= 400 &&
                        (std::fabs(robu_dist - floor_sample_d) >= 3 || now - floor_sample_at >= 3000)) {
                        double row = floor_row_ahead(floor_res, floor_cal);
                        if (row > 0) {
                            floor_sample_at = now;
                            floor_sample_d = robu_dist;
                            ride.event(now, "floor calibration sample: row %.1f at %.0f cm", row, robu_dist);
                            bool was_ok = floor_cal.ok();
                            if (floor_calib.add(row, robu_dist, floor_cal)) {
                                printf("Floor camera %s%s\n", floor_calib.status(floor_cal).c_str(),
                                       was_ok ? "" : ": sending its distances to ROBU");
                                fflush(stdout);
                            }
                        }
                    }
                    // the camera still learning: obstacle avoidance holds the head ahead at each stop
                    // for it (the samples above), so it is soon calibrated and seeing for the avoider
                    {
                        std::lock_guard<std::mutex> lock(av_mutex);
                        avoider.camera_learning(robu_clock + (now - robu_clock_at), !floor_cal.ok());
                    }
                    // to obstacle avoidance (here): only from a head held still and level, ROBU not
                    // turning or backing up (the frame is about 0.2 s old when it is analysed)
                    if (floor_cal.ok() && floor_res.valid) {
                        std::lock_guard<std::mutex> lock(av_mutex);
                        if (avoider.on()) {
                            unsigned rnow = robu_clock + (now - robu_clock_at);
                            avoider.vision_seen(rnow);
                            if (level && still >= (unsigned)VISION_STILL_MS && now - body_moved_at >= (unsigned)VISION_STILL_MS) {
                                double ang[64], rng[64];
                                int nv = 0;
                                for (const FloorColumn& c : floor_res.cols) {
                                    if (nv >= 64) break;
                                    ang[nv] = c.angle;
                                    rng[nv++] = c.range;
                                }
                                avoider.vision(rnow, robu_pan, ang, rng, nv);
                            }
                        }
                    }
                    double nearest = -1;
                    for (const FloorColumn& c : floor_res.cols)
                        if (c.range > 0 && (nearest < 0 || c.range < nearest)) nearest = c.range;
                    char ft[96];
                    if (!floor_res.valid)
                        snprintf(ft, sizeof(ft), "    floor: not seen yet (needs room ahead)");
                    else if (!floor_cal.ok())
                        snprintf(ft, sizeof(ft), "    floor: calibrating (%d samples)", floor_calib.count());
                    else if (nearest > 0)
                        snprintf(ft, sizeof(ft), "    floor: nearest %.0f cm", nearest);
                    else
                        snprintf(ft, sizeof(ft), "    floor: clear");
                    video_info += ft;
                }
                // camera health: brightness and motion from an 80 x 60 grey copy (~0.1 ms)
                cv::Mat small, grey;
                cv::resize(frame, small, cv::Size(80, 60), 0, 0, cv::INTER_AREA);
                cv::cvtColor(small, grey, cv::COLOR_BGR2GRAY);
                double light = cv::mean(grey)[0] / 255;
                if (ride.on()) {   // the frame (now and then) and what the floor camera made of it
                    std::string fname = ride.frame(now, frame);
                    std::string rows, ranges, blocked, verified;
                    double nearest = -1;
                    for (const FloorColumn& c : floor_res.cols) {
                        verified += verified.empty() ? "" : ";";
                        verified += std::to_string(c.verified);
                        char v[24];
                        snprintf(v, sizeof(v), "%s%.0f", rows.empty() ? "" : ";", c.row);
                        rows += v;
                        snprintf(v, sizeof(v), "%s%.0f", ranges.empty() ? "" : ";", c.range);
                        ranges += v;
                        blocked += blocked.empty() ? (c.blocked ? "1" : "0") : (c.blocked ? ";1" : ";0");
                        if (c.range > 0 && (nearest < 0 || c.range < nearest)) nearest = c.range;
                    }
                    bool learning = floor_on && robu_pan >= 0 && std::abs(robu_tilt - 90) <= 1 && robu_dist >= 60;
                    ride.floor(now, fname, light, floor_res.valid, learning, floor_cal.ok(), floor_cal.horizon,
                               floor_cal.k, nearest, floor_res.ms, floor_on ? floor_sonar : -1,
                               floor_on ? floor_objects : 0, floorv.surfaces(), rows, ranges, blocked, verified);
                }
                double motion = -1;
                if (small_prev.size() == grey.size()) {
                    cv::Mat d;
                    cv::absdiff(grey, small_prev, d);
                    motion = cv::mean(d)[0] / 255;
                }
                small_prev = grey;
                // smoothed, so the panel does not flicker
                health.light = health.light < 0 ? light : 0.9 * health.light + 0.1 * light;
                if (motion >= 0) health.motion = health.motion < 0 ? motion : 0.8 * health.motion + 0.2 * motion;
            }
        }
        // redraw only when something shown changed (idle redraws cost ~25% of a core)
        bool sys_ok = sys_rx && now - sys_rx < SYSTEM_STALE_MS;
        // camera: fps and frames dropped, each second
        health.cam_on = show_video && camera && !video_waiting;
        if (now - cam_window >= 1000) {
            uint64_t sk = show_video ? video.skipped() : 0;
            health.drops_s = cam_window && sk >= skipped_before ? (sk - skipped_before) * 1000.0 / (now - cam_window) : 0;
            health.fps = show_video ? video.fps() : 0;
            skipped_before = sk;
            cam_window = now;
            stats_version++;
        }
        if (!health.cam_on) { health.light = -1; health.motion = -1; small_prev.release(); }
        char shown_now[320];
        snprintf(shown_now, sizeof(shown_now), "%u %d %d %d %d %d %d %d %d %x %d %d "
                 "%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d",
                 stats_on ? stats_version : 0u, (int)help_shown, (int)stats_on, (int)sys_ok, (int)lround(sys.cpu), (int)sys.ram_used,
                 (int)lround(sys.temp * 10), sys.wifi_dbm, (int)(sys.uptime / 60), sys.throttled,
                 restarting ? (int)restart->state : robu_off ? 99 : 0,
                 restart_armed ? (armed_shutdown ? 2 : 1) : (triggers_since && !triggers_fired && !restarting && !robu_off) ? 3 : 0,
                 dir, speed, drive_speed, (int)held.empty(), stick_dir != 0, balance, (int)link,
                 link ? (int)robu_dist : -2, robu_dir, robu_left, robu_right, ipan, itilt,
                 (int)camera, robu_cam, pad.gc != nullptr, (int)show_video,
                 link ? (int)lround(wheel_left * 10) : -9, link ? (int)lround(wheel_right * 10) : -9);
        snprintf(shown_now + strlen(shown_now), sizeof(shown_now) - strlen(shown_now), " a%d%d k%d%d%d",
                 robu_auto, (int)auto_req, (int)wheel_lock, robu_lock, (int)lround(robu_lock_edges));
        bool changed = exposed || strcmp(shown_now, last_shown) != 0;
        if (!new_frame && (now - last_render < RENDER_MS || (!changed && now - last_render < REDRAW_MS)))
            continue;
        last_render = now;
        exposed = false;
        strcpy(last_shown, shown_now);

        // window title carries the text
        char bal[40];
        if (balance == 0) snprintf(bal, sizeof(bal), "equal");
        else snprintf(bal, sizeof(bal), "%s +%d", balance > 0 ? "left" : "right", std::abs(balance) * BALANCE_POINTS);
        // the straight lock: asked for here; "?" until ROBU's telemetry says it has it
        if (wheel_lock) strncat(bal, link && robu_lock ? " +lock" : " +lock?", sizeof(bal) - strlen(bal) - 1);
        const char* cam_text = !camera || !link ? "" : robu_cam == 1 ? "  camera on"
                               : robu_cam == 2 ? "  camera NOT running on ROBU" : "  camera off";
        bool stick_driving = held.empty() && stick_dir;
        char spd[32];   // the stick's speed while it drives, of the set speed
        if (stick_driving) snprintf(spd, sizeof(spd), "%d of %d", drive_speed, speed);
        else snprintf(spd, sizeof(spd), "%d", speed);
        char title[200];
        if (restarting)
            snprintf(title, sizeof(title), "ROBU remote - %s ROBU: %s",
                     restart->action == Restart::POWER_OFF ? "shutting down" : "restarting",
                     Restart::text(restart->state));
        else if (robu_off)
            snprintf(title, sizeof(title), "ROBU remote - ROBU is shut down (F1 / Start twice reconnects once it is on)");
        else if (triggers_since && !triggers_fired)
            snprintf(title, sizeof(title), "ROBU remote - keep holding LT + RT to SHUT DOWN ROBU");
        else if (restart_armed)
            snprintf(title, sizeof(title), armed_shutdown ? "ROBU remote - press F2 again to SHUT DOWN ROBU"
                                                          : "ROBU remote - press F1 / Start again to restart ROBU");
        else if (!link)
            snprintf(title, sizeof(title), "ROBU remote - no reply from %s - speed %s, balance %s",
                     host, spd, bal);
        else if (robu_auto) {
            static const char* AUTO_TEXT[6] = {"", "driving", "obstacle: stopping", "scanning for open space",
                                               "turning", "backing up"};
            snprintf(title, sizeof(title), "ROBU AVOIDING OBSTACLES: %s  obstacle %s  (LB / o: back to remote control)",
                     AUTO_TEXT[robu_auto >= 1 && robu_auto <= 5 ? robu_auto : 1],
                     robu_dist < 0 ? "none" : (std::to_string((int)robu_dist) + " cm").c_str());
        } else if (auto_req)
            snprintf(title, sizeof(title), "ROBU remote - starting obstacle avoidance...");
        else
            snprintf(title, sizeof(title), "ROBU %s  speed %s  balance %s  (L %d R %d)  obstacle %s%s",
                     DIR_NAME[(robu_dir >= 0 && robu_dir <= 4) ? robu_dir : 0], spd, bal,
                     robu_left, robu_right,
                     robu_dist < 0 ? "none" : (std::to_string((int)robu_dist) + " cm").c_str(),
                     cam_text);
        if (link && !robu_auto && robu_lock == 2) {
            char lk[48];
            snprintf(lk, sizeof(lk), "  straight lock %+.0f deg", -robu_lock_edges * 2.2);
            strncat(title, lk, sizeof(title) - strlen(title) - 1);
        }
        if (ride.on()) strncat(title, "   [REC]", sizeof(title) - strlen(title) - 1);
        if (strcmp(title, last_title) != 0) {
            SDL_SetWindowTitle(win, title);
            strcpy(last_title, title);
        }

        // drawing in window coordinates, at the display's pixel density (2 on a Retina
        // screen): video with its overlays, then the panel: direction pad with link light,
        // speed bar, balance bar, obstacle distance bar, camera box, gamepad light, labels
        int out_w = 0, out_h = 0, lw = 0, lh = 0;
        SDL_GetRendererOutputSize(ren, &out_w, &out_h);
        SDL_GetWindowSize(win, &lw, &lh);
        double k = lw > 0 && out_w > 0 ? std::max(1.0, std::min(3.0, (double)out_w / lw)) : 1.0;
        SDL_RenderSetScale(ren, (float)k, (float)k);
        char kk[16];
        snprintf(kk, sizeof(kk), "%.2f|", k);
        fill(ren, 0, 0, win_w, win_h, 248, 249, 250);
        if (show_video) {
            if (tex && !video_waiting) {
                SDL_Rect dst = {0, 0, vid_w, vid_h};
                SDL_RenderCopy(ren, tex, nullptr, &dst);
                // detection boxes and labels, drawn here so the labels are sharp at any size
                double sx = (double)vid_w / std::max(1, frame_w), sy = (double)vid_h / std::max(1, frame_h);
                for (const Detection& d : video_found) {
                    if (overlay != 0 && overlay != 2) break;   // found for the floor camera only
                    int x = (int)lround(d.box.x * sx), y = (int)lround(d.box.y * sy);
                    int w = (int)lround(d.box.width * sx), h = (int)lround(d.box.height * sy);
                    for (int t = 0; t < 2; t++) {
                        SDL_SetRenderDrawColor(ren, 40, 210, 90, 255);
                        SDL_Rect r = {x + t, y + t, w - 2 * t, h - 2 * t};
                        SDL_RenderDrawRect(ren, &r);
                    }
                    char name[48];
                    snprintf(name, sizeof(name), "%s  %.0f%%", class_name(d), d.score * 100);
                    Canvas c;
                    c.reset(1, 1, k, cv::Scalar(90, 210, 40), false);
                    int tw = (int)ceil(c.width(name, 13, true)) + 10;
                    c.reset(tw, 19, k, cv::Scalar(90, 210, 40), false);
                    c.text(name, 5, 14, 13, cv::Scalar(20, 30, 20), true);
                    SDL_Texture* lt = to_texture(ren, nullptr, c.m);
                    if (lt) {
                        SDL_Rect r = {x, std::max(0, y - 19), tw, 19};
                        SDL_RenderCopy(ren, lt, nullptr, &r);
                        SDL_DestroyTexture(lt);
                    }
                }
                // Follow Mickey: the doll's last 2 s as seen from the head now (orange trail) and where
                // the tracker expects it in this frame (orange cross), even while it is hidden
                cv::Point2d expected;
                std::vector<cv::Point2d> path;
                if (follow.on && zoom_shown.area() > 0) {   // where the magnified look was (faint)
                    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
                    SDL_SetRenderDrawColor(ren, 255, 150, 30, 90);
                    SDL_Rect zr = {(int)lround(zoom_shown.x * sx), (int)lround(zoom_shown.y * sy),
                                   (int)lround(zoom_shown.width * sx), (int)lround(zoom_shown.height * sy)};
                    SDL_RenderDrawRect(ren, &zr);
                }
                if (follow.overlay(now, frame_w, frame_h, floor_cal.f, expected, path)) {
                    SDL_SetRenderDrawColor(ren, 255, 150, 30, 255);
                    for (size_t i = 1; i < path.size(); i++)
                        SDL_RenderDrawLine(ren, (int)lround(path[i - 1].x * sx), (int)lround(path[i - 1].y * sy),
                                           (int)lround(path[i].x * sx), (int)lround(path[i].y * sy));
                    int ex = (int)lround(expected.x * sx), ey = (int)lround(expected.y * sy);
                    for (int t = -1; t <= 1; t++) {
                        SDL_RenderDrawLine(ren, ex - 12, ey + t, ex + 12, ey + t);
                        SDL_RenderDrawLine(ren, ex + t, ey - 12, ex + t, ey + 12);
                    }
                }
                // floor boundary: green when calibrated (ROBU uses it), yellow while learning;
                // red marks: no floor at the bottom (something very close)
                bool show_floor = overlay == 1 || overlay == 2;
                if (floor_res.valid && show_floor) {
                    if (floor_cal.ok()) {   // the horizon, faint: the floor ends below it
                        SDL_SetRenderDrawColor(ren, 255, 255, 255, 70);
                        SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
                        int hy = (int)lround(floor_cal.horizon * sy);
                        for (int x = 0; x < vid_w; x += 12) SDL_RenderDrawLine(ren, x, hy, x + 6, hy);
                        SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);
                    }
                    if (floor_cal.ok()) SDL_SetRenderDrawColor(ren, 60, 230, 90, 255);
                    else SDL_SetRenderDrawColor(ren, 250, 210, 40, 255);
                    const std::vector<FloorColumn>& fc = floor_res.cols;
                    for (size_t i = 0; i + 1 < fc.size(); i++) {
                        if (fc[i].row < 0 || fc[i + 1].row < 0) continue;
                        bool flat = fc[i].verified < 0 || fc[i + 1].verified < 0;
                        if (flat) SDL_SetRenderDrawColor(ren, 150, 150, 150, 255);
                        else if (floor_cal.ok()) SDL_SetRenderDrawColor(ren, 60, 230, 90, 255);
                        else SDL_SetRenderDrawColor(ren, 250, 210, 40, 255);
                        for (int t = 0; t < 2; t++)
                            SDL_RenderDrawLine(ren, (int)lround(fc[i].x * sx), (int)lround(fc[i].row * sy) - t,
                                               (int)lround(fc[i + 1].x * sx), (int)lround(fc[i + 1].row * sy) - t);
                    }
                    for (const FloorColumn& c : fc) {
                        if (c.row < 0) continue;
                        if (c.verified < 0) SDL_SetRenderDrawColor(ren, 150, 150, 150, 255);   // flat: the sensor hears nothing
                        else if (c.blocked) SDL_SetRenderDrawColor(ren, 240, 60, 50, 255);
                        else if (c.verified > 0) SDL_SetRenderDrawColor(ren, 40, 200, 255, 255);   // the sensor agrees
                        else if (floor_cal.ok()) SDL_SetRenderDrawColor(ren, 60, 230, 90, 255);
                        else SDL_SetRenderDrawColor(ren, 250, 210, 40, 255);
                        SDL_Rect r = {(int)lround(c.x * sx) - 2, (int)lround(c.row * sy) - 3, 5, 5};
                        SDL_RenderFillRect(ren, &r);
                    }
                    // distances (cm) at a few strips, and at the nearest (highlighted)
                    int nearest = -1;
                    for (size_t i = 0; i < fc.size(); i++)
                        if (fc[i].range > 0 && (nearest < 0 || fc[i].range < fc[nearest].range)) nearest = (int)i;
                    for (size_t i = 0; i < fc.size(); i++) {
                        bool is_near = (int)i == nearest;
                        if (fc[i].range <= 0 || (!is_near && i % 8 != 4)) continue;
                        char d[16];
                        snprintf(d, sizeof(d), "%.0f", fc[i].range);
                        cv::Scalar bg = is_near ? cv::Scalar(50, 60, 240) : cv::Scalar(40, 40, 40);
                        Canvas c;
                        c.reset(1, 1, k, bg, false);
                        int tw = (int)ceil(c.width(d, 11, true)) + 8;
                        c.reset(tw, 16, k, bg, false);
                        c.text(d, 4, 12, 11, cv::Scalar(255, 255, 255), true);
                        SDL_Texture* lt = to_texture(ren, nullptr, c.m);
                        if (lt) {
                            SDL_Rect r = {(int)lround(fc[i].x * sx) - tw / 2, std::max(0, (int)lround(fc[i].row * sy) - 22), tw, 16};
                            SDL_RenderCopy(ren, lt, nullptr, &r);
                            SDL_DestroyTexture(lt);
                        }
                    }
                }
                if (!video_info.empty()) {   // fps and detection time, top left
                    if (info_t.stale(kk + video_info)) {
                        info_t.c.reset(1, 1, k, cv::Scalar(255, 255, 255, 0), true);
                        int tw = (int)ceil(info_t.c.width(video_info, 12)) + 16;
                        info_t.c.reset(tw, 22, k, cv::Scalar(20, 18, 16, 140), true);
                        info_t.c.text(video_info, 8, 15, 12, cv::Scalar(255, 255, 255, 255));
                        info_t.upload(ren);
                    }
                    info_t.draw(ren, 8, 8, info_t.c.m.cols / k, 22);
                }
            } else {   // dark until the first frame
                fill(ren, 0, 0, vid_w, vid_h, 33, 37, 41);
                if (waiting_t.stale(kk)) {
                    waiting_t.c.reset(300, 30, k, cv::Scalar(41, 37, 33), false);
                    waiting_t.c.text("Waiting for ROBU's camera...", 0, 20, 17, cv::Scalar(200, 200, 200));
                    waiting_t.upload(ren);
                }
                waiting_t.draw(ren, vid_w / 2 - 110, vid_h / 2 - 15, 300, 30);
            }
            // telemetry and wheel speeds over the bottom of the video, translucent
            char hk[160];
            snprintf(hk, sizeof(hk), "%s%d %d %d %d %d %d %d %d %d", kk, health.stalled, vid_w, (int)link, robu_dir,
                     robu_left, robu_right, (int)lround(robu_dist), link ? (int)lround(wheel_left * 10) : -9,
                     link ? (int)lround(wheel_right * 10) : -9);
            if (hud_t.stale(std::string(hk) + " " + std::to_string((int)wheel_scale))) {
                hud_t.c.reset(vid_w, HUD_H, k, cv::Scalar(0, 0, 0, 0), true);
                draw_hud(hud_t.c, vid_w, link, robu_dir, robu_left, robu_right, robu_dist,
                         link ? wheel_left : -1, link ? wheel_right : -1, wheel_scale, link ? health.stalled : 0);
                hud_t.upload(ren);
            }
            hud_t.draw(ren, 0, vid_h - HUD_H, vid_w, HUD_H);
        }
        // direction pad: what the controls ask for, or what ROBU does while it avoids obstacles
        // (centre light: green link, red none, purple obstacle avoidance)
        int shown_dir = link && robu_auto ? robu_dir : dir;
        triangle(ren, ox + 110, 40, ox + 75, 95, ox + 145, 95, shown_dir == 1);     // forward
        triangle(ren, ox + 110, 260, ox + 75, 205, ox + 145, 205, shown_dir == 4);  // backward
        triangle(ren, ox + 20, 150, ox + 75, 115, ox + 75, 185, shown_dir == 2);    // left
        triangle(ren, ox + 200, 150, ox + 145, 115, ox + 145, 185, shown_dir == 3); // right
        if (link && robu_auto) fill(ren, ox + 92, 132, 36, 36, 123, 44, 191);
        else fill(ren, ox + 92, 132, 36, 36, link ? 43 : 201, link ? 138 : 42, link ? 62 : 42);
        fill(ren, ox + 240, 30, 190, 16, 222, 226, 230);            // speed 300-500
        if (stick_driving) {   // set speed pale, the stick's speed over it
            fill(ren, ox + 240, 30, (speed - SPEED_MIN) * 190 / (SPEED_MAX - SPEED_MIN) + 4, 16, 165, 201, 239);
            fill(ren, ox + 240, 30, (std::min(drive_speed, SPEED_MAX) - SPEED_MIN) * 190 / (SPEED_MAX - SPEED_MIN) + 4, 16, 28, 126, 214);
        } else {
            fill(ren, ox + 240, 30, (speed - SPEED_MIN) * 190 / (SPEED_MAX - SPEED_MIN) + 4, 16, 28, 126, 214);
        }
        fill(ren, ox + 240, 70, 190, 16, 222, 226, 230);            // balance: left of centre = left wheel
        fill(ren, ox + 334, 66, 2, 24, 134, 142, 150);
        int bal_w = std::abs(balance) * 94 / MAX_BALANCE;           // half the bar at the limit
        if (balance > 0) fill(ren, ox + 335 - bal_w, 70, bal_w, 16, 232, 89, 12);
        if (balance < 0) fill(ren, ox + 335, 70, bal_w, 16, 166, 118, 10);
        fill(ren, ox + 240, 110, 190, 16, 222, 226, 230);           // obstacle distance, 0-200 cm
        if (link && robu_dist >= 0) {
            int w = (int)std::min(190.0, robu_dist / 200.0 * 190);
            bool close_by = robu_dist < 25;
            fill(ren, ox + 240, 110, w, 16, close_by ? 201 : 28, close_by ? 42 : 126, close_by ? 42 : 214);
        }
        // camera: pan across (0-180), tilt down the box from straight up (0) to its lowest
        // (CAMERA_TILT_DOWN_MAX, the box's bottom edge, drawn darker); a line where it looks level
        fill(ren, ox + 240, 150, 190, 120, 222, 226, 230);
        int level_y = 150 + 5 + (int)lround(90 * 110 / CAMERA_TILT_DOWN_MAX);
        fill(ren, ox + 240, level_y, 190, 1, 160, 168, 176);
        fill(ren, ox + 240, 267, 190, 3, 134, 142, 150);
        fill(ren, ox + 240 + (int)((180 - pan) * 180 / 180),
             150 + (int)lround(std::min(tilt, CAMERA_TILT_DOWN_MAX) * 110 / CAMERA_TILT_DOWN_MAX), 10, 10, 123, 44, 191);
        if (camera) {   // camera light: green streaming, amber asked for but not running, grey no link
            bool on = link && robu_cam == 1, failed = link && robu_cam == 2;
            fill(ren, ox + 416, 256, 10, 10, on ? 43 : failed ? 240 : 173, on ? 138 : failed ? 140 : 181,
                 on ? 62 : failed ? 0 : 189);
        }
        // gamepad light: blue connected, grey none
        fill(ren, ox + 20, 276, 10, 10, pad.gc ? 28 : 206, pad.gc ? 126 : 212, pad.gc ? 214 : 218);

        // labels for the bars, the lights and the Help button
        {
            int mode = link && robu_auto ? 2 : auto_req ? 1 : 0;
            std::string obstacle = !link ? "--" : robu_dist < 0 ? "none" : std::to_string((int)lround(robu_dist)) + " cm";
            std::string pk = std::string(kk) + spd + "|" + bal + "|" + obstacle + "|" + std::to_string(ipan) + "|" +
                             std::to_string(itilt) + "|" + std::to_string(pad.gc != nullptr) + std::to_string((int)link) +
                             std::to_string(mode);
            if (panel_t.stale(pk)) {
                panel_t.c.reset(PANEL_W, WHEELS_Y, k, with_alpha(INK, 0), true);
                draw_panel_text(panel_t.c, spd, bal, obstacle, ipan, itilt, pad.gc != nullptr, link, mode);
                panel_t.upload(ren);
            }
            panel_t.draw(ren, ox, 0, PANEL_W, WHEELS_Y);
            if (help_btn_t.stale(kk)) {
                Canvas& b = help_btn_t.c;
                b.reset(HELP_BTN_W, HELP_BTN_H, k, BLUE, false);
                b.text("Help", (HELP_BTN_W - b.width("Help", 13, true)) / 2, 15.5, 13, cv::Scalar(255, 255, 255), true);
                help_btn_t.upload(ren);
            }
            help_btn_t.draw(ren, ox + HELP_BTN_X, HELP_BTN_Y, HELP_BTN_W, HELP_BTN_H);
        }

        // wheel speeds below the controls when there is no video to draw them on
        if (!show_video) {
            char wk[64];
            snprintf(wk, sizeof(wk), "%s%d %d %d %d", kk, (int)link, link ? (int)lround(wheel_left * 10) : -9,
                     link ? (int)lround(wheel_right * 10) : -9, (int)wheel_scale);
            if (wheels_t.stale(wk)) {
                wheels_t.c.reset(PANEL_W, WHEELS_H, k, cv::Scalar(250, 249, 248), false);
                draw_wheels(wheels_t.c, link, wheel_left, wheel_right, wheel_scale);
                wheels_t.upload(ren);
            }
            wheels_t.draw(ren, ox, WHEELS_Y, PANEL_W, WHEELS_H);
        }
        if (stats_on) {   // ROBU's Pi, the link, the sensors
            char sk[64];
            snprintf(sk, sizeof(sk), "%s%u %d %d", kk, stats_version, (int)(link && sys_ok), (int)link);
            if (stats_t.stale(sk)) {
                stats_t.c.reset(PANEL_W, STATS_H, k, cv::Scalar(250, 249, 248), false);
                draw_stats(stats_t.c, link && sys_ok, sys, health, link);
                stats_t.upload(ren);
            }
            stats_t.draw(ren, ox, WHEELS_Y + (show_video ? 0 : WHEELS_H), PANEL_W, STATS_H);
        }
        if (help_shown) {   // over everything; drawn again only when the window changes
            char hk[48];
            snprintf(hk, sizeof(hk), "%s%dx%d", kk, win_w, win_h);
            if (help_t.stale(hk)) {
                help_t.c.reset(win_w, win_h, k, cv::Scalar(0, 0, 0, 0), true);
                draw_help(help_t.c, win_w, win_h);
                help_t.upload(ren);
            }
            help_t.draw(ren, 0, 0, win_w, win_h);
        }
        SDL_RenderPresent(ren);
    }

    // stop ROBU at once (and quit RCBot3 on Esc, or always if this remote started it)
    // rather than waiting for its watchdog; camera 0 tells RCBot3 to stop streaming
    if (own_rcbot3) quit_robu = true;
    for (int i = 0; i < (robu_off ? 0 : 3); i++) {
        char msg[80];
        int n = snprintf(msg, sizeof(msg), "ROBU3 %u 0 %d %d %d %d %d 0", ++seq, speed, balance,
                         (int)lround(pan), (int)lround(tilt), quit_robu ? 1 : 0);
        send(sock, msg, n, 0);
    }
    net_run = false;
    net.join();
    close(sock);
    ride.stop();
    detection.stop();
    video.stop();
    if (tex) SDL_DestroyTexture(tex);
    for (CachedTexture* t : {&hud_t, &stats_t, &help_t, &help_btn_t, &wheels_t, &panel_t, &info_t, &waiting_t})
        t->destroy();
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    printf(quit_robu ? "RCBot3 told to quit. Remote closed.\n" : "Remote closed.\n");
    return 0;
}
