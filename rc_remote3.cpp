// rc_remote3: drive ROBU (RCBot3) from a small window on the controller computer, and
// watch its camera with object detection in the same window.
//
// Unlike a terminal, the window gets real key-down and key-up events, so ROBU drives
// while a key is held and stops when it is released. Every change (a key pressed or
// released, speed, balance, camera) is sent at once, and the full state is repeated 20
// times a second; RCBot3 stops by itself if those packets stop arriving.
//
//   Here:     make RC_REMOTE3 && ./rc_remote3.exe [host] [port]    (defaults 192.168.1.11 9100)
//
// At start the remote asks "Connect with ROBU? (y/n)". On y it starts RCBot3.exe on ROBU
// over ssh (root@host, passwordless, in /root/AutoBot18; built first if needed) and waits
// until it is listening. If RCBot3 is already running it just connects. It refuses while
// RCBot2, AUTOBot or GETBALL is running there (they would fight over the motors).
// A RCBot3 started by the remote also stops when the remote closes; one that was already
// running keeps running when the window is closed (Esc or gamepad Back always stops it).
//
// Keys (same as RCBot2; the window must have focus):
//   w a s d            drive while held (the last key pressed wins); release to stop
//   up / down arrow    speed +/-25 (300-1024)       1-6  speed gears 380 420 460 500 700 1024
//   left / right arrow wheel balance: left / right wheel x1.1 per press
//   q                  reset wheel balance
//   i k j l            camera up / down / left / right while held, space (or m) centre
//   c                  camera on / off
//   v                  object detection on / off (while the camera is on)
//   Esc                stop ROBU and quit RCBot3 (closing the window: see above)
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
//   X                  reset wheel balance
//   Y / B              yes / no to the start questions; in the window Y turns the camera
//                      on / off and B object detection on / off
//   Back               stop ROBU and quit RCBot3, as Esc
// A held drive key wins over the right stick.
//
// Camera: at start the remote asks "Camera on? (y/n)". On y, RCBot3 starts client.exe on
// ROBU, which streams to this computer, and the remote shows the video next to the
// controls with YOLOX object detection (yolox_nano.onnx from this program's folder).
// It always shows the newest frame and drops late ones, so the picture never lags behind.
// object.txt (top three detections, as server.exe writes it) is kept up to date in the
// same folder. If server.exe is already running it receives the video instead.
//
// Needs SDL2 and OpenCV (macOS: brew install sdl2 opencv).

#include <SDL.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>
#include <sys/wait.h>
#include <poll.h>
#include <limits.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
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

static const char* DEFAULT_HOST = "192.168.1.11";
static const char* DEFAULT_PORT = "9100";
static const Uint32 HEARTBEAT_MS = 50;       // full state at least 20 times a second
static const Uint32 CAMERA_SEND_MS = 20;     // camera-only changes: at most 50 a second
static const Uint32 RENDER_MS = 16;          // redraw at most about 60 times a second (or on new
                                             // video), and only when something shown has changed
static const Uint32 REDRAW_MS = 1000;        // ... or at least this often
static const Uint32 LINK_TIMEOUT_MS = 1000;  // no reply for this long: link shown as lost
static const int SPEED_STEP = 25, SPEED_MIN = 300, SPEED_MAX = 1024;
static const int GEAR_PWM[7] = {0, 380, 420, 460, 500, 700, 1024};   // as RCBot2's e then 1-6
static const int MAX_BALANCE = 10;
static const double CAMERA_DEG_PER_S = 150;  // camera speed while i/k/j/l is held
static const char* DIR_NAME[5] = {"STOP", "FORWARD", "LEFT", "RIGHT", "BACKWARD"};
static const int VIDEO_PORT = 2000;          // client.exe on ROBU streams here (UDP)
static const int VIDEO_W = 640, VIDEO_H = 480;
static const int PANEL_W = 460, PANEL_H = 300;
static const char* ROBU_USER = "root";
static const char* ROBU_DIR = "/root/AutoBot18";
// gamepad
static const double STICK_DEADZONE = 0.15;   // stick travel ignored around the centre
static const double DRIVE_EXPO = 2.5;        // drive speed ~ push^2.5: gentle first part of the travel
static const double DRIVE_SWITCH = 1.3;      // a stick on a diagonal keeps its direction until the
                                             // other axis is this much larger (no flicker)
static const double CAMERA_EXPO = 2.0;       // camera speed ~ push^2
static const Uint32 DPAD_REPEAT_DELAY_MS = 400, DPAD_REPEAT_MS = 100;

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

// Starts RCBot3.exe on ROBU over ssh unless it is already running.
// Returns false if it cannot run; sets started when this call started it.
static bool start_rcbot3(const char* host, const char* port, bool& started) {
    started = false;
    // no single quotes inside: the whole script travels in single quotes
    std::string script =
        std::string("cd ") + ROBU_DIR + " || exit 1\n"
        "if pgrep -x RCBot3.exe >/dev/null; then echo RCBOT3_ALREADY; exit 0; fi\n"
        "busy=$(pgrep -lx \"RCBot2.exe|AUTOBot.exe|GETBALL.exe\" | tr \"\\n\" \" \")\n"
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
    if (fd >= 0 && connect(fd, res->ai_addr, res->ai_addrlen) != 0) {
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);
    if (fd < 0) perror("UDP socket");
    return fd;
}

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

static void label(cv::Mat& img, const std::string& text, int x, int y) {
    int base = 0;
    cv::Size ts = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &base);
    cv::rectangle(img, cv::Rect(x, y - ts.height - 6, ts.width + 8, ts.height + 10),
                  cv::Scalar(0, 0, 0), cv::FILLED);
    cv::putText(img, text, cv::Point(x + 4, y), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
}

// Object detection on its own thread, always on the newest frame
struct DetectionWorker {
    YoloxDetector detector;
    std::thread thread;
    std::atomic<bool> running{false};
    std::atomic<bool> enabled{true};    // off: frames are skipped (no CPU), no boxes
    std::mutex mutex;
    std::vector<Detection> found;   // guarded by mutex
    double ms = 0;                  // guarded by mutex

    void start(VideoReceiver& video, const std::string& object_txt) {
        running = true;
        thread = std::thread([this, &video, object_txt] {
            cv::Mat frame;
            uint64_t seen = 0;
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
                std::vector<Detection> d = detector.detect(frame);
                double took = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0).count();
                write_object_txt(object_txt, d);
                std::lock_guard<std::mutex> lock(mutex);
                found.swap(d);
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
    const char* host = argc > 1 ? argv[1] : DEFAULT_HOST;
    const char* port = argc > 2 ? argv[2] : DEFAULT_PORT;
    int sock = open_socket(host, port);
    if (sock < 0) return 1;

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
    if (!start_rcbot3(host, port, own_rcbot3)) return 1;

    bool camera = false;              // asked ROBU to stream
    VideoReceiver video;              // camera: receive and analyse the video here
    DetectionWorker detection;
    bool show_video = false, detecting = false;
    std::string dir = exe_dir();
    int ox = 0, win_w = PANEL_W, win_h = PANEL_H;   // the control panel sits right of the video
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
    auto layout = [&] {
        ox = show_video ? VIDEO_W : 0;
        win_w = ox + PANEL_W;
        win_h = show_video ? VIDEO_H : PANEL_H;
        if (!win) return;
        SDL_SetWindowSize(win, win_w, win_h);
        SDL_SetWindowPosition(win, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
        if (show_video) {
            cv::Mat waiting(VIDEO_H, VIDEO_W, CV_8UC3, cv::Scalar(40, 40, 40));
            label(waiting, "Waiting for ROBU's camera...", 200, 245);
            upload(waiting);
        }
    };
    // camera on: ROBU streams here (asked for in every packet), shown with object detection
    // The receiver and detection start the first time and then keep running: with the camera
    // off ROBU sends nothing, so they only wait (no CPU), and off / on again costs no pause.
    bool video_started = false, video_ok = false;
    auto camera_on = [&] {
        if (camera) return;
        camera = true;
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
        printf("Camera off\n");
        fflush(stdout);
        layout();
    };

    // object detection on / off while the camera is on
    auto toggle_detection = [&] {
        if (!camera || !detecting) return;
        detection.enabled = !detection.enabled;
        printf("Object detection %s\n", detection.enabled ? "on" : "off");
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
    win = SDL_CreateWindow("ROBU remote", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                           win_w, win_h, 0);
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
    printf("  hold i k j l to move the camera, space centre,\n  c camera on/off, v object detection on/off\n");
    printf("Gamepad (works with the window in the background too):\n");
    printf("  right stick drive (push further = faster, up to the set speed),\n  left stick camera (click: centre)\n");
    printf("  D-pad up/down speed +/-25, D-pad left/right wheel balance, X reset balance,\n  Y camera on/off, B object detection on/off, Back = Esc\n");
    printf(own_rcbot3 ? "Esc (or Back) or closing the window stops ROBU and quits RCBot3\n"
                      : "Esc (or Back) stops ROBU and quits RCBot3; closing the window only closes the remote\n");
    fflush(stdout);

    std::vector<int> held;      // direction keys currently down, in the order pressed
    int speed = 500, balance = 0;
    double pan = 90, tilt = 90;
    unsigned int seq = 0;
    Uint32 last_send = 0, last_telemetry = 0, last_frame = SDL_GetTicks(), last_render = 0;
    char last_shown[160] = "";                // what the window last showed, to skip identical redraws
    bool exposed = false;
    int wait_ms = 4;                          // how long the loop may sleep waiting for an event
    int sent_dir = -1, sent_speed = -1, sent_balance = 99, sent_pan = -1, sent_tilt = -1;
    bool sent_camera = false;
    int stick_dir = 0;                        // right stick's direction, kept across loops
    int dpad_button = -1;                     // D-pad button held, for repeat
    Uint32 dpad_next = 0;
    int robu_dir = 0, robu_left = 0, robu_right = 0;
    double robu_dist = -1;
    int robu_cam = 0;                         // 0 off, 1 streaming, 2 asked for but not running
    uint64_t shown = 0;
    char last_title[200] = "";
    bool running = true, quit_robu = false;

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
                } else if (b == SDL_CONTROLLER_BUTTON_X) balance = 0;
                else if (b == SDL_CONTROLLER_BUTTON_LEFTSTICK) { pan = 90; tilt = 90; }
                else if (b == SDL_CONTROLLER_BUTTON_Y) { if (camera) camera_off(); else camera_on(); }
                else if (b == SDL_CONTROLLER_BUTTON_B) toggle_detection();
                else if (b == SDL_CONTROLLER_BUTTON_BACK) { quit_robu = true; running = false; }
            } else if (e.type == SDL_CONTROLLERBUTTONUP && e.cbutton.button == dpad_button) {
                dpad_button = -1;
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
                else if (k == SDLK_q) balance = 0;
                else if (k == SDLK_SPACE || k == SDLK_m) { pan = 90; tilt = 90; }
                else if (k == SDLK_c) { if (camera) camera_off(); else camera_on(); }
                else if (k == SDLK_v) toggle_detection();
                else if (k == SDLK_ESCAPE) { quit_robu = true; running = false; }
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
        pan = std::min(180.0, std::max(0.0, pan));
        tilt = std::min(180.0, std::max(0.0, tilt));
        int ipan = (int)lround(pan), itilt = (int)lround(tilt);

        // send at once on a change of direction, within 20 ms on other changes (the stick's
        // speed changes continuously), else as a heartbeat
        bool other_changed = drive_speed != sent_speed || balance != sent_balance ||
                             ipan != sent_pan || itilt != sent_tilt || camera != sent_camera;
        if (dir != sent_dir || (other_changed && now - last_send >= CAMERA_SEND_MS) ||
            now - last_send >= HEARTBEAT_MS) {
            last_send = now;
            char msg[80];
            int n = snprintf(msg, sizeof(msg), "ROBU3 %u %d %d %d %d %d 0 %d", ++seq, dir,
                             drive_speed, balance, ipan, itilt, camera ? 1 : 0);
            send(sock, msg, n, 0);
            sent_dir = dir;
            sent_speed = drive_speed;
            sent_balance = balance;
            sent_pan = ipan;
            sent_tilt = itilt;
            sent_camera = camera;
        }
        bool moving = show_video || !held.empty() || stick_dir || dpad_button >= 0 ||
                      stick_push(lx) > 0 || stick_push(ly) > 0 || keys[SDL_SCANCODE_I] ||
                      keys[SDL_SCANCODE_K] || keys[SDL_SCANCODE_J] || keys[SDL_SCANCODE_L];
        wait_ms = moving ? 4 : (int)std::max<Sint32>(1, (Sint32)HEARTBEAT_MS - (Sint32)(now - last_send));

        char buf[128];
        ssize_t n;
        while ((n = recv(sock, buf, sizeof(buf) - 1, MSG_DONTWAIT)) > 0) {
            buf[n] = 0;
            int cam = 0;
            int got = sscanf(buf, "ROBU3T %d %d %d %lf %d", &robu_dir, &robu_left, &robu_right,
                             &robu_dist, &cam);
            if (got >= 4) {
                last_telemetry = now;
                robu_cam = got == 5 ? cam : 0;
            }
        }
        bool link = last_telemetry && now - last_telemetry < LINK_TIMEOUT_MS;

        // newest video frame, with the newest detections drawn on it
        bool new_frame = false;
        if (show_video) {
            cv::Mat frame;
            if (video.latest(frame, shown)) {
                new_frame = true;
                char info[96];
                if (detecting && detection.enabled) {
                    std::vector<Detection> found;
                    double ms;
                    {
                        std::lock_guard<std::mutex> lock(detection.mutex);
                        found = detection.found;
                        ms = detection.ms;
                    }
                    draw_detections(frame, found);
                    snprintf(info, sizeof(info), "video %.0f fps   detection %.0f ms   %zu objects",
                             video.fps(), ms, found.size());
                } else {
                    snprintf(info, sizeof(info), "video %.0f fps%s", video.fps(),
                             detecting ? "   detection off" : "");
                }
                label(frame, info, 6, frame.rows - 8);
                upload(frame);
            }
        }
        // redraw only when something shown changed (idle redraws cost ~25% of a core)
        char shown_now[160];
        snprintf(shown_now, sizeof(shown_now), "%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d",
                 dir, speed, drive_speed, (int)held.empty(), stick_dir != 0, balance, (int)link,
                 link ? (int)robu_dist : -2, robu_dir, robu_left, robu_right, ipan, itilt,
                 (int)camera, robu_cam, pad.gc != nullptr, (int)show_video);
        bool changed = exposed || strcmp(shown_now, last_shown) != 0;
        if (!new_frame && (now - last_render < RENDER_MS || (!changed && now - last_render < REDRAW_MS)))
            continue;
        last_render = now;
        exposed = false;
        strcpy(last_shown, shown_now);

        // window title carries the text
        char bal[24];
        if (balance == 0) snprintf(bal, sizeof(bal), "equal");
        else snprintf(bal, sizeof(bal), "%s x%.2f", balance > 0 ? "left" : "right", pow(1.1, std::abs(balance)));
        const char* cam_text = !camera || !link ? "" : robu_cam == 1 ? "  camera on"
                               : robu_cam == 2 ? "  camera NOT running on ROBU" : "  camera off";
        bool stick_driving = held.empty() && stick_dir;
        char spd[32];   // the stick's speed while it drives, of the set speed
        if (stick_driving) snprintf(spd, sizeof(spd), "%d of %d", drive_speed, speed);
        else snprintf(spd, sizeof(spd), "%d", speed);
        char title[200];
        if (!link)
            snprintf(title, sizeof(title), "ROBU remote - no reply from %s - speed %s, balance %s",
                     host, spd, bal);
        else
            snprintf(title, sizeof(title), "ROBU %s  speed %s  balance %s  (L %d R %d)  obstacle %s%s",
                     DIR_NAME[(robu_dir >= 0 && robu_dir <= 4) ? robu_dir : 0], spd, bal,
                     robu_left, robu_right,
                     robu_dist < 0 ? "none" : (std::to_string((int)robu_dist) + " cm").c_str(),
                     cam_text);
        if (strcmp(title, last_title) != 0) {
            SDL_SetWindowTitle(win, title);
            strcpy(last_title, title);
        }

        // drawing: video, then the panel: direction pad with link light, speed bar,
        // balance bar, obstacle distance bar, camera box, gamepad light
        fill(ren, 0, 0, win_w, win_h, 248, 249, 250);
        if (show_video && tex) {
            SDL_Rect dst = {0, 0, VIDEO_W, VIDEO_H};
            SDL_RenderCopy(ren, tex, nullptr, &dst);
        }
        triangle(ren, ox + 110, 40, ox + 75, 95, ox + 145, 95, dir == 1);     // forward
        triangle(ren, ox + 110, 260, ox + 75, 205, ox + 145, 205, dir == 4);  // backward
        triangle(ren, ox + 20, 150, ox + 75, 115, ox + 75, 185, dir == 2);    // left
        triangle(ren, ox + 200, 150, ox + 145, 115, ox + 145, 185, dir == 3); // right
        fill(ren, ox + 92, 132, 36, 36, link ? 43 : 201, link ? 138 : 42, link ? 62 : 42);
        fill(ren, ox + 240, 30, 190, 16, 222, 226, 230);            // speed 300-1024
        if (stick_driving) {   // set speed pale, the stick's speed over it
            fill(ren, ox + 240, 30, (speed - SPEED_MIN) * 190 / (SPEED_MAX - SPEED_MIN) + 4, 16, 165, 201, 239);
            fill(ren, ox + 240, 30, (drive_speed - SPEED_MIN) * 190 / (SPEED_MAX - SPEED_MIN) + 4, 16, 28, 126, 214);
        } else {
            fill(ren, ox + 240, 30, (speed - SPEED_MIN) * 190 / (SPEED_MAX - SPEED_MIN) + 4, 16, 28, 126, 214);
        }
        fill(ren, ox + 240, 70, 190, 16, 222, 226, 230);            // balance: left of centre = left wheel
        fill(ren, ox + 334, 66, 2, 24, 134, 142, 150);
        if (balance > 0) fill(ren, ox + 335 - balance * 9, 70, balance * 9, 16, 232, 89, 12);
        if (balance < 0) fill(ren, ox + 335, 70, -balance * 9, 16, 166, 118, 10);
        fill(ren, ox + 240, 110, 190, 16, 222, 226, 230);           // obstacle distance, 0-200 cm
        if (link && robu_dist >= 0) {
            int w = (int)std::min(190.0, robu_dist / 200.0 * 190);
            bool close_by = robu_dist < 25;
            fill(ren, ox + 240, 110, w, 16, close_by ? 201 : 28, close_by ? 42 : 126, close_by ? 42 : 214);
        }
        fill(ren, ox + 240, 150, 190, 120, 222, 226, 230);          // camera: pan x tilt
        fill(ren, ox + 240 + (int)((180 - pan) * 180 / 180), 150 + (int)(tilt * 110 / 180), 10, 10, 123, 44, 191);
        if (camera) {   // camera light: green streaming, amber asked for but not running, grey no link
            bool on = link && robu_cam == 1, failed = link && robu_cam == 2;
            fill(ren, ox + 416, 256, 10, 10, on ? 43 : failed ? 240 : 173, on ? 138 : failed ? 140 : 181,
                 on ? 62 : failed ? 0 : 189);
        }
        // gamepad light: blue connected, grey none
        fill(ren, ox + 20, 276, 10, 10, pad.gc ? 28 : 206, pad.gc ? 126 : 212, pad.gc ? 214 : 218);
        SDL_RenderPresent(ren);
    }

    // stop ROBU at once (and quit RCBot3 on Esc, or always if this remote started it)
    // rather than waiting for its watchdog; camera 0 tells RCBot3 to stop streaming
    if (own_rcbot3) quit_robu = true;
    for (int i = 0; i < 3; i++) {
        char msg[80];
        int n = snprintf(msg, sizeof(msg), "ROBU3 %u 0 %d %d %d %d %d 0", ++seq, speed, balance,
                         (int)lround(pan), (int)lround(tilt), quit_robu ? 1 : 0);
        send(sock, msg, n, 0);
    }
    close(sock);
    detection.stop();
    video.stop();
    if (tex) SDL_DestroyTexture(tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    printf(quit_robu ? "RCBot3 told to quit. Remote closed.\n" : "Remote closed.\n");
    return 0;
}
