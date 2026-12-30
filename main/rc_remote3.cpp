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
// until it is listening. Before that it asks "Update ROBU's code and rebuild its programs? (y/n)":
// on y the Mac's code is copied to ROBU and RCBot3 and client (the camera) are built there again, if
// their sources changed (after any change to motor/head_config.h: make REMOTE here, then y).
// If RCBot3 is already running it just connects. It refuses while
// RCBot2, CRAZYBot or GETBALL is running there (they would fight over the motors).
// If it cannot connect, it does not exit but asks (one key, no Enter needed):
//   y (gamepad Y) try again,  b (gamepad B) type a new address for ROBU,  n (gamepad X) exit
// A RCBot3 started by the remote also stops when the remote closes; one that was already
// running keeps running when the window is closed (Esc or gamepad Back always stops it).
//
// Keys (the window must have focus):
//   w a s d            drive while held (the last key pressed wins); release to stop
//   up / down arrow    speed +/-25 (300-500)        1-6  speed gears 380 410 440 460 480 500
//   left / right arrow wheel balance: left / right wheel +5 PWM per press (up to 40 presses)
//   q                  reset wheel balance
//   x                  the panel, in three steps: the essentials (status, who drives, the four
//                      modes, the drive pad, the telemetry), then also the system panel (ROBU's Pi:
//                      CPU, RAM, temperature, power, the link, the sensors; the head's angles and limits), then hidden (the video
//                      alone; with the camera off the essentials stay)
//   h                  help: every key and gamepad binding (or click the Help button);
//                      h, Esc or a click closes it
//   i k j l            camera up / down / left / right while held, space (or m) centre
//   c                  camera on / off
//   v                  overlays on the video, in turn: detected objects / floor edges (the
//                      obstacle avoidance view: floor boundary, distances, horizon) / both / none
//                      (object detection pauses while its boxes are hidden)
//   b                  Find Mickey's floor map on the video: shown / hidden (on at start; ROBU keeps
//                      mapping while it is hidden)
//   r                  ride recording on / off, for development test runs only (off at start, and
//                      nothing is recorded in everyday use): commands, telemetry, floor camera
//                      results and camera frames in ~/ROBU_runs/rides/<date_time>/ on this computer
//                      (ride_log.h). ROBU_RECORD=1 ./rc_remote3.exe starts with it on.
//                      While recording, each wheel's power and encoder edges (RCBot3's ROBU3W, every
//                      ~10 ms of driving) also go to ~/ROBU_runs/rides/wheels_<date_time>.csv
//                      (wheel_log.h), to learn how to drive straight (wheel_learn.py)
//   f                  floor camera on / off: where the floor ends in each frame (floor_vision.h),
//                      calibrated (floor_cam.txt; not learnt while driving now) its distances go to
//                      ROBU for obstacle avoidance (calibration kept in floor_cam.txt)
//   t                  voice control on / off (off at start, unless ROBU_VOICE=1): this Mac's microphone, understood on this
//                      Mac (voice_listen.exe): no sound is sent anywhere or saved. "stop" (or "halt") at any
//                      time; the rest as a sentence of its own: "forward / back" (1 s), "left / right" (a short
//                      turn), "faster / slower", "find Mickey", "follow Mickey", "avoid obstacles", "camera on"
//                      (each also with "off"), "look left / right / up / down", "centre". Not an emergency stop:
//                      it takes about a second. A key or a stick ends a spoken move at once, and one ahead
//                      slows down for things ahead and stops 30 cm from them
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
//   left stick         camera pan and tilt, faster the further it is pushed; click it to centre,
//                      double press: voice control on / off, as t
//   D-pad up / down    set speed +/-25 (hold to repeat)
//   D-pad left / right wheel balance, as the left / right arrows (hold to repeat)
//   X                  the panel's three steps, as x
//   right stick click  reset wheel balance (and the wheel speed bars' scale), as q;
//                      double press: straight lock on / off (ROBU holds its heading on the
//                      encoders driving straight ahead or back, wheel_lock.h), as g. On at start; the
//                      voice control switches it on again
//   Y / B              yes / no to the start questions; in the window Y turns the camera
//                      on / off and B shows / hides Find Mickey's floor map, as b;
//                      B, double press: the next overlay, as v
//   Back               stop ROBU and quit RCBot3, as Esc
//   Start              restart ROBU (its programs closed, its Pi rebooted, RCBot3 started again
//                      and the remote reconnected), as F1
//   Start, twice       close ROBU's programs, shut ROBU down and close the remote, as F1 twice
//                      (or F2 twice)
//   LT (keyboard n)    Find Mickey on / off: ROBU looks for the Mickey doll (head, then turning,
//                      then roaming the room avoiding obstacles) and drives up to it until it
//                      fills the camera's view (mickey_seeker.h; the drive controls are ignored
//                      meanwhile)
//   LB                 Follow Mickey on / off: the camera pans and tilts to keep the Mickey
//                      doll (found by mickey.onnx, ROBU's own model, else as a COCO teddy bear)
//                      in the middle of the video, and with no doll
//                      in view searches the room for it; ROBU itself does not move. Moving the
//                      camera by hand pauses the search; obstacle avoidance pauses it all
//                      (follow_target.h)
//   RB                 floor camera on / off, as f
//   RT (keyboard o)    obstacle avoidance: ROBU drives about on its own toward open space
//                      (RCBot3 does it; the drive controls are ignored meanwhile). RT again:
//                      back to remote control. It also ends by itself if ROBU's ultrasonic
//                      sensor stops answering or the link is lost
//   The panel shows each of these four modes (lit while on) under the driving mode's badge
//   A                  help on / off (Guide too, on gamepads that send it; the F310's Mode
//                      button cannot be used: in D mode the gamepad keeps it to itself, to swap
//                      the left stick and D-pad). Gamepad buttons the remote does not use are
//                      printed in the terminal, to find out what a gamepad sends
// A held drive key wins over the right stick.
//
// iPad (web_remote.h, web/): the same controls, panel and video as a web app, over the local network.
//   Once: tools/ipad_cert.sh makes its certificate and says what to do on the iPad. From then on the
//   remote serves it at https://<this Mac>.local:8443 (ROBU_IPAD=0: not). The Mac's keys and gamepad
//   win over the iPad's sticks. ROBU stops when the iPad is silent for 0.3 s; Find Mickey and obstacle
//   avoidance started on the iPad end when it is gone for 1.5 s, or at once when the app is closed.
//   Its "Hold to talk" button: the voice control above, with the iPad's microphone.
//
// Wheel speeds, live (10 times a second) from ROBU's wheel encoders, in get_speed()'s
// units; the bars' full scale grows to the fastest speed seen. With the camera on they are
// drawn over the bottom of the video in a translucent band, with ROBU's direction, the PWM
// of each wheel and the obstacle distance; with it off, below the controls.
// System panel (x / gamepad X: the second of the panel's three steps), below the controls, from RCBot3's ROBU3S and ROBU3H packets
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
// controls with YOLOX object detection (vision/models/ beside this program).
// It always shows the newest frame and drops late ones, so the picture never lags behind.
// object.txt (top three detections: class x1 y1 x2 y2 per line) is kept up to date in the
// same folder.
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
#include "../connectivity/video_receiver.h"
#include "../connectivity/robu_link.h"
#include "../connectivity/web_remote.h"
#include "../vision/yolox_detector.h"
#include "../vision/floor_vision.h"
#include "../vision/follow_target.h"
#include "../vision/detection_worker.h"
#include "../telemetry/ride_log.h"
#include "../telemetry/wheel_log.h"
#include "../telemetry/robu_status.h"
#include "avoider.h"
#include "mickey_seeker.h"
#include "../vision/turn_check.h"
#include "../vision/turn_match.h"
#include "remote_config.h"
#include "remote_input.h"
#include "voice_input.h"
#include "remote_canvas.h"
#include "remote_panels.h"
#include <deque>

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

    // the iPad app, once tools/ipad_cert.sh has made its certificate
    WebRemote web;
    const char* ipad_env = getenv("ROBU_IPAD");
    std::string web_keys = runs_dir() + "/ipad";
    if ((!ipad_env || strcmp(ipad_env, "0") != 0) && access((web_keys + "/server.crt").c_str(), R_OK) == 0) {
        std::string error;
        char name[256] = "this Mac's name.local";   // the name the certificate is for
        if (FILE* f = fopen((web_keys + "/name.txt").c_str(), "r")) {
            if (fscanf(f, "%255s", name) != 1) name[0] = 0;
            fclose(f);
        }
        if (web.start(exe_dir() + "/web", web_keys, WEB_PORT, error))
            printf("iPad app: https://%s:%d   pairing code %s (asked for once)\n", name, WEB_PORT, web.code().c_str());
        else printf("iPad app not started: %s\n", error.c_str());
        g_ask.show = [&](const std::string& q) {
            web.commands();   // answers to an earlier question do not count
            web.state(Json().str("phase", "ask").str("text", q).text());
        };
        g_ask.answer = [&] {
            int a = -1;
            for (const std::string& c : web.commands()) if (c == "yes" || c == "no") a = c == "yes";
            if (a >= 0) web.state(Json().str("phase", "wait").str("text", "Working...").text());
            return a;
        };
    }

    if (ask_yes_no("Connect with ROBU?", true, pad) != 1) {
        printf("Not connecting.\n");
        return 0;
    }
    int update = ask_yes_no("Update ROBU's code and rebuild its programs?", false, pad);   // (robu_link.h)
    if (update < 0) { printf("Remote closed.\n"); return 0; }
    bool own_rcbot3 = false;   // true: this remote started RCBot3, so it also stops it
    int sock = -1;
    for (;;) {   // connect; on failure ask: try again, new address, or exit
        if (update) {
            web.state(Json().str("phase", "wait").str("text", "Updating ROBU's code and programs...").text());
            int u = update_robu(exe_dir(), host_name);
            if (u == UPDATE_NO_ROBU) {
                if (!ask_after_failure(pad, host_name)) return 1;
                continue;   // (and the update tried again)
            }
            update = 0;
            if (u == UPDATE_FAILED && ask_yes_no("Not all of ROBU's programs could be built. Connect anyway?", false, pad) != 1) return 1;
        }
        web.state(Json().str("phase", "wait").str("text", "Connecting to ROBU...").text());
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
    if (const char* fm = getenv("ROBU_FRAME_MS")) ride.frame_ms = std::max(30, atoi(fm));   // saved frames' spacing
    unsigned long long ride_pass = 0;   // the last detection pass written to the ride log
    unsigned long long ride_obj_pass = 0;   // ... and to its objects.csv
    WheelLog wheel_log(runs_dir() + "/rides");   // the wheel samples while recording (wheel_log.h): net thread only
    std::atomic<bool> recording{false};          // a ride being recorded (and so the wheel samples)
    int ox = 0, win_w = PANEL_W, win_h = PANEL_H;   // the control panel sits right of the video
    int vid_w = VIDEO_W, vid_h = VIDEO_H;            // the video's size in the window (see below)
    bool video_waiting = true;                       // no frame since the camera came on
    int panel_mode = 1;               // the panel (x / gamepad X cycles): 1 the essentials, 2 and the
                                      // system info below them, 0 hidden (the video alone)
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
    // hidden only beside the video: with the camera off the essentials stay (nothing else to show)
    auto panel_shown = [&] { return panel_mode > 0 || !show_video; };
    auto panel_h = [&] {
        return WHEELS_Y + (show_video ? 0 : WHEELS_H) + (panel_mode == 2 ? STATS_H + HEAD_H : 0);
    };
    auto layout = [&] {
        ox = show_video ? vid_w : 0;
        win_w = ox + (panel_shown() ? PANEL_W : 0);
        win_h = !show_video ? panel_h() : panel_shown() ? std::max(vid_h, panel_h()) : vid_h;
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
    // once calibrated, used by obstacle avoidance (avoider.h, here). The calibration: floor_cam.txt beside
    // rc_remote3.exe, only read (measured with a box, 30 Dec 2026; learning it while driving is commented out below).
    FloorVision floorv;
    FloorCal floor_cal;
    FloorCalibrator floor_calib(dir + "/floor_cam.txt");
    bool floor_on = true;
    double floor_sonar = -1;   // what the floor camera was told for the last frame (for the ride log)
    int floor_objects = 0;
    if (floor_calib.load(floor_cal)) printf("Floor camera %s\n", floor_calib.status(floor_cal).c_str());
    else printf("Floor camera: not calibrated (no floor_cam.txt here): its distances are not used\n");
    auto toggle_floor = [&] {
        floor_on = !floor_on;
        ride.event(SDL_GetTicks(), "floor camera %s", floor_on ? "on" : "off");
        printf("Floor camera %s\n", floor_on ? "on" : "off (ROBU avoids obstacles by ultrasound only)");
        fflush(stdout);
    };


    int want_camera = ask_yes_no("Camera on?", false, pad);
    web.state(Json().str("phase", "wait").str("text", "Starting...").text());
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
    printf("  hold i k j l to move the camera, space centre,\n  c camera on/off, v overlays (objects / floor edges / both / none), b Find Mickey's floor map shown/hidden,\n  f floor camera on/off\n");
    printf("  r ride recording on/off (saved on this computer, in %s)\n", rides_dir().c_str());
    printf("  t voice control on/off (this Mac's microphone): \"forward\", \"find Mickey\", \"stop\"\n");
    printf("  x panel (essentials, + system info, hidden), h help (or click Help), o obstacle avoidance on/off, n Find Mickey on/off\n");
    printf("Gamepad (works with the window in the background too):\n");
    printf("  right stick drive (push further = faster, up to the set speed),\n  left stick camera (click: centre, double press: voice control)\n");
    printf("  D-pad up/down speed +/-25, D-pad left/right wheel balance,\n  right stick click reset balance (double press: straight lock), X panel (essentials, + system info, hidden),\n  Y camera on/off, B Find Mickey's floor map shown/hidden (double press: overlays), Back = Esc,\n  LB Follow Mickey on/off, LT (key n) Find Mickey on/off (ROBU drives to the doll),\n  RB floor camera on/off, RT (key o) obstacle avoidance on/off\n");
    printf("F1 or gamepad Start: restart ROBU (its programs closed, reboot, then reconnect)\n");
    printf("F1 or Start twice, or F2 twice: close ROBU's programs, shut ROBU down, close the remote\n");
    printf("Gamepad A: help\n");
    printf(own_rcbot3 ? "Esc (or Back) or closing the window stops ROBU and quits RCBot3\n"
                      : "Esc (or Back) stops ROBU and quits RCBot3; closing the window only closes the remote\n");
    fflush(stdout);

    auto toggle_recording = [&] {
        if (ride.on()) {
            ride.event(SDL_GetTicks(), "recording stopped");
            printf("Recording stopped: %s\n", ride.folder().c_str());
            ride.stop();
            recording = false;
        } else if (ride.start(rides_dir(), SDL_GetTicks())) {
            printf("Recording to %s (r: stop)\n", ride.folder().c_str());
            recording = true;
        } else {
            printf("Recording: cannot create a folder in %s\n", rides_dir().c_str());
        }
        fflush(stdout);
    };
    // recording is for development test runs only: off unless asked for (ROBU_RECORD=1, or r)
    const char* rec_env = getenv("ROBU_RECORD");
    if (rec_env && *rec_env && strcmp(rec_env, "0") != 0) toggle_recording();
    Uint32 ride_flushed = 0;

    std::vector<int> held;      // direction keys currently down, in the order pressed
    int speed = 500, balance = 0;
    double pan = 90, tilt = 90;
    FollowTarget follow;                      // Follow Mickey (gamepad LB): the camera keeps the doll in the middle
    bool rt_down = false;                     // gamepad RT held (its press toggles obstacle avoidance)
    unsigned int seq = 0;
    Uint32 last_send = 0, last_telemetry = 0, last_frame = SDL_GetTicks(), last_render = 0;
    char last_shown[400] = "";                // what the window last showed, to skip identical redraws
    bool exposed = false;
    int wait_ms = 4;                          // how long the loop may sleep waiting for an event
    int sent_dir = -1, sent_speed = -1, sent_balance = 99, sent_pan = -1, sent_tilt = -1;
    bool sent_camera = false;
    bool auto_req = false, sent_auto = false;   // obstacle avoidance asked for (gamepad RT, o)
    bool seek_req = false;                      // Find Mickey asked for (gamepad LT, n)
    Uint32 seek_req_since = 0;
    bool lt_down = false;                       // gamepad LT held (its press toggles Find Mickey)
    bool follow_before_seek = false;            // Follow Mickey was on when Find Mickey started
    unsigned seek_search_seen = 0;              // the seeker's last search request carried out
    unsigned seek_reject_seen = 0;              // ... and its last "set it aside"
    bool wheel_lock = true, sent_lock = false;   // straight lock asked for: on at start (right stick double press, g)
    Uint32 lstick_last = 0;                     // the last left stick click (double press)
    Uint32 b_last = 0;                          // the last B press (double press)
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
    Uint32 web_state_at = 0;                  // the iPad was last told the state
    bool web_mode = false;                    // the iPad started Find Mickey or obstacle avoidance
    // voice control (voice_input.h): the Mac's microphone (key t), and the iPad's while its button is held
    VoiceInput voice_mac, voice_pad;
    const std::string voice_exe = dir + "/voice_listen.exe";
    bool voice_told = false;                  // "listening" was printed
    Uint32 voice_mac_at = 0;                  // when it began to listen
    int voice_dir = 0;                        // a spoken move: its direction, 0 none
    Uint32 voice_until = 0;                   // ... and its end
    bool voice_ipad = false;                  // ... spoken into the iPad
    SDL_Texture* web_tex = nullptr;           // the video with its overlays, for the iPad
    // test run: ROBU_AUTO_TEST=<seconds> turns the camera on, starts obstacle avoidance once the
    // floor camera has had 8 s to learn the floor, and after that many seconds goes back to
    // remote control and closes the remote (the ride is recorded as usual). Keys still work.
    const char* test_env = getenv("ROBU_AUTO_TEST");
    unsigned test_secs = test_env ? (unsigned)std::max(0, atoi(test_env)) : 0;
    unsigned test_cam_at = 0, test_auto_at = 0, test_done = 0;
    int test_restarts = 0;
    bool test_cam_asked = false;
    if (test_secs) printf("Test run: obstacle avoidance for %u s, then the remote closes\n", test_secs);
    // ROBU_SEEK_TEST=<seconds>: as ROBU_AUTO_TEST, for Find Mickey (it starts once the video runs)
    const char* seek_env = getenv("ROBU_SEEK_TEST");
    unsigned seek_secs = seek_env ? (unsigned)std::max(0, atoi(seek_env)) : 0;
    unsigned seek_video_at = 0, seek_start_at = 0, seek_done = 0;
    bool seek_cam_asked = false;
    if (seek_secs) printf("Test run: Find Mickey for %u s, then the remote closes\n", seek_secs);
    // ROBU_FOLLOW=1: start with Follow Mickey on, and the camera on once ROBU is connected (as LB, Y)
    const char* follow_env = getenv("ROBU_FOLLOW");
    bool follow_env_cam = follow_env && strcmp(follow_env, "0") != 0;
    if (follow_env_cam) {
        follow.toggle(SDL_GetTicks());
        printf("Follow Mickey on from the start (ROBU_FOLLOW; LB turns it off)\n");
    }

    // ---- obstacle avoidance, decided here (avoider.h) so ROBU's Pi stays free. A thread of its own
    // takes each packet from ROBU as it arrives and answers each telemetry (every 20 ms, and at
    // once on each ultrasonic reading) with ROBU's next step (ROBU3B), without waiting for the video
    // or the drawing; the main loop gets the packets after it. ROBU carries out each step itself:
    // turns and back-ups end on its encoders, and it stops on a close reading by itself. ----
    std::mutex net_mutex, av_mutex;
    // Find Mickey's turn check from the camera (turn_check.h, turn_match.h): still pictures matched after
    // ROBU spins or drives correct its heading. ROBU_TURN_CHECK=0: off
    double tele_pan = 90;                     // under av_mutex: the head as ROBU last told it ...
    unsigned tele_head_still = 0, tele_at = 0;   // ... still this long (ms) at tele_at
    TurnCheck<TurnFeat> turn_check;           // under turn_mutex (the main loop matches; the seeker asks wants())
    std::mutex turn_mutex;
    TurnMatcher turn_match;
    bool turn_check_on = !getenv("ROBU_TURN_CHECK") || atoi(getenv("ROBU_TURN_CHECK")) != 0;
    std::deque<std::string> net_queue;      // packets for the main loop
    Avoider avoider;                        // under av_mutex
    MickeySeeker seeker(avoider);           // Find Mickey (under av_mutex): roams with the avoider
    unsigned robu_clock = 0;                // ROBU's millis() in its last telemetry ...
    Uint32 robu_clock_at = 0;               // ... and when it arrived (under av_mutex)
    std::atomic<bool> net_run{true}, brain_want{false}, seek_want{false};
    std::atomic<int> brain_code{0};         // the avoider's state for the panel: 0 off
    std::atomic<int> seek_code{0};          // Find Mickey's phase for the panel: 0 off
    Uint32 body_moved_at = 0;               // ROBU last turned or backed up (main loop)
    avoider.log = [&](const char* text) {
        std::string t(text);
        while (!t.empty() && (t.back() == '\n' || t.back() == '\r')) t.pop_back();
        ride.event(SDL_GetTicks(), "avoider: %s", t.c_str());
    };
    // ROBU_STILL_HOLD=1: a rest holds still a moment when the turn check would use the picture (asked under
    // av_mutex: while the main loop is matching, the answer is yes, without waiting). Off by default: in the
    // simulator (2026-12-27, 520 runs each) the waits cost more searching time than the checks gained
    // (the big flats 205 / 300 found without, 199 with; without decoys 191 against 177)
    bool still_hold = getenv("ROBU_STILL_HOLD") && atoi(getenv("ROBU_STILL_HOLD")) != 0;
    if (still_hold) seeker.still_wanted = [&](double h, double x, double y, double pan) {
        if (!turn_check_on) return false;
        std::unique_lock<std::mutex> tl(turn_mutex, std::try_to_lock);
        return !tl.owns_lock() || turn_check.wants(h, x, y, pan);
    };
    seeker.log = [&](const char* text) {
        std::string t(text);
        while (!t.empty() && (t.back() == '\n' || t.back() == '\r')) t.pop_back();
        ride.event(SDL_GetTicks(), "%s", t.c_str());
    };
    std::thread net([&] {
        unsigned bseq = 0, last_pings = 0;
        int last_done = -1;
        Uint32 last_tele = 0;
        bool was_on = false, sent_on = false, seek_was = false;
        auto send_step = [&](Uint32 now) {   // under av_mutex: Find Mickey's step, or the avoider's
            bool seek = seeker.on(), on = seek || avoider.on();
            int goal = seek ? seeker.goal : avoider.goal, dir = seek ? seeker.dir : avoider.dir,
                spd = seek ? seeker.speed : avoider.speed, bal = seek ? seeker.balance : avoider.balance,
                hp = seek ? seeker.pan : avoider.pan, ht = seek ? seeker.tilt : 90,
                cms = seek ? seeker.coast_ms : avoider.coast_ms, code = seek ? 10 + seeker.code() : avoider.code();
            double lim = seek ? seeker.limit_edges : avoider.limit_edges, scm = seek ? seeker.stop_cm : avoider.stop_cm;
            char m[160];
            int n = snprintf(m, sizeof(m), "ROBU3B %u %d %d %d %d %d %.1f %d %.1f %u %d %d", ++bseq, on ? goal : -1,
                             dir, spd, bal, hp, lim, cms, scm, robu_clock, ht,
                             seek ? (seeker.lock ? 1 : 0) | (seeker.loose_stop ? 2 : 0) : 0);
            for (int i = 0; i < (on ? 1 : 3); i++) send(sock, m, n, 0);   // "off" three times: it must arrive
            ride.step(now, bseq, code, dir, spd, bal, hp, on ? goal : -1, lim, cms, scm);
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
                if (!strncmp(buf, "ROBU3W ", 7)) {   // wheel samples: to the file while recording, not the main loop
                    if (recording) wheel_log.packet(buf, now);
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
                        tele_pan = hp;
                        tele_head_still = still;
                        tele_at = now;
                        bool want = brain_want, seek = seek_want;
                        if (!want) was_on = false;
                        if (!seek) seek_was = false;
                        if (seek && !seeker.on() && !seek_was) {   // as the avoider below (LT again starts it)
                            last_done = dg;
                            last_pings = pings;
                            seeker.start(now, ms);
                        }
                        if (!seek && seeker.on()) seeker.stop("back to remote control");
                        if (seeker.on()) {
                            seek_was = true;
                            bool fresh = pings != last_pings;
                            last_pings = pings;
                            if (dg >= 0 && dg != last_done) {
                                last_done = dg;
                                seeker.robu_done(dg, dw, now, ms);
                            }
                            seeker.step(now, ms, fresh, cm, ping_t, el, er, hp, d);
                            seeker.stalled(st, now);   // a wheel stalled: something in the way
                        }
                        if (want && !seeker.on() && !avoider.on() && !was_on) {   // on (once per request: if it stops
                            last_done = dg;                        // itself, RT again starts it)
                            last_pings = pings;
                            avoider.start(ms);
                        }
                        if (!want && !seeker.on() && avoider.on()) avoider.stop("back to remote control");
                        if (!seeker.on() && avoider.on()) {
                            was_on = true;
                            bool fresh = pings != last_pings;
                            last_pings = pings;
                            if (dg >= 0 && dg != last_done) {
                                last_done = dg;
                                avoider.robu_done(dg, dw, ms);
                            }
                            avoider.step(ms, fresh, cm, ping_t, el, er, hp, d);
                        }
                        if (seeker.on() || avoider.on() || sent_on) send_step(now);
                        brain_code = !seeker.on() && avoider.on() ? avoider.code() : 0;
                        seek_code = seeker.code();
                    }
                }
                std::lock_guard<std::mutex> lock(net_mutex);
                net_queue.emplace_back(buf);
                if (net_queue.size() > 2000) net_queue.pop_front();   // main loop stuck: keep the newest
            }
            if (last_tele && now - last_tele > (unsigned)AUTO_LINK_MS) {
                std::lock_guard<std::mutex> lock(av_mutex);
                if (seeker.on()) {
                    seeker.stop("no telemetry from ROBU");
                    seek_code = 0;
                }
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
    CachedTexture hud_t, stats_t, head_t, help_t, wheels_t, panel_t, info_t, waiting_t;
    std::vector<Detection> video_found;       // the shown frame's detections, in frame pixels
    cv::Rect zoom_shown;                      // Follow Mickey's magnified look at it (empty: none)
    FloorResult floor_res;                    // the shown frame's floor boundary
    double floor_guard_cm = -1;               // the floor camera: nearest across ROBU's width ahead (-1 none)
    Uint32 floor_guard_at = 0;
    double guard_cm = -1;                     // remote control: nearest thing ahead (-1 none, or not driving ahead)
    int guard_level = 0;                      // 0 none, 1 near (yellow), 2 close (red)
    bool guard_slow = false, guard_stop = false;
    Uint32 guard_close_since = 0;
    // Uint32 floor_sample_at = 0;            // (FLOOR CALIBRATION ON THE FLY, below)
    // double floor_sample_d = -1;               // the ultrasonic distance of the last calibration sample
    int robu_pan = -1, robu_tilt = -1;        // where ROBU's head is (-1: older RCBot3)
    unsigned robu_still = 0;                  // ... and how long it has been there (ms)
    Uint32 robu_still_at = 0;                 // when that was reported
    int frame_w = VIDEO_W, frame_h = VIDEO_H;
    std::string video_info;
    Uint32 start_pending = 0;                 // Start / F1 pressed once: restart, unless pressed again soon
    bool exit_after_off = false;              // close the remote once ROBU is shut down
    auto cycle_panel = [&] {   // the essentials, then with the system info, then hidden
        panel_mode = (panel_mode + 1) % 3;
        printf("Panel: %s\n", panel_mode == 1 ? "the essentials" : panel_mode == 2 ? "the essentials and system info"
                              : show_video ? "hidden (X: show)" : "hidden beside the video (the camera is off: the essentials stay)");
        fflush(stdout);
        layout();
    };
    Restart* restart = new Restart;           // never freed: see Restart
    bool restarting = false;                  // a restart or shutdown is running
    bool robu_off = false;                    // ROBU was shut down: nothing is sent
    Uint32 restart_armed = 0;                 // time of the first F2 press, 0 = none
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

    // close ROBU's programs, shut it down, then close the remote (Start / F1 twice, F2 twice)
    auto shutdown_and_quit = [&] {
        start_pending = 0;
        restart_armed = 0;
        if (robu_off) { running = false; return; }   // already off
        if (restarting) {
            printf("ROBU is restarting: shut down once it is back\n");
            fflush(stdout);
            return;
        }
        printf("Closing ROBU's programs and shutting ROBU down; the remote closes then\n");
        fflush(stdout);
        exit_after_off = true;
        power_now(true);
    };
    // gamepad Start / F1: once, restart ROBU (after START_DOUBLE_MS, in the main loop); twice
    // within START_DOUBLE_MS, shut it down and close the remote
    auto press_start = [&] {
        Uint32 t = SDL_GetTicks();
        if (start_pending && t - start_pending <= START_DOUBLE_MS) shutdown_and_quit();
        else start_pending = t ? t : 1;
    };
    // F2: the first press arms, a second within RESTART_CONFIRM_MS shuts down (and closes the remote)
    auto request_shutdown = [&] {
        Uint32 t = SDL_GetTicks();
        if (restarting) return;
        if (!restart_armed || t - restart_armed > RESTART_CONFIRM_MS) {
            restart_armed = t ? t : 1;
            armed_shutdown = true;
            printf("Press F2 again within %u s to SHUT DOWN ROBU and close the remote (gamepad: Start twice)\n",
                   RESTART_CONFIRM_MS / 1000);
            fflush(stdout);
            return;
        }
        shutdown_and_quit();
    };

    // obstacle avoidance on / off (gamepad RT, key o)
    std::function<void(const char*)> toggle_seek;
    auto toggle_auto = [&](const char* key) {
        if (!auto_req && seek_req) toggle_seek(key);   // one or the other drives
        auto_req = !auto_req;
        web_mode = auto_req && !strcmp(key, "iPad");
        auto_req_since = SDL_GetTicks();
        ride.event(auto_req_since, "obstacle avoidance %s (%s)", auto_req ? "on" : "off", key);
        if (auto_req) printf("Obstacle avoidance on (%s again: back to remote control)\n", key);
        else printf("Back to remote control\n");
        fflush(stdout);
    };
    // Follow Mickey on / off (gamepad LB): the camera follows the doll; Find Mickey uses it, so
    // not while that runs
    auto toggle_follow = [&](const char* key) {
        if (seek_req) {
            printf("Follow Mickey is part of Find Mickey now (LT turns it off)\n");
            fflush(stdout);
            return;
        }
        Uint32 t = SDL_GetTicks();
        follow.toggle(t);
        ride.event(t, "follow Mickey %s (%s)", follow.on ? "on" : "off", key);
        printf("Follow Mickey %s", follow.on ? "on: the camera follows the doll (" : "off\n");
        if (follow.on) printf("%s again: off)\n", key);
        if (follow.on && !camera) printf("  (the camera is off: Y turns it on)\n");
        fflush(stdout);
    };
    // Find Mickey on / off (gamepad LT, key n): it needs the camera and Follow Mickey
    toggle_seek = [&](const char* key) {
        if (!seek_req && auto_req) toggle_auto(key);
        seek_req = !seek_req;
        web_mode = seek_req && !strcmp(key, "iPad");
        seek_req_since = SDL_GetTicks();
        ride.event(seek_req_since, "find Mickey %s (%s)", seek_req ? "on" : "off", key);
        if (seek_req) {
            printf("Find Mickey on: ROBU looks for the doll and drives to it (%s again: back to remote control)\n", key);
            follow_before_seek = follow.on;
            if (!follow.on) follow.toggle(seek_req_since);
            if (!camera) camera_on();
        } else {
            printf("Find Mickey off: back to remote control\n");
            if (follow.on && !follow_before_seek) follow.toggle(SDL_GetTicks());
            pan = 90;
            tilt = 90;
        }
        fflush(stdout);
    };

    // overlays on the video, chosen with a double press of B (keyboard v) in both modes: detected objects, the
    // avoidance view (floor boundary, its distances, horizon), both, or neither. Object
    // detection pauses only while its boxes are hidden and the floor camera is off (with the
    // floor camera on it keeps finding objects: their feet place obstacles). The floor camera
    // keeps working for obstacle avoidance whether or not its view is shown.
    static const char* OVERLAY_NAME[4] = {"objects", "floor edges", "objects + floor edges", "none"};
    int overlay = 2;                    // 0 objects, 1 avoidance view, 2 both, 3 none
    // Find Mickey's floor map (explore_map.h): drawn twice a second while it is on, shown in the
    // video's top right corner (B, key b or the iPad's button hides it: ROBU maps on), and saved in the
    // ride recording's maps/ every 5 s
    bool map_on = true;
    cv::Mat map_img, map_bgra;
    SDL_Texture* map_tex = nullptr;
    Uint32 map_at = 0, map_saved = 0;
    auto toggle_map = [&] {
        map_on = !map_on;
        ride.event(SDL_GetTicks(), "floor map %s", map_on ? "shown" : "hidden");
        printf("Floor map %s%s\n", map_on ? "shown" : "hidden", map_on && !seek_req ? " (while Find Mickey is on)" : "");
        fflush(stdout);
    };
    auto next_overlay = [&] {
        if (!camera) return;
        overlay = (overlay + 1) % 4;
        ride.event(SDL_GetTicks(), "overlay %s", OVERLAY_NAME[overlay]);
        printf("Overlay: %s\n", OVERLAY_NAME[overlay]);
        fflush(stdout);
    };

    auto press_b = [&] {   // the floor map; a second press soon after puts it back and changes the overlay
        Uint32 t = SDL_GetTicks();
        toggle_map();
        if (b_last && t - b_last <= DOUBLE_PRESS_MS) {
            b_last = 0;
            next_overlay();
        } else b_last = t;
    };

    // D-pad: speed and wheel balance, like the arrow keys
    auto dpad = [&](int b) {
        if (b == SDL_CONTROLLER_BUTTON_DPAD_UP)    speed = std::min(SPEED_MAX, std::max(SPEED_MIN, speed + SPEED_STEP));
        if (b == SDL_CONTROLLER_BUTTON_DPAD_DOWN)  speed = std::max(SPEED_MIN, speed - SPEED_STEP);
        if (b == SDL_CONTROLLER_BUTTON_DPAD_LEFT)  balance = std::min(MAX_BALANCE, balance + 1);
        if (b == SDL_CONTROLLER_BUTTON_DPAD_RIGHT) balance = std::max(-MAX_BALANCE, balance - 1);
    };

    // a button on the iPad, or a spoken command (who: iPad, voice). The switches say which way ("seek 1"), so a repeated one does no harm
    auto web_command = [&](const std::string& c, const char* who) {
        char name[16] = "";
        int v = 0;
        int got = sscanf(c.c_str(), "%15s %d", name, &v);
        auto is = [&](const char* n, int args) { return got == args + 1 && !strcmp(name, n); };
        bool want = v != 0;
        if (is("stop", 0)) {   // everything that makes ROBU drive
            held.clear();
            voice_dir = 0;
            if (seek_req) toggle_seek(who);
            if (auto_req) toggle_auto(who);
        }
        else if (is("follow", 1)) { if (want != follow.on) toggle_follow(who); }
        else if (is("seek", 1)) { if (want != seek_req) toggle_seek(who); }
        else if (is("auto", 1)) { if (want != auto_req) toggle_auto(who); }
        else if (is("floor", 1)) { if (want != floor_on) toggle_floor(); }
        else if (is("record", 1)) { if (want != ride.on()) toggle_recording(); }
        else if (is("camera", 1)) { if (want && !camera) camera_on(); else if (!want) camera_off(); }
        else if (is("lock", 1)) {
            if (want != wheel_lock) {
                wheel_lock = want;
                balance = 0;   // as g: the balance would steer the lock
                printf("Straight lock %s\n", wheel_lock ? "on" : "off");
                fflush(stdout);
            }
        }
        else if (is("map", 1)) { if (want != map_on) toggle_map(); }
        else if (is("overlay", 1)) { if (v >= 0 && v < 4) overlay = v; }
        else if (is("speed", 1)) speed = std::min(SPEED_MAX, std::max(SPEED_MIN, v));
        else if (is("faster", 0)) speed = std::min(SPEED_MAX, speed + SPEED_STEP);
        else if (is("slower", 0)) speed = std::max(SPEED_MIN, speed - SPEED_STEP);
        else if (is("balance", 1)) balance = v == 0 ? 0 : std::min(MAX_BALANCE, std::max(-MAX_BALANCE, balance + (v > 0 ? 1 : -1)));
        else if (is("centre", 0)) { pan = 90; tilt = 90; follow.manual(SDL_GetTicks()); }
        else if (is("restart", 0)) {   // (the iPad asked "sure?" for these three)
            if (!restarting) {
                printf("Restarting ROBU (iPad)\n");
                fflush(stdout);
                power_now(false);
            }
        }
        else if (is("shutdown", 0)) shutdown_and_quit();
        else if (is("quit", 0)) { quit_robu = true; running = false; }
    };

    // voice control and spoken moves drive with the straight lock: switched on again if it was off
    auto lock_for_voice = [&] {
        if (wheel_lock) return;
        wheel_lock = true;
        balance = 0;   // as g: the balance would steer the lock
        printf("Straight lock on (voice control)\n");
    };
    // a spoken command (voice_commands.h), from the Mac's microphone or the iPad's. The moves are timed; the
    // rest goes where the iPad's buttons go
    auto voice_command = [&](const std::string& said, bool ipad) {
        Uint32 t = SDL_GetTicks();
        const char* no = nullptr;
        bool late = said.compare(0, 5, "late ") == 0;   // it was spoken seconds ago
        const std::string c = late ? said.substr(5) : said;
        int d = c == "forward" ? 1 : c == "left" ? 2 : c == "right" ? 3 : c == "back" ? 4 : 0;
        if (late) no = "understood too late: say it again";
        else if (restarting || robu_off) no = "ROBU is off or restarting";
        else if (d) {
            if (seek_req || auto_req || robu_auto) no = "ROBU drives by itself: say stop first";
            else if (!last_telemetry || t - last_telemetry > LINK_TIMEOUT_MS) no = "no reply from ROBU";
            else if (!held.empty() || stick_dir) no = "the keys or a stick are driving";
            else {
                lock_for_voice();
                voice_dir = d;
                voice_until = t + (d == 1 || d == 4 ? VOICE_DRIVE_MS : VOICE_TURN_MS);
                voice_ipad = ipad;
            }
        } else if (c.compare(0, 5, "look ") == 0) {
            if (c == "look left") pan = look_pan(pan + VOICE_PAN_DEG);   // larger pan = ROBU's left
            if (c == "look right") pan = look_pan(pan - VOICE_PAN_DEG);
            if (c == "look up") tilt = look_tilt(tilt - VOICE_TILT_DEG);
            if (c == "look down") tilt = look_tilt(tilt + VOICE_TILT_DEG);
            follow.manual(t);
        } else web_command(c, ipad ? "iPad" : "voice");
        printf("Voice%s: %s%s%s\n", ipad ? " (iPad)" : "", c.c_str(), no ? ": not done, " : "", no ? no : "");
        fflush(stdout);
        ride.event(t, "voice: %s%s", c.c_str(), no ? " (not done)" : "");
    };
    auto toggle_voice = [&] {
        if (voice_mac.on()) {
            voice_mac.stop();
            voice_dir = 0;
            printf("Voice control off\n");
        } else if (voice_mac.start(voice_exe, true)) {
            voice_told = false;
            lock_for_voice();
            printf("Voice control: starting (macOS may ask to allow the microphone)\n");
        } else printf("Voice control: %s\n", voice_mac.error().c_str());
        fflush(stdout);
    };

    const char* voice_env = getenv("ROBU_VOICE");   // ROBU_VOICE=1: voice control on from the start
    if (voice_env && *voice_env && strcmp(voice_env, "0") != 0) toggle_voice();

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
                } else if (b == SDL_CONTROLLER_BUTTON_X) cycle_panel();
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
                else if (b == SDL_CONTROLLER_BUTTON_LEFTSTICK) {
                    Uint32 t = SDL_GetTicks();   // a click centres the camera; a second one soon after toggles the voice control
                    pan = 90;
                    tilt = 90;
                    follow.manual(t);
                    if (lstick_last && t - lstick_last <= DOUBLE_PRESS_MS) {
                        lstick_last = 0;
                        toggle_voice();
                    } else lstick_last = t;
                }
                else if (b == SDL_CONTROLLER_BUTTON_Y) { if (camera) camera_off(); else camera_on(); }
                else if (b == SDL_CONTROLLER_BUTTON_B) press_b();
                else if (b == SDL_CONTROLLER_BUTTON_BACK) { quit_robu = true; running = false; }
                else if (b == SDL_CONTROLLER_BUTTON_LEFTSHOULDER) toggle_follow("LB");
                else if (b == SDL_CONTROLLER_BUTTON_RIGHTSHOULDER) toggle_floor();
                else if (b == SDL_CONTROLLER_BUTTON_START) press_start();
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
                else if (panel_shown() && mx >= bx && mx < bx + HELP_BTN_W && my >= by && my < by + HELP_BTN_H) help_shown = true;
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
                // speed and balance follow key repeat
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
                else if (k == SDLK_v) next_overlay();
                else if (k == SDLK_b) toggle_map();
                else if (k == SDLK_ESCAPE) {
                    if (help_shown) help_shown = false;   // Esc closes help first, not RCBot3
                    else { quit_robu = true; running = false; }
                }
                else if (k == SDLK_h) help_shown = !help_shown;
                else if (k == SDLK_x) cycle_panel();
                else if (k == SDLK_o && !repeat) toggle_auto("o");
                else if (k == SDLK_f && !repeat) toggle_floor();
                else if (k == SDLK_t && !repeat) toggle_voice();
                else if (k == SDLK_r && !repeat) toggle_recording();
                else if (k == SDLK_n && !repeat) toggle_seek("n");
                else if (k == SDLK_F1 && !repeat) press_start();
                else if (k == SDLK_F2 && !repeat) request_shutdown();
            } else if (e.type == SDL_KEYUP) {
                int d = key_direction(e.key.keysym.sym);
                if (d) held.erase(std::remove(held.begin(), held.end(), d), held.end());
            }
            have = SDL_PollEvent(&e);
        }
        for (const std::string& c : web.commands()) web_command(c, "iPad");
        WebInput wi = web.input();   // the iPad's sticks: zero once it is silent
        if (web_mode && web.silent_ms() > WEB_MODE_LOST_MS) {   // nobody watching what it started
            printf("The iPad is gone:\n");
            if (seek_req) toggle_seek("iPad gone");
            if (auto_req) toggle_auto("iPad gone");
        }
        Uint32 now = SDL_GetTicks();
        // voice control
        for (const std::string& c : voice_mac.poll(now)) voice_command(c, false);
        if (voice_mac.ready() && !voice_told) {
            voice_told = true;
            voice_mac_at = now;
            printf("Voice control on: say \"forward\", \"look left\", \"stop\", ... (t or left stick double press: off)\n");
            fflush(stdout);
        } else if (!voice_mac.on() && !voice_mac.error().empty()) {   // it ended by itself
            std::string why = voice_mac.error();
            bool again = voice_told && now - voice_mac_at > 2000 && why == "the microphone changed";
            printf("Voice control: %s%s\n", why.c_str(), again ? ", starting again" : "; off");
            fflush(stdout);
            voice_told = false;
            if (!again || !voice_mac.start(voice_exe, true)) voice_mac.clear_error();
        }
        std::vector<int16_t> spoken = web.sound();
        if (!web.here()) voice_pad.stop();
        else {
            if (!spoken.empty() && !voice_pad.on() && voice_pad.error().empty() && !voice_pad.start(voice_exe, false))
                printf("Voice control (iPad): %s\n", voice_pad.error().c_str());
            voice_pad.sound(spoken, now);
            for (const std::string& c : voice_pad.poll(now)) voice_command(c, true);
        }
        if (dpad_button >= 0 && now >= dpad_next) {   // D-pad held: repeat
            if (pad.held((SDL_GameControllerButton)dpad_button)) dpad(dpad_button);
            else dpad_button = -1;
            dpad_next = now + DPAD_REPEAT_MS;
        }

        // right stick: the larger axis gives the direction (with hysteresis on diagonals),
        // the push gives the speed: 300 just outside the dead zone, the set speed at full push
        double sx = pad.axis(SDL_CONTROLLER_AXIS_RIGHTX), sy = -pad.axis(SDL_CONTROLLER_AXIS_RIGHTY);
        if (std::max(std::fabs(sx), std::fabs(sy)) <= STICK_DEADZONE) { sx = wi.drive_x; sy = -wi.drive_y; }   // the iPad's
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
        // a spoken move ends by itself; a key, a stick, a mode, a lost link or a lost iPad ends it at once
        if (voice_dir && ((Sint32)(now - voice_until) >= 0 || !held.empty() || stick_dir || seek_req || auto_req || robu_auto ||
                          restarting || robu_off || now - last_telemetry > LINK_TIMEOUT_MS ||
                          (voice_ipad && web.silent_ms() > WEB_SILENT_MS)))
            voice_dir = 0;
        // a held drive key wins over the stick
        int dir = !held.empty() ? held.back() : stick_dir ? stick_dir : voice_dir;
        int drive_speed = held.empty() && stick_dir ? stick_speed : speed;
        {   // remote control, driving ahead: what is close ahead shown on the video; the straight lock on: slower,
            // and no further ahead when very close (turning and backing up still work)
            bool rc = !seek_req && !auto_req && !robu_auto;
            bool fresh = last_telemetry && now - last_telemetry < LINK_TIMEOUT_MS && robu_pan >= 0 && now - robu_still_at < 500;
            bool sonar_ahead = fresh && std::abs(robu_pan - 90) <= 15 && robu_tilt <= aim_tilt(11.5) && robu_tilt >= aim_tilt(-3.5);
            double near = sonar_ahead && robu_dist > 0 ? robu_dist : -1;
            if (floor_guard_cm > 0 && now - floor_guard_at < GUARD_FLOOR_FRESH_MS && (near < 0 || floor_guard_cm < near))
                near = floor_guard_cm;
            bool ahead = rc && (dir == 1 || robu_dir == 1);
            guard_cm = ahead ? near : -1;
            guard_level = guard_cm <= 0 ? 0 : guard_cm < GUARD_RED_CM ? 2 : guard_cm < GUARD_WARN_CM ? 1 : 0;
            guard_slow = guard_stop = false;
            // (the lock keeps the wheels at the power that turns them). A spoken move is stopped from further away
            bool spoken_move = voice_dir && dir == voice_dir && held.empty() && !stick_dir;
            if (ahead && wheel_lock && dir == 1 && guard_cm > 0) {
                if (guard_cm < GUARD_SLOW_CM) {
                    double f = std::max(0.0, std::min(1.0, (guard_cm - GUARD_RED_CM) / (GUARD_SLOW_CM - GUARD_RED_CM)));
                    int cap = SPEED_MIN + 5 * (int)lround((drive_speed - SPEED_MIN) * f / 5);
                    if (cap < drive_speed) { drive_speed = std::max(SPEED_MIN, cap); guard_slow = true; }
                }
                if (guard_cm < (spoken_move ? GUARD_RED_CM : GUARD_STOP_CM)) {
                    if (!guard_close_since) guard_close_since = now ? now : 1;
                    if (now - guard_close_since >= GUARD_STOP_MS) {
                        if (sent_dir == 1) {
                            printf("Something %.0f cm ahead: stopped (turn or back up)\n", guard_cm);
                            ride.event(now, "guard: stopped, something %.0f cm ahead", guard_cm);
                        }
                        dir = 0;
                        guard_stop = true;
                    }
                } else guard_close_since = 0;
            } else guard_close_since = 0;
        }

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
        if (std::max(std::fabs(lx), std::fabs(ly)) <= STICK_DEADZONE) { lx = wi.cam_x; ly = wi.cam_y; }   // the iPad's
        pan -= std::copysign(std::pow(stick_push(lx), CAMERA_EXPO), lx) * step;   // stick left: pan left
        tilt += std::copysign(std::pow(stick_push(ly), CAMERA_EXPO), ly) * step;  // stick up: camera up
        // the camera moved by hand: Follow Mickey's search waits a while, so as not to fight it
        if (keys[SDL_SCANCODE_I] || keys[SDL_SCANCODE_K] || keys[SDL_SCANCODE_J] || keys[SDL_SCANCODE_L] ||
            stick_push(lx) > 0 || stick_push(ly) > 0)
            follow.manual(now);
        pan = look_pan(pan);
        tilt = look_tilt(tilt);
        int ipan = (int)lround(pan), itilt = (int)lround(tilt);

        // restart or shutdown in progress, or ROBU shut down: send nothing (RCBot3 is gone)
        if (restart_armed && now - restart_armed > RESTART_CONFIRM_MS) restart_armed = 0;
        // Start pressed once and not again within START_DOUBLE_MS: restart ROBU (reconnect if it was off)
        if (start_pending && now - start_pending > START_DOUBLE_MS) {
            start_pending = 0;
            if (restarting) printf("ROBU is already restarting\n");
            else {
                printf("Restarting ROBU (Start twice: shut it down and close the remote)\n");
                power_now(false);
            }
            fflush(stdout);
        }
        // gamepad LT: Find Mickey on / off (F310: digital triggers, reported as trigger axes at full travel)
        bool lt = pad.axis(SDL_CONTROLLER_AXIS_TRIGGERLEFT) > 0.5;
        if (lt && !lt_down) toggle_seek("LT");
        lt_down = lt;
        // gamepad RT: obstacle avoidance on / off (F310: a trigger axis, as LT)
        bool rt = pad.axis(SDL_CONTROLLER_AXIS_TRIGGERRIGHT) > 0.5;
        if (rt && !rt_down) toggle_auto("RT");
        rt_down = rt;
        if (restarting) {
            int st = restart->state;
            if (st == Restart::DONE || st == Restart::FAILED || st == Restart::OFF) {
                restarting = false;
                if (st == Restart::OFF) {
                    robu_off = true;
                    own_rcbot3 = false;   // nothing left on ROBU to stop
                    if (exit_after_off) running = false;
                } else if (st == Restart::DONE) {
                    if (restart->started_rcbot3) own_rcbot3 = true;
                    printf("ROBU restarted: driving again\n");
                } else if (restart->action == Restart::POWER_OFF) {
                    exit_after_off = false;
                    printf("ROBU shutdown did not happen; the remote stays open and keeps trying to reach RCBot3\n");
                } else {
                    printf("ROBU restart did not finish; the remote keeps trying to reach RCBot3\n");
                }
                fflush(stdout);
                held.clear();
            }
        }

        // send at once on a change of direction, within 20 ms on other changes (the stick's
        // speed changes continuously), else as a heartbeat
        // RCBot3 left obstacle avoidance by itself (sensor, link): the next RT starts it again
        bool link_up = last_telemetry && now - last_telemetry < LINK_TIMEOUT_MS;
        if (auto_req && link_up && robu_auto == 0 && now - auto_req_since > 1500) {
            auto_req = false;
            printf("ROBU left obstacle avoidance (see its log): back to remote control\n");
            fflush(stdout);
        }
        if (seek_req && link_up && seek_code == 0 && now - seek_req_since > 1500) {
            toggle_seek("ROBU");
            printf("  (Find Mickey ended by itself: see above)\n");
            fflush(stdout);
        }
        if (seek_secs) {
            if (!camera && link_up && !seek_cam_asked) { camera_on(); seek_cam_asked = true; }
            if (!seek_start_at && link_up && robu_cam == 1 && last_frame && now - last_frame < 500) {
                if (!seek_video_at) seek_video_at = now;
                if (now - seek_video_at > 3000) {
                    seek_start_at = now;
                    if (!seek_req) toggle_seek("test");
                }
            }
            if (seek_start_at && !seek_done && now - seek_start_at > seek_secs * 1000) {
                if (seek_req) toggle_seek("test end");
                seek_done = now;
            }
            if (seek_done && now - seek_done > 1500) running = false;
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
        if (voice_dir) wait_ms = 4;
        else if (voice_mac.on()) wait_ms = std::min(wait_ms, 20);   // the listener does not wake the loop either
        if (web.here()) wait_ms = std::min(wait_ms, 8);   // the iPad's messages do not wake the loop
        if (start_pending)   // wake when the second press is no longer coming
            wait_ms = std::min(wait_ms, (int)std::max<Sint32>(1, (Sint32)(START_DOUBLE_MS + 1) - (Sint32)(now - start_pending)));

        brain_want = auto_req && !restarting && !robu_off;
        seek_want = seek_req && !restarting && !robu_off;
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
                if (ride.on()) {   // (with Find Mickey's pose while it is on)
                    int son = 0;
                    double sh = 0, sx = 0, sy = 0;
                    {
                        std::lock_guard<std::mutex> lock(av_mutex);
                        son = seeker.on();
                        sh = seeker.heading();
                        sx = seeker.pos_x();
                        sy = seeker.pos_y();
                    }
                    ride.tele(now, robu_dir, robu_left, robu_right, robu_dist, robu_cam, wheel_left, wheel_right,
                              got >= 11 ? el : -1, got >= 11 ? er : -1, got >= 11 ? stalled : 0, robu_auto, robu_pan,
                              robu_tilt, robu_still, rms, pings, reading, ping_t, done_goal, done_why, son, sh, sx, sy);
                }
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
                    unsigned long long pass;
                    {
                        std::lock_guard<std::mutex> lock(detection.mutex);
                        pass = detection.results;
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
                    // Not during obstacle avoidance: the avoider owns the head then. Find Mickey
                    // uses it to see the doll, and to aim the head when it does not itself
                    cv::Rect zr;
                    bool zoom = false;
                    if (seek_req) {
                        std::lock_guard<std::mutex> lock(av_mutex);
                        if (seeker.search_req != seek_search_seen) {
                            seek_search_seen = seeker.search_req;
                            follow.restart_search(now);
                        }
                        if (seeker.reject_req != seek_reject_seen) {   // what it took for the doll is not
                            seek_reject_seen = seeker.reject_req;
                            follow.reject();
                        }
                    }
                    if (seek_req || (!auto_req && !robu_auto)) {
                        follow.max_height_cm = seek_req ? SEEK_MAX_HEIGHT_CM : 0;   // the doll on the floor or in a hand
                        if (seek_req) {   // ROBU's heading (Find Mickey's encoders): its turns taken out of the doll's motion
                            double h;
                            { std::lock_guard<std::mutex> lock(av_mutex); h = seeker.heading(); }
                            follow.body(now, h);
                        }
                        follow.general(video_found, now);   // the general model's teddy bears (VERIFY) and persons (CARRIER)
                        double tilt_max = LOOK_DOWN_MAX;
                        if (seek_req) {   // driving after the doll: the head not so low that the sonar hears the floor
                            std::lock_guard<std::mutex> lock(av_mutex);
                            tilt_max = seeker.follow_tilt_max(tilt_max);
                        }
                        follow.update(follow_found, frame_w, frame_h, floor_cal.f, now, pan, tilt, tilt_max);
                        bool still = true;
                        if (seek_req) {
                            std::lock_guard<std::mutex> lock(av_mutex);
                            still = !seeker.on() || seeker.body_still();
                        }
                        if (still) follow.frame(frame, now);   // does the picture turn with the head? (servo power)
                        static unsigned follow_stalls = 0;
                        if (follow.stalls() != follow_stalls) {   // (it drops the doll and holds the head: in the ride's events)
                            follow_stalls = follow.stalls();
                            printf("Follow Mickey: the picture does not turn with the head (servo power?): holding the head\n");
                            ride.event(now, "Follow Mickey: camera not turning (servo power?)");
                        }
                        static int follow_things = 0;
                        if (follow.still_count != follow_things) {   // (STILL: it was not a person)
                            follow_things = follow.still_count;
                            printf("Follow Mickey: what looked like a person never moved: letting it go\n");
                            ride.event(now, "Follow Mickey: what looked like a person never moved: letting it go");
                        }
                        zoom = follow.zoom(now, frame_w, frame_h, floor_cal.f, zr);
                    }
                    if (seek_req) {
                        DollView v;
                        v.at = now ? now : 1;
                        v.seen = follow.seen(now, SEEK_SEEN_MS);
                        v.count = follow.seen_count(now, 1000);
                        v.dist = follow.distance_cm();
                        v.fill = follow.fill(frame_w, frame_h, v.cut);
                        v.head_pan = pan;
                        v.head_tilt = tilt;
                        v.passes = follow.search_passes();
                        follow.last_sighting(v.meas_t, v.meas_pan, v.meas_tilt);
                        follow.last_hint(v.hint_t, v.hint_pan, v.hint_dist);
                        v.verified = follow.verified();
                        v.doubted = follow.doubted();
                        v.rejected = follow.rejected();
                        v.track_ok = follow.track_pan(now, v.track_pan);
                        v.carrier = follow.carrier(now, v.carrier_pan, v.carrier_dist);
                        std::lock_guard<std::mutex> lock(av_mutex);
                        seeker.view(v);
                        if (seeker.on() && seeker.owns_head()) {   // its aim: where the head is going
                            pan = seeker.pan;
                            tilt = seeker.tilt;
                        }
                    }
                    if (seek_req && turn_check_on) {   // the turn check: a still picture (the pose read, the
                        bool run;                      // pictures matched outside the lock: ROBU is still)
                        double th = 0, tx = 0, ty = 0, tp = 90;
                        unsigned wheels = 0, head = 0;
                        {
                            std::lock_guard<std::mutex> lock(av_mutex);
                            run = seeker.on();
                            th = seeker.heading();
                            tx = seeker.pos_x();
                            ty = seeker.pos_y();
                            tp = tele_pan;
                            wheels = seeker.wheels_still_ms(now);
                            head = tele_head_still + (now - tele_at);
                        }
                        // the picture was taken a little before it came: still a while longer than that
                        unsigned need = TURN_CHECK_STILL_MS + TURN_CHECK_VIDEO_LAG_MS;
                        if (!run) { std::lock_guard<std::mutex> tl(turn_mutex); turn_check.reset(); }
                        else if (wheels >= need && head >= need && now - tele_at < 500) {
                            turn_match.f = floor_cal.f;
                            turn_match.cx = frame_w / 2.0;
                            turn_match.cy = frame_h / 2.0;
                            auto feat = [&]() { return turn_match.features(frame); };
                            auto match = [&](const TurnFeat& a, const TurnFeat& b, double moved, double, double& meas) {
                                return turn_match.turn(a, b, moved, meas);
                            };
                            double corr;
                            turn_check.on_try = [&](unsigned kt, double mv, double pr, bool ok, double ms, bool ap, double c) {
                                ride.turn(now, kt, mv, pr, ok, ms, turn_match.last_n, ap, c, th, tp);   // (if recording)
                            };
                            bool fixed;
                            double last_moved, last_turn;
                            {
                                std::lock_guard<std::mutex> tl(turn_mutex);
                                fixed = turn_check.still(now, th, tx, ty, tp, feat, match, corr);
                                turn_check.on_try = nullptr;
                                last_moved = turn_check.last_moved;
                                last_turn = turn_check.last_turn;
                            }
                            if (fixed) {
                                std::lock_guard<std::mutex> lock(av_mutex);
                                seeker.correct_heading(corr);
                                if (fabs(corr) >= 1 && seeker.log) {
                                    char t[200];
                                    snprintf(t, sizeof(t), "Find Mickey: camera turn check: heading %+.1f degrees (%s %+.0f, %d matches)",
                                             corr, last_moved >= TURN_MATCH_MOTION_CM ? "across a drive, turned" : "turned",
                                             last_turn, turn_match.last_n);
                                    seeker.log(t);
                                }
                            }
                        }
                    }
                    if (ride.on() && pass != ride_obj_pass) {   // every object of each pass: landmarks, for S-SLAM
                        ride_obj_pass = pass;
                        std::string boxes;
                        char b[64];
                        for (const Detection& d : video_found) {
                            snprintf(b, sizeof(b), "%s%d:%.3f:%d:%d:%d:%d", boxes.empty() ? "" : ";", d.coco, d.score, d.box.x,
                                     d.box.y, d.box.width, d.box.height);
                            boxes += b;
                        }
                        bool son = false;
                        double sh = 0, sx = 0, sy = 0;
                        {
                            std::lock_guard<std::mutex> lock(av_mutex);
                            son = seeker.on();
                            sh = seeker.heading();
                            sx = seeker.pos_x();
                            sy = seeker.pos_y();
                        }
                        ride.objects(now, pass, boxes, (int)lround(pan), (int)lround(tilt), son, sh, sx, sy);
                    }
                    if (ride.on() && follow.on && pass != ride_pass) {   // each new detection pass, for analysis
                        ride_pass = pass;
                        std::string boxes;
                        char b[64];
                        for (const Detection& d : follow_found) {
                            if (d.coco != FollowTarget::COCO_CLASS) continue;
                            snprintf(b, sizeof(b), "%s%.3f:%d:%d:%d:%d", boxes.empty() ? "" : ";", d.score, d.box.x,
                                     d.box.y, d.box.width, d.box.height);
                            boxes += b;
                        }
                        bool cut;
                        unsigned mt = 0, ht = 0;
                        double mp = 90, mtl = 90, hpn = 90, hd = -1;
                        follow.last_sighting(mt, mp, mtl);
                        follow.last_hint(ht, hpn, hd);
                        double fl = follow.fill(frame_w, frame_h, cut);
                        int phase = -1;
                        double heading = 0;
                        if (seek_req) {
                            std::lock_guard<std::mutex> lock(av_mutex);
                            phase = seeker.code();
                            heading = seeker.heading();
                        }
                        ride.mickey(now, pass, zoom_shown.area() > 0, zoom_shown, boxes, follow.seen(now, SEEK_SEEN_MS),
                                    follow.seen_count(now, 1000), follow.distance_cm(), fl, mt, mp, mtl, ht, hpn, hd,
                                    (int)lround(pan), (int)lround(tilt), phase, heading,
                                    (follow.verified() ? 1 : 0) | (follow.doubted() ? 2 : 0) | (follow.rejected() ? 4 : 0));
                    }
                    {
                        std::lock_guard<std::mutex> lock(detection.mutex);
                        detection.zoom_on = zoom;
                        detection.zoom_roi = zr;
                        detection.mickey_on = follow.on && (seek_req || (!auto_req && !robu_auto));
                    }
                } else {
                    snprintf(info, sizeof(info), "video %.0f fps", video.fps());
                }
                video_info = info;   // drawn at the top, over the video
                video_info += std::string("    overlay: ") + OVERLAY_NAME[overlay];
                std::string fs = follow.status(now, camera, !seek_req && (auto_req || robu_auto));
                if (!fs.empty()) video_info += "    " + fs;
                upload(frame);
                // floor camera: where the floor ends; send the distances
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
                    // FLOOR CALIBRATION ON THE FLY: commented out 30 Dec 2026, it replaced the box calibration in
                    // floor_cam.txt with worse samples (to do: deal with it later)
                    // // calibration: ROBU and its head still, something 25-200 cm ahead
                    // bool stopped = robu_dir == 0 && wheel_left <= 1 && wheel_right <= 1;
                    // if (ahead && still >= 500 && stopped && robu_dist >= 25 && robu_dist <= 200 &&
                    //     now - floor_sample_at >= 400 &&
                    //     (std::fabs(robu_dist - floor_sample_d) >= 3 || now - floor_sample_at >= 3000)) {
                    //     double row = floor_row_ahead(floor_res, floor_cal);
                    //     if (row > 0) {
                    //         floor_sample_at = now;
                    //         floor_sample_d = robu_dist;
                    //         ride.event(now, "floor calibration sample: row %.1f at %.0f cm", row, robu_dist);
                    //         bool was_ok = floor_cal.ok();
                    //         if (floor_calib.add(row, robu_dist, floor_cal)) {
                    //             printf("Floor camera %s%s\n", floor_calib.status(floor_cal).c_str(),
                    //                    was_ok ? "" : ": sending its distances to ROBU");
                    //             fflush(stdout);
                    //         }
                    //     }
                    // }
                    // // the camera still learning: obstacle avoidance holds the head ahead at each stop
                    // // for it (the samples above), so it is soon calibrated and seeing for the avoider
                    // {
                    //     std::lock_guard<std::mutex> lock(av_mutex);
                    //     avoider.camera_learning(robu_clock + (now - robu_clock_at), !floor_cal.ok());
                    // }
                    // to obstacle avoidance (here): only from a head held still and level, ROBU not
                    // turning or backing up (the frame is about 0.2 s old when it is analysed)
                    // (and to Find Mickey: its floor map, and its straight legs stop short of what it shows)
                    if (floor_cal.ok() && floor_res.valid) {
                        std::lock_guard<std::mutex> lock(av_mutex);
                        bool use = level && still >= (unsigned)VISION_STILL_MS && now - body_moved_at >= (unsigned)VISION_STILL_MS;
                        double ang[64], rng[64];
                        int nv = 0;
                        if (use)
                            for (const FloorColumn& c : floor_res.cols) {
                                if (nv >= 64) break;
                                ang[nv] = c.angle;
                                rng[nv++] = c.range;
                            }
                        if (avoider.on()) {
                            unsigned rnow = robu_clock + (now - robu_clock_at);
                            avoider.vision_seen(rnow);
                            if (nv) avoider.vision(rnow, robu_pan, ang, rng, nv);
                        }
                        if (nv && seeker.on()) seeker.camera_floor(now, robu_pan, ang, rng, nv);
                    }
                    double nearest = -1;
                    for (const FloorColumn& c : floor_res.cols)
                        if (c.range > 0 && (nearest < 0 || c.range < nearest)) nearest = c.range;
                    if (floor_cal.ok() && floor_res.valid && ahead) {   // for the remote control's guard
                        double g = -1;
                        for (const FloorColumn& c : floor_res.cols)
                            if (c.range > 0 && c.verified >= 0 && std::fabs(c.range * tan(c.angle * M_PI / 180)) < GUARD_HALF_CM &&
                                (g < 0 || c.range < g))
                                g = c.range;
                        floor_guard_cm = g;
                        floor_guard_at = now;
                    }
                    char ft[96];
                    if (!floor_res.valid)
                        snprintf(ft, sizeof(ft), "    floor: not seen yet (needs room ahead)");
                    else if (!floor_cal.ok())
                        snprintf(ft, sizeof(ft), "    floor: not calibrated");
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
        if (web.running() && now - web_state_at >= 100) {   // the iPad (or the next one): what the panel shows, 10 times a second
            web_state_at = now;
            Json j;
            j.str("phase", "run").str("text", last_title).flag("link", link).flag("off", robu_off).flag("restarting", restarting);
            j.num("dir", link ? robu_dir : 0).num("l", robu_left).num("r", robu_right).num("dist", link ? robu_dist : -1);
            j.num("wl", link ? wheel_left : -1, 1).num("wr", link ? wheel_right : -1, 1).num("scale", wheel_scale, 1);
            j.num("stalled", link ? health.stalled : 0).num("speed", speed).num("balance", balance * BALANCE_POINTS);
            j.num("pan", ipan).num("tilt", itilt).flag("camera", camera).num("cam", link ? robu_cam : 0).flag("video", show_video);
            j.num("mode", link && robu_auto ? 2 : auto_req ? 1 : seek_req ? (seek_code ? 4 : 3) : 0);
            j.str("doing", seek_req && seek_code ? MickeySeeker::text(seek_code) : "");
            j.flag("follow", follow.on).flag("seek", seek_req).flag("floor", floor_on).flag("auto", auto_req);
            j.flag("lock", wheel_lock).num("locked", link ? robu_lock : 0).flag("record", ride.on()).num("overlay", overlay).flag("map", map_on);
            j.num("guard", guard_level).num("guardcm", guard_cm);
            j.flag("mac", !held.empty() || std::max(std::fabs(pad.axis(SDL_CONTROLLER_AXIS_RIGHTX)),
                                                    std::fabs(pad.axis(SDL_CONTROLLER_AXIS_RIGHTY))) > STICK_DEADZONE);
            j.num("mic", web.mic_level()).str("heard", voice_pad.heard()).num("heardn", voice_pad.count()).str("voice", !voice_pad.error().empty() ? "error" : voice_pad.ready() ? "on" : "");
            bool so = link && sys_rx && now - sys_rx < SYSTEM_STALE_MS;   // the system panel
            j.flag("sys", so);
            if (so) {
                const Health& h = health;
                j.num("cpu", sys.cpu).num("load", sys.load1, 2).num("ram", sys.ram_used).num("ramall", sys.ram_total);
                j.num("temp", sys.temp, 1).num("up", sys.uptime / 60).num("volt", sys.throttled & 1 ? 2 : sys.throttled & 0x10000 ? 1 : 0);
                j.flag("slow", (sys.throttled & 4) != 0).num("wifi", sys.wifi_dbm).num("wifirate", sys.has_net ? sys.wifi_mbps : -1);
                j.str("ip", sys.ip).str("ssid", sys.ssid).num("rtt", h.rtt_ms);
                j.num("lostup", h.has && h.cmd_expected ? 100.0 * (h.cmd_expected - std::min(h.cmd_rx, h.cmd_expected)) / h.cmd_expected : -1);
                j.num("lostdown", h.down_expected ? 100.0 * (h.down_expected - std::min(h.down_rx, h.down_expected)) / h.down_expected : -1);
                j.num("mhz", h.has ? h.arm_mhz : -1).num("mhzmax", h.arm_max_mhz).num("core", h.core_v, 2);
                j.num("sd", h.has ? h.sd_used : -1, 1).num("sdall", h.sd_total, 1);
                j.num("echo", h.has && h.pings ? 100.0 * h.echoes / h.pings : -1).num("pings", h.pings);
                j.num("ml", h.edges_l >= 0 ? edges_to_m(h.edges_l) : -1, 1).num("mr", h.edges_r >= 0 ? edges_to_m(h.edges_r) : -1, 1);
                j.num("fps", h.cam_on ? h.fps : -1).num("light", h.light < 0 ? -1 : h.light * 100);
            }
            web.state(j.text());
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
                 panel_mode == 2 ? stats_version : 0u, (int)help_shown, panel_mode, (int)sys_ok, (int)lround(sys.cpu), (int)sys.ram_used,
                 (int)lround(sys.temp * 10), sys.wifi_dbm, (int)(sys.uptime / 60), sys.throttled,
                 restarting ? (int)restart->state : robu_off ? 99 : 0,
                 restart_armed ? (armed_shutdown ? 2 : 1) : start_pending ? 3 : 0,
                 dir, speed, drive_speed, (int)held.empty(), stick_dir != 0, balance, (int)link,
                 link ? (int)robu_dist : -2, robu_dir, robu_left, robu_right, ipan, itilt,
                 (int)camera, robu_cam, pad.gc != nullptr, (int)show_video,
                 link ? (int)lround(wheel_left * 10) : -9, link ? (int)lround(wheel_right * 10) : -9);
        if (panel_mode == 2) snprintf(shown_now + strlen(shown_now), sizeof(shown_now) - strlen(shown_now), " h%d %d", robu_pan, robu_tilt);
        snprintf(shown_now + strlen(shown_now), sizeof(shown_now) - strlen(shown_now), " a%d%d m%d%d k%d%d%d f%d%d",
                 robu_auto, (int)auto_req, (int)seek_code, (int)seek_req, (int)wheel_lock, robu_lock, (int)lround(robu_lock_edges),
                 (int)follow.on, (int)floor_on);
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
            snprintf(title, sizeof(title), "ROBU remote - ROBU is shut down (F1 / Start reconnects once it is on)");
        else if (restart_armed)
            snprintf(title, sizeof(title), "ROBU remote - press F2 again to SHUT DOWN ROBU and close the remote");
        else if (start_pending)
            snprintf(title, sizeof(title), "ROBU remote - restarting ROBU... (Start again: SHUT DOWN and close)");
        else if (!link)
            snprintf(title, sizeof(title), "ROBU remote - no reply from %s - speed %s, balance %s",
                     host, spd, bal);
        else if (seek_req && seek_code)
            snprintf(title, sizeof(title), "ROBU FINDING MICKEY: %s  obstacle %s  (LT / n: back to remote control)",
                     MickeySeeker::text(seek_code),
                     robu_dist < 0 ? "none" : (std::to_string((int)robu_dist) + " cm").c_str());
        else if (seek_req)
            snprintf(title, sizeof(title), "ROBU remote - starting Find Mickey...");
        else if (robu_auto) {
            static const char* AUTO_TEXT[6] = {"", "driving", "obstacle: stopping", "scanning for open space",
                                               "turning", "backing up"};
            snprintf(title, sizeof(title), "ROBU AVOIDING OBSTACLES: %s  obstacle %s  (RT / o: back to remote control)",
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
        if (web.here()) strncat(title, "   [iPad]", sizeof(title) - strlen(title) - 1);
        if (strcmp(title, last_title) != 0) {
            SDL_SetWindowTitle(win, title);
            strcpy(last_title, title);
        }

        bool map_shown = false;
        {
            bool seeking;
            {
                std::lock_guard<std::mutex> lock(av_mutex);
                seeking = seeker.on();
                if (seeking && now - map_at >= 500) {
                    map_at = now;
                    seeker.draw_map(map_img, 240, now);
                } else if (!seeking) {
                    map_at = 0;
                }
            }
            if (seeking && map_at == now && !map_img.empty()) {
                cv::cvtColor(map_img, map_bgra, cv::COLOR_BGR2BGRA);   // a little translucent
                std::vector<cv::Mat> ch;
                cv::split(map_bgra, ch);
                ch[3].setTo(215);
                cv::merge(ch, map_bgra);
                map_tex = to_texture(ren, map_tex, map_bgra);
                if (ride.on() && now - map_saved >= 5000) { map_saved = now; ride.map(now, map_img); }
            }
            map_shown = map_on && seeking && map_tex;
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
        bool web_pass = false;   // drawing for the iPad: it shows the telemetry band itself
        auto draw_video = [&] {
        if (show_video) {
            if (tex && !video_waiting) {
                SDL_Rect dst = {0, 0, vid_w, vid_h};
                SDL_RenderCopy(ren, tex, nullptr, &dst);
                // detection boxes and labels, drawn here so the labels are sharp at any size
                double sx = (double)vid_w / std::max(1, frame_w), sy = (double)vid_h / std::max(1, frame_h);
                // the doll Follow Mickey sees, as Mickey: the general model calls it a person or a teddy bear, or nothing
                std::vector<Detection> shown_boxes = video_found;
                cv::Rect doll;
                float doll_score = 0;
                bool doll_shown = detecting && follow.doll_box(now, doll, doll_score);
                if (doll_shown) {
                    shown_boxes.erase(std::remove_if(shown_boxes.begin(), shown_boxes.end(), [&](const Detection& d) {
                        double i = (double)(d.box & doll).area();
                        return i > 0.4 * (d.box.area() + doll.area() - i);
                    }), shown_boxes.end());
                    Detection d;
                    d.voc = 0; d.coco = 77; d.score = doll_score; d.box = doll;
                    shown_boxes.push_back(d);
                }
                for (const Detection& d : shown_boxes) {
                    if (overlay != 0 && overlay != 2) break;   // found for the floor camera only
                    bool is_doll = doll_shown && &d == &shown_boxes.back();
                    int x = (int)lround(d.box.x * sx), y = (int)lround(d.box.y * sy);
                    int w = (int)lround(d.box.width * sx), h = (int)lround(d.box.height * sy);
                    for (int t = 0; t < 2; t++) {
                        if (is_doll) SDL_SetRenderDrawColor(ren, 255, 150, 30, 255);
                        else SDL_SetRenderDrawColor(ren, 40, 210, 90, 255);
                        SDL_Rect r = {x + t, y + t, w - 2 * t, h - 2 * t};
                        SDL_RenderDrawRect(ren, &r);
                    }
                    char name[48];
                    snprintf(name, sizeof(name), "%s  %.0f%%", is_doll ? "Mickey" : class_name(d), d.score * 100);
                    Canvas c;
                    c.reset(1, 1, k, cv::Scalar(90, 210, 40), false);
                    int tw = (int)ceil(c.width(name, 13, true)) + 10;
                    c.reset(tw, 19, k, is_doll ? cv::Scalar(30, 150, 255) : cv::Scalar(90, 210, 40), false);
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
                {   // the person carrying Mickey (Follow Mickey's CARRIER: it follows them): an orange box
                    cv::Rect cb;
                    if (follow.carrier_box(now, cb)) {
                        SDL_SetRenderDrawColor(ren, 255, 140, 0, 255);
                        for (int t = 0; t < 3; t++) {
                            SDL_Rect r = {(int)lround(cb.x * sx) + t, (int)lround(cb.y * sy) + t,
                                          (int)lround(cb.width * sx) - 2 * t, (int)lround(cb.height * sy) - 2 * t};
                            SDL_RenderDrawRect(ren, &r);
                        }
                    }
                }
                if (guard_level) {   // remote control: something close ahead: a frame round the video and a banner
                    Uint8 gr = guard_level == 2 ? 240 : 250, gg = guard_level == 2 ? 50 : 200, gb = guard_level == 2 ? 40 : 40;
                    SDL_SetRenderDrawColor(ren, gr, gg, gb, 255);
                    int bh = web_pass ? vid_h : vid_h - HUD_H;
                    for (int t = 0; t < 5; t++) {
                        SDL_Rect r = {t, t, vid_w - 2 * t, bh - 2 * t};
                        SDL_RenderDrawRect(ren, &r);
                    }
                    char gt[64];
                    snprintf(gt, sizeof(gt), "OBSTACLE  %.0f cm%s", guard_cm,
                             guard_stop ? "  -  stopped" : guard_slow ? "  -  slowing" : "");
                    cv::Scalar bg(gb, gg, gr);
                    Canvas c;
                    c.reset(1, 1, k, bg, false);
                    int tw = (int)ceil(c.width(gt, 16, true)) + 20;
                    c.reset(tw, 28, k, bg, false);
                    c.text(gt, 10, 20, 16, guard_level == 2 ? cv::Scalar(255, 255, 255) : cv::Scalar(20, 20, 20), true);
                    SDL_Texture* lt = to_texture(ren, nullptr, c.m);
                    if (lt) {
                        SDL_Rect r = {vid_w / 2 - tw / 2, bh - 28 - 10, tw, 28};
                        SDL_RenderCopy(ren, lt, nullptr, &r);
                        SDL_DestroyTexture(lt);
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
            if (!web_pass) {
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
            if (map_shown) {   // Find Mickey's floor map, top right
                int side = std::max(120, vid_h * 2 / 5);
                SDL_Rect mr = {vid_w - side - 8, 8, side, side};
                SDL_RenderCopy(ren, map_tex, nullptr, &mr);
            }
        }
        };
        // for the iPad: the same video and overlays, drawn at its size into a picture of their own
        if (new_frame && show_video && tex && !video_waiting && web.wants_frame()) {
            if (!web_tex)
                web_tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_TARGET, WEB_VIDEO_W, WEB_VIDEO_H);
            if (web_tex && SDL_SetRenderTarget(ren, web_tex) == 0) {
                int w0 = vid_w, h0 = vid_h;
                vid_w = WEB_VIDEO_W;
                vid_h = WEB_VIDEO_H;
                web_pass = true;
                SDL_RenderSetScale(ren, 1, 1);
                draw_video();
                web_pass = false;
                vid_w = w0;
                vid_h = h0;
                cv::Mat shot(WEB_VIDEO_H, WEB_VIDEO_W, CV_8UC3);
                bool ok = SDL_RenderReadPixels(ren, nullptr, SDL_PIXELFORMAT_BGR24, shot.data, (int)shot.step) == 0;
                SDL_SetRenderTarget(ren, nullptr);
                SDL_RenderSetScale(ren, (float)k, (float)k);
                if (ok) web.frame(shot);
            }
        }
        fill(ren, 0, 0, win_w, win_h, (Uint8)BG[2], (Uint8)BG[1], (Uint8)BG[0]);
        draw_video();
        // the control panel (draw_panel): status, who drives, the modes, the drive pad (what the
        // controls ask for, or what ROBU does while it avoids obstacles) and the telemetry
        if (panel_shown()) {
            PanelState ps;
            ps.speed_text = spd;
            ps.balance_text = bal;
            ps.obstacle_text = !link ? "--" : robu_dist < 0 ? "none" : std::to_string((int)lround(robu_dist)) + " cm";
            ps.speed = speed;
            ps.drive_speed = drive_speed;
            ps.stick = stick_driving;
            ps.balance = balance;
            ps.pan = ipan;
            ps.tilt = itilt;
            ps.self = link && robu_auto;
            ps.dir = ps.self ? robu_dir : dir;
            ps.cam = !camera ? 0 : !link ? 3 : robu_cam == 1 ? 1 : robu_cam == 2 ? 2 : 3;
            ps.gamepad = pad.gc != nullptr;
            ps.link = link;
            ps.dist = robu_dist;
            // who drives: 0 remote control, 1/2 obstacle avoidance starting/on, 3/4 Find Mickey
            // starting/on; and each mode's chip (0 off, 1 asked for, 2 on)
            ps.mode = link && robu_auto ? 2 : auto_req ? 1 : seek_req ? (seek_code ? 4 : 3) : 0;
            ps.pm.follow = follow.on ? 2 : 0;
            ps.pm.find = seek_req ? (seek_code ? 2 : 1) : 0;
            ps.pm.floor = floor_on ? 2 : 0;
            ps.pm.avoid = link && robu_auto ? 2 : auto_req ? 1 : 0;
            if (voice_mac.on()) ps.voice = !voice_mac.ready() ? "voice: starting" : voice_mac.heard().empty() ? "voice: listening" : voice_mac.heard();
            char pk[200];
            snprintf(pk, sizeof(pk), "%s%s|%s|%s|%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d", kk, spd, bal,
                     ps.obstacle_text.c_str(), ps.speed, ps.drive_speed, (int)ps.stick, ps.balance, ps.pan, ps.tilt,
                     (int)ps.self, ps.dir, ps.cam, (int)ps.gamepad, (int)link, link ? (int)lround(robu_dist) : -2,
                     ps.mode, ps.pm.follow, ps.pm.find, ps.pm.floor, ps.pm.avoid);
            if (panel_t.stale(std::string(pk) + "|" + ps.voice)) {
                panel_t.c.reset(PANEL_W, WHEELS_Y, k, BG, false);
                draw_panel(panel_t.c, ps);
                panel_t.upload(ren);
            }
            panel_t.draw(ren, ox, 0, PANEL_W, WHEELS_Y);
        }

        // wheel speeds below the controls when there is no video to draw them on
        if (!show_video) {   // (the panel is always shown then)
            char wk[64];
            snprintf(wk, sizeof(wk), "%s%d %d %d %d", kk, (int)link, link ? (int)lround(wheel_left * 10) : -9,
                     link ? (int)lround(wheel_right * 10) : -9, (int)wheel_scale);
            if (wheels_t.stale(wk)) {
                wheels_t.c.reset(PANEL_W, WHEELS_H, k, BG, false);
                draw_wheels(wheels_t.c, link, wheel_left, wheel_right, wheel_scale);
                wheels_t.upload(ren);
            }
            wheels_t.draw(ren, ox, WHEELS_Y, PANEL_W, WHEELS_H);
        }
        if (panel_mode == 2 && panel_shown()) {   // ROBU's Pi, the link, the sensors
            char sk[64];
            snprintf(sk, sizeof(sk), "%s%u %d %d", kk, stats_version, (int)(link && sys_ok), (int)link);
            if (stats_t.stale(sk)) {
                stats_t.c.reset(PANEL_W, STATS_H, k, BG, false);
                draw_stats(stats_t.c, link && sys_ok, sys, health, link);
                stats_t.upload(ren);
            }
            stats_t.draw(ren, ox, WHEELS_Y + (show_video ? 0 : WHEELS_H), PANEL_W, STATS_H);
            bool head_known = link && robu_pan >= 0;
            snprintf(sk, sizeof(sk), "%s%d %d %d", kk, (int)head_known, robu_pan, robu_tilt);
            if (head_t.stale(sk)) {
                head_t.c.reset(PANEL_W, HEAD_H, k, BG, false);
                draw_head(head_t.c, head_known, robu_pan, robu_tilt);
                head_t.upload(ren);
            }
            head_t.draw(ren, ox, WHEELS_Y + (show_video ? 0 : WHEELS_H) + STATS_H, PANEL_W, HEAD_H);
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
    web.state(Json().str("phase", "closed").str("text", "The remote on the Mac was closed").text());
    if (web.here()) SDL_Delay(150);   // for it to get there
    web.stop();
    net_run = false;
    net.join();
    close(sock);
    ride.stop();
    voice_mac.stop();
    voice_pad.stop();
    detection.stop();
    video.stop();
    if (tex) SDL_DestroyTexture(tex);
    if (map_tex) SDL_DestroyTexture(map_tex);
    if (web_tex) SDL_DestroyTexture(web_tex);
    for (CachedTexture* t : {&hud_t, &stats_t, &head_t, &help_t, &wheels_t, &panel_t, &info_t, &waiting_t})
        t->destroy();
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();
    printf(quit_robu ? "RCBot3 told to quit. Remote closed.\n" : "Remote closed.\n");
    return 0;
}
