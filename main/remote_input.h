// remote_input.h: rc_remote3's input: the gamepad, the drive keys, and the questions asked in the
// terminal (or answered with the gamepad) at start and after a failed connection.

#ifndef REMOTE_INPUT_H
#define REMOTE_INPUT_H

#include <SDL.h>
#include <netdb.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>

// gamepad
static const double STICK_DEADZONE = 0.15;   // stick travel ignored around the centre
static const double DRIVE_EXPO = 2.5;        // drive speed ~ push^2.5: gentle first part of the travel
static const double DRIVE_SWITCH = 1.3;      // a stick on a diagonal keeps its direction until the
                                             // other axis is this much larger (no flicker)
static const double CAMERA_EXPO = 2.0;       // camera speed ~ push^2
static const Uint32 DPAD_REPEAT_DELAY_MS = 400, DPAD_REPEAT_MS = 100;
static const Uint32 DOUBLE_PRESS_MS = 400;      // a stick's second click within this: right the straight lock, left the voice control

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

// the start questions on the iPad too (web_remote.h): show puts one there, answer gives 1 yes, 0 no,
// -1 no answer yet
struct RemoteAsk {
    std::function<void(const std::string&)> show;
    std::function<int()> answer;
};
static RemoteAsk g_ask;

// y/n typed in the terminal, or Y/B on the gamepad: 1 yes, 0 no, -1 Ctrl-C (SDL2 turns
// Ctrl-C into a quit event once it has started)
static int ask_yes_no(const char* question, bool without_terminal, Gamepad& pad) {
    if (!isatty(STDIN_FILENO)) return without_terminal ? 1 : 0;
    printf("%s (y/n%s) ", question, pad.gc ? ", or Y/B on the gamepad" : "");
    fflush(stdout);
    if (g_ask.show) g_ask.show(question);
    for (;;) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            pad.handle(e);
            if (e.type == SDL_QUIT) { printf("\n"); return -1; }
            if (pad.pressed(e, SDL_CONTROLLER_BUTTON_Y)) { printf("y (gamepad)\n"); return 1; }
            if (pad.pressed(e, SDL_CONTROLLER_BUTTON_B)) { printf("n (gamepad)\n"); return 0; }
        }
        int a = g_ask.answer ? g_ask.answer() : -1;
        if (a >= 0) { printf("%s (iPad)\n", a ? "y" : "n"); return a; }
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
        int a = !choice && g_ask.answer ? g_ask.answer() : -1;
        if (a >= 0) choice = a ? 'y' : 'n';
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
        if (g_ask.show) g_ask.show("Could not connect to ROBU. Try again?");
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

static int key_direction(SDL_Keycode k) {
    switch (k) {
    case SDLK_w: return 1;
    case SDLK_a: return 2;
    case SDLK_d: return 3;
    case SDLK_s: return 4;
    }
    return 0;
}

#endif
