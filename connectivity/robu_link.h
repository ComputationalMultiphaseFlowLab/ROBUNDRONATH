// robu_link.h: rc_remote3's link to ROBU: start RCBot3 there over ssh (passwordless, as root),
// the UDP socket for commands and telemetry, and restarting or shutting down ROBU's Pi.

#ifndef ROBU_LINK_H
#define ROBU_LINK_H

#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

static const char* DEFAULT_HOST = "192.168.1.9";
static const char* DEFAULT_PORT = "9100";
static const char* ROBU_USER = "root";
static const char* ROBU_DIR = "/root/AutoBot18";
// restart: after the reboot command ROBU is going down for RESTART_DOWN_S, then the remote
// waits up to RESTART_WAIT_S for it to come back
static const int RESTART_DOWN_S = 15;           // after the reboot command: ROBU is going down
static const int RESTART_WAIT_S = 180;          // then give up if ROBU is not back after this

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
        "if [ ! RCBot3.exe -nt main/RCBot3.cpp ]; then echo \"Building RCBot3 on ROBU (about a minute)...\";"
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

// Before connecting, if the user wants it: the Mac's code copied to ROBU (tools/mirror_to_robu.sh in repo), and
// there the programs the remote uses built again: RCBot3 (driving, the head, the sensors) and client (the camera).
// Each only if its sources are not those it was last built from here: compared by content (build/*.src), as ROBU's
// clock may be wrong after it was off. A RCBot3 still running is stopped first, or the old one would go on.
enum { UPDATE_DONE, UPDATE_FAILED, UPDATE_NO_ROBU };
static int update_robu(const std::string& repo, const std::string& host) {
    // runs a command and prints what it says; its exit status (-1: could not run)
    auto run = [](const std::string& cmd, const char* stop_at, const char* bad, bool& bad_seen) {
        FILE* p = popen(cmd.c_str(), "r");
        if (!p) return -1;
        char line[1024];
        bool quiet = false;
        while (fgets(line, sizeof(line), p)) {
            if (stop_at && !strncmp(line, stop_at, strlen(stop_at))) quiet = true;
            if (bad && !strncmp(line, bad, strlen(bad))) { bad_seen = true; continue; }
            if (!quiet) { printf("  %s", line); fflush(stdout); }
        }
        int status = pclose(p);
        return status != -1 && WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    };
    bool bad = false;
    printf("Updating ROBU's code...\n");
    fflush(stdout);
    setenv("ROBU_HOST", host.c_str(), 1);
    setenv("ROBU_DIR", ROBU_DIR, 1);
    if (run("\"" + repo + "/tools/mirror_to_robu.sh\" 2>&1", "Only on ROBU", nullptr, bad) != 0) {
        printf("ROBU's code was not updated.\n");
        fflush(stdout);
        return UPDATE_NO_ROBU;
    }
    // no single quotes inside: the whole script travels in single quotes
    std::string script =
        std::string("cd ") + ROBU_DIR + " || exit 1\n"
        "busy=$(pgrep -lx \"RCBot2.exe|CRAZYBot.exe|GETBALL.exe|straight_cal.exe|burst_cal.exe\" | tr \"\\n\" \" \")\n"
        "if [ -n \"$busy\" ]; then echo \"Not building: ROBU is running $busy\"; echo UPDATE_BAD; exit 0; fi\n"
        "mkdir -p build\n"
        "sum() { cat \"$@\" | md5sum; }\n"
        "a=$(sum Makefile main/RCBot3.cpp motor/*.h motor/*.cpp sensors/*.h)\n"
        "b=$(sum Makefile connectivity/Client.cpp connectivity/PracticalSocket.* connectivity/config.h)\n"
        "ra=1; rb=1\n"
        "[ -x RCBot3.exe ] && [ \"$a\" = \"$(cat build/RCBot3.src 2>/dev/null)\" ] && ra=0\n"
        "[ -x client.exe ] && [ \"$b\" = \"$(cat build/client.src 2>/dev/null)\" ] && rb=0\n"
        "if [ $ra$rb = 00 ]; then echo \"ROBU programs are up to date: nothing to build\"; exit 0; fi\n"
        "if pidof RCBot3.exe >/dev/null; then\n"
        "  echo \"Stopping the RCBot3 that is still running...\"\n"
        "  kill -TERM $(pidof RCBot3.exe client.exe); i=0\n"
        "  while [ $i -lt 30 ] && pidof RCBot3.exe >/dev/null; do sleep 0.2; i=$((i+1)); done\n"
        "  if pidof RCBot3.exe >/dev/null; then echo \"It does not stop: not building\"; echo UPDATE_BAD; exit 0; fi\n"
        "fi\n"
        "pa=; pb=\n"
        "if [ $ra = 1 ]; then echo \"Building RCBot3 (driving, head, sensors)...\"; rm -f build/RCBot3.src;"
        " make -B RCBOT3 >/tmp/rcbot3_build.log 2>&1 & pa=$!; fi\n"
        "if [ $rb = 1 ]; then echo \"Building client (camera)...\"; rm -f build/client.src;"
        " make -B client >/tmp/client_build.log 2>&1 & pb=$!; fi\n"
        "if [ -n \"$pa\" ]; then if wait $pa; then echo \"$a\" >build/RCBot3.src; echo \"RCBot3 built\";"
        " else echo \"RCBot3 NOT built:\"; grep -i error /tmp/rcbot3_build.log | head -5; echo UPDATE_BAD; fi; fi\n"
        "if [ -n \"$pb\" ]; then if wait $pb; then echo \"$b\" >build/client.src; echo \"client built\";"
        " else echo \"client NOT built:\"; grep -i error /tmp/client_build.log | head -5; echo UPDATE_BAD; fi; fi\n";
    int rc = run(std::string("ssh -o BatchMode=yes -o ConnectTimeout=5 -o LogLevel=ERROR ") + ROBU_USER + "@" + host +
                 " '" + script + "' 2>&1", nullptr, "UPDATE_BAD", bad);
    if (rc != 0) printf("ROBU was lost while its programs were built.\n");
    else printf(bad ? "ROBU's code is updated, but not all its programs are.\n" : "ROBU is up to date.\n");
    fflush(stdout);
    return rc != 0 ? UPDATE_NO_ROBU : bad ? UPDATE_FAILED : UPDATE_DONE;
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

// The robot programs on ROBU: before a reboot or shutdown each is asked to quit (SIGTERM: it stops
// its motors and camera and releases its pins), and given ROBU_STOP_WAIT_S to do so
static const char* ROBU_PROGRAMS = "RCBot3.exe GETBALL.exe client.exe straight_cal.exe burst_cal.exe";
static const int ROBU_STOP_WAIT_S = 6;
static std::string robu_stop_programs() {
    char cmd[512];
    snprintf(cmd, sizeof(cmd),
             "p=$(pidof %s); [ -n \"$p\" ] && kill -TERM $p; "
             "i=0; while [ $i -lt %d ] && pidof %s >/dev/null; do sleep 0.2; i=$((i+1)); done; "
             "p=$(pidof %s); [ -n \"$p\" ] && kill -KILL $p; ",
             ROBU_PROGRAMS, ROBU_STOP_WAIT_S * 5, ROBU_PROGRAMS, ROBU_PROGRAMS);
    return cmd;
}

// Restart ROBU (gamepad Start / F1, once): close its programs, reboot its Pi over ssh, wait until
// it is back, start RCBot3 again. Shut ROBU down (Start / F1 twice, F2 twice): close its programs,
// power its Pi off (the remote then closes).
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
            printf("Closing ROBU's programs...\n");
            fflush(stdout);
            if (!ssh_ok(host, robu_stop_programs() + "sync; (sleep 1; poweroff) >/dev/null 2>&1 &")) {
                printf("Cannot reach ROBU over ssh to shut it down.\n");
                fflush(stdout);
                state = FAILED;
                return;
            }
            // the Pi is off when it stops answering ping-less ssh; give it time to halt
            std::this_thread::sleep_for(std::chrono::seconds(RESTART_DOWN_S));
            printf("ROBU is shut down: wait until its green light stops blinking, then switch\n"
                   "off its power. To drive again: switch it on and start the remote.\n");
            fflush(stdout);
            state = OFF;
            return;
        }
        if (action == REBOOT) {
            printf("Restarting ROBU: rebooting its Pi...\n");
            fflush(stdout);
            if (!ssh_ok(host, robu_stop_programs() + "sync; (sleep 1; reboot) >/dev/null 2>&1 &")) {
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

#endif
