// web_remote.h: the iPad app's server in rc_remote3. It serves the pages in web/ over HTTPS, takes the
// iPad's sticks and buttons over a WebSocket, and sends it the state and the video with its overlays.
//
// All the computing stays in rc_remote3: the iPad's sticks go where the gamepad's go, its buttons call
// the functions the keys call. Nothing leaves the local network:
//   * only private (local network) addresses are answered, over IPv4 only
//   * TLS, with the certificate tools/ipad_cert.sh makes (in ~/ROBU_runs/ipad); without it no server
//   * an iPad must be paired once with the 6-digit code printed in the terminal; it then keeps a
//     random key, of which only the hash is kept here (paired.txt)
// One iPad at a time: a new one takes over from the one before.
//
// The iPad sends its sticks 20 times a second while the app is open. RCBot3's own watchdog cannot see the
// iPad go (this program keeps sending to ROBU), so input() is zero once WEB_SILENT_MS pass without
// a message, and messages held up on the way for longer than that are thrown away.

#ifndef WEB_REMOTE_H
#define WEB_REMOTE_H

#include <opencv2/core.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

static const int WEB_PORT = 8443;
static const unsigned WEB_SILENT_MS = 300;       // the sticks count as let go after this long without a message
static const unsigned WEB_MODE_LOST_MS = 1500;   // Find Mickey / obstacle avoidance started on the iPad end after this
static const int WEB_VIDEO_W = 800, WEB_VIDEO_H = 600;

// sticks as SDL's: -1..1, up and left negative
struct WebInput { double drive_x = 0, drive_y = 0, cam_x = 0, cam_y = 0; };

// one flat JSON object
class Json {
public:
    Json& num(const char* k, double v, int digits = 0) {
        char t[48];
        if (!std::isfinite(v)) snprintf(t, sizeof(t), "null");
        else snprintf(t, sizeof(t), "%.*f", digits, v);
        return raw(k, t);
    }
    Json& flag(const char* k, bool v) { return raw(k, v ? "true" : "false"); }
    Json& str(const char* k, const std::string& v) {
        std::string t = "\"";
        for (unsigned char c : v) {
            if (c == '"' || c == '\\') { t += '\\'; t += (char)c; }
            else if (c < 0x20 || c >= 0x7f) {   // (names from outside may not be UTF-8: byte by byte)
                char u[8];
                snprintf(u, sizeof(u), "\\u%04x", c);
                t += u;
            } else t += (char)c;
        }
        return raw(k, t + "\"");
    }
    std::string text() const { return "{" + s_ + "}"; }

private:
    Json& raw(const char* k, const std::string& v) {
        s_ += (s_.empty() ? "\"" : ",\"") + std::string(k) + "\":" + v;
        return *this;
    }
    std::string s_;
};

#ifdef WITH_IPAD
class WebRemote {
public:
    WebRemote();
    ~WebRemote();
    // pages: the web/ folder; keys: the folder with server.crt, server.key and paired.txt
    bool start(const std::string& pages, const std::string& keys, int port, std::string& error);
    void stop();
    bool running() const;
    std::string code() const;                // the pairing code
    bool here() const;                       // a paired iPad is connected
    unsigned silent_ms() const;              // since its last message (that was not late)
    WebInput input() const;                  // its sticks; zero when it is silent
    std::vector<std::string> commands();     // the buttons pressed since the last call
    void state(const std::string& json);     // for the iPad; the newest one is kept for the next iPad
    bool wants_frame() const;                // the iPad has shown the frames before
    void frame(const cv::Mat& bgr);
    double mic_level() const;                // its microphone: loudness, dB below full scale (-99: no sound)
    std::vector<int16_t> sound();            // its microphone's sound since the last call (16 kHz mono), for voice control

    struct Impl;

private:
    std::shared_ptr<Impl> p_;
};
#else   // built without Boost and OpenSSL: no iPad app
class WebRemote {
public:
    bool start(const std::string&, const std::string&, int, std::string& e) { e = "built without Boost and OpenSSL"; return false; }
    void stop() {}
    bool running() const { return false; }
    std::string code() const { return ""; }
    bool here() const { return false; }
    unsigned silent_ms() const { return 1u << 30; }
    WebInput input() const { return {}; }
    std::vector<std::string> commands() { return {}; }
    void state(const std::string&) {}
    bool wants_frame() const { return false; }
    void frame(const cv::Mat&) {}
    double mic_level() const { return -99; }
    std::vector<int16_t> sound() { return {}; }
};
#endif

#endif
