// web_remote.cpp: see web_remote.h. One thread runs all connections (Boost.Asio), another encodes the video.

#include "web_remote.h"
#include <boost/asio.hpp>
#include <boost/asio/ssl.hpp>
#include <boost/beast.hpp>
#include <boost/beast/ssl.hpp>
#include <openssl/rand.h>
#include <openssl/sha.h>
#include <opencv2/imgcodecs.hpp>
#include <sys/stat.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = asio::ip::tcp;
using error_code = boost::system::error_code;
using TlsStream = asio::ssl::stream<beast::tcp_stream>;

static const int MAX_CONNECTIONS = 24;
static const int MAX_WRONG_CODES = 5;              // then a new code, and no pairing for a minute
static const double PAIR_LOCK_MS = 60000;
static const int FRAMES_UNDERWAY = 2;              // frames sent but not yet shown on the iPad
static const double ALL_LATE_MS = 3000;            // every message late for this long: connect again

static double now_ms() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static std::string hex(const unsigned char* d, size_t n) {
    std::string s;
    char t[3];
    for (size_t i = 0; i < n; i++) { snprintf(t, sizeof(t), "%02x", d[i]); s += t; }
    return s;
}
static std::string sha256(const std::string& s) {
    unsigned char d[SHA256_DIGEST_LENGTH];
    SHA256((const unsigned char*)s.data(), s.size(), d);
    return hex(d, sizeof(d));
}
static std::string random_key() {
    unsigned char d[32];
    return RAND_bytes(d, sizeof(d)) == 1 ? hex(d, sizeof(d)) : "";
}
static std::string random_code() {
    unsigned v = 0;
    do {
        if (RAND_bytes((unsigned char*)&v, sizeof(v)) != 1) return "";
    } while (v >= 4294000000u);   // every code equally likely
    char t[8];
    snprintf(t, sizeof(t), "%06u", v % 1000000u);
    return t;
}
static bool local_address(const asio::ip::address& a) {
    if (!a.is_v4()) return false;
    unsigned v = a.to_v4().to_uint();
    return (v >> 24) == 127 || (v >> 24) == 10 || (v >> 20) == 0xac1 || (v >> 16) == 0xc0a8 || (v >> 16) == 0xa9fe;
}

struct WsSession;

struct WebRemote::Impl : std::enable_shared_from_this<WebRemote::Impl> {
    asio::io_context io{1};
    asio::ssl::context tls{asio::ssl::context::tls_server};
    tcp::acceptor acceptor{io};
    std::string pages, keys;
    std::thread thread, encoder;
    std::atomic<bool> running{false};
    std::atomic<int> connections{0};

    // connections' thread only
    std::shared_ptr<WsSession> client;
    std::set<std::string> paired;
    int wrong = 0;
    double locked_until = 0;

    mutable std::mutex mutex;   // guards the following
    std::string code, last_state = "{}";
    WebInput in;
    double heard = -1e12;
    std::vector<std::string> cmds;
    std::vector<int16_t> spoken;

    std::atomic<bool> here{false};
    std::atomic<int> underway{0};
    std::atomic<double> mic_db{-99}, mic_at{-1e12};

    std::mutex frame_mutex;
    std::condition_variable frame_cv;
    cv::Mat frame;                       // under frame_mutex
    std::atomic<bool> frame_waiting{false};

    void accept();
    void encode();
    // 1 paired already, 2 paired now (key set), 0 wrong, -1 locked
    int check(const std::string& kind, const std::string& secret, std::string& key);
    void joined(const std::shared_ptr<WsSession>& s);
    void left(WsSession* s);
    void send_state();
    void send_frame(const std::shared_ptr<std::string>& jpeg);
};

struct Counted {   // counts the open connections
    std::shared_ptr<WebRemote::Impl> srv;
    explicit Counted(std::shared_ptr<WebRemote::Impl> s) : srv(std::move(s)) { srv->connections++; }
    ~Counted() { srv->connections--; }
};

// ---- the iPad's WebSocket ----
// from the iPad, text: "<its clock, ms> <word> ...": in dx dy cx cy | cmd <name> [value] | bye
//   first of all: "<clock> key <key>" or "<clock> code <6 digits>";  "ack" a frame shown
//   binary: its microphone, while "Hold to talk" is held: its clock (a double, ms), then 16 kHz 16-bit samples
// to the iPad, text: the state (JSON), {"paired":...}, {"refused":...}, {"replaced":true}; binary: a JPEG
struct WsSession : std::enable_shared_from_this<WsSession> {
    std::shared_ptr<WebRemote::Impl> srv;
    std::shared_ptr<Counted> counted;
    websocket::stream<TlsStream> ws;
    asio::steady_timer timer;
    beast::flat_buffer buf;
    std::deque<std::string> control;
    std::string state_out, writing;
    std::shared_ptr<std::string> frame_out, frame_writing;
    bool have_state = false, busy = false, trusted = false, closing = false, closed = false;
    double clock_offset = 1e18, clock_at = 0, late_since = 0;

    WsSession(TlsStream&& s, std::shared_ptr<WebRemote::Impl> i, std::shared_ptr<Counted> c)
        : srv(std::move(i)), counted(std::move(c)), ws(std::move(s)), timer(ws.get_executor()) {}

    void run(http::request<http::string_body> req) {
        beast::get_lowest_layer(ws).expires_never();
        websocket::stream_base::timeout t = websocket::stream_base::timeout::suggested(beast::role_type::server);
        t.idle_timeout = std::chrono::seconds(10);
        t.keep_alive_pings = true;
        ws.set_option(t);
        ws.read_message_max(64 * 1024);
        ws.auto_fragment(false);
        auto r = std::make_shared<http::request<http::string_body>>(std::move(req));
        ws.async_accept(*r, [self = shared_from_this(), r](error_code ec) {
            if (ec) return;
            self->timer.expires_after(std::chrono::seconds(10));   // to say who it is
            self->timer.async_wait([self](error_code e) { if (!e && !self->trusted) self->drop(); });
            self->read();
        });
    }
    void drop() {
        if (closed) return;
        closed = true;
        timer.cancel();
        srv->left(this);
        error_code ec;
        beast::get_lowest_layer(ws).socket().close(ec);
    }
    void read() {
        ws.async_read(buf, [self = shared_from_this()](error_code ec, size_t) {
            if (ec || self->closed) { self->drop(); return; }
            if (self->ws.got_binary()) self->sound();
            else self->message(beast::buffers_to_string(self->buf.data()));
            self->buf.consume(self->buf.size());
            if (!self->closed) self->read();
        });
    }
    void sound() {
        if (!trusted) { drop(); return; }
        if (srv->client.get() != this || buf.size() < 8 || buf.size() % 2) return;
        const unsigned char* d = (const unsigned char*)buf.data().data();
        double t;
        memcpy(&t, d, 8);
        if (!std::isfinite(t) || late(t) || closed) return;   // old sound must not become a move
        d += 8;
        size_t n = (buf.size() - 8) / 2;
        double sum = 0;
        for (size_t i = 0; i < n; i++) {
            int16_t v;
            memcpy(&v, d + 2 * i, 2);
            sum += (double)v * v;
        }
        srv->mic_db = n && sum > 0 ? std::max(-99.0, 10 * log10(sum / n / (32768.0 * 32768.0))) : -99.0;
        srv->mic_at = now_ms();
        std::lock_guard<std::mutex> lock(srv->mutex);
        if (srv->spoken.size() > 32000) srv->spoken.clear();   // nobody takes it
        size_t had = srv->spoken.size();
        srv->spoken.resize(had + n);
        if (n) memcpy(srv->spoken.data() + had, d, n * 2);
    }
    // held up on the way (Wi-Fi) for longer than WEB_SILENT_MS: what it asked for is out of date. The
    // quickest message so far gives the difference of the clocks (let rise slowly: the clocks drift)
    bool late(double t) {
        double now = now_ms(), off = now - t;
        clock_offset = std::min(clock_offset + 0.0002 * (now - clock_at), off);
        clock_at = now;
        bool l = off - clock_offset > WEB_SILENT_MS;
        if (!l) late_since = 0;
        else if (!late_since) late_since = now;
        else if (now - late_since > ALL_LATE_MS) drop();
        return l;
    }
    void message(const std::string& m) {
        if (m == "ack") {
            if (trusted && srv->client.get() == this) srv->underway = std::max(0, srv->underway - 1);
            return;
        }
        std::istringstream is(m);
        double t = 0;
        std::string word;
        if (!(is >> t >> word) || !std::isfinite(t)) return;
        bool l = late(t);
        if (closed) return;
        if (!trusted) {
            std::string secret, key;
            is >> secret;
            int ok = closing ? 0 : srv->check(word, secret, key);
            if (ok <= 0) {
                if (closing) return;
                closing = true;
                say(Json().str("refused", ok < 0 ? "locked" : word == "key" ? "key" : "code").text());
                return;
            }
            trusted = true;
            timer.cancel();
            say(Json().str("paired", key).text());
            srv->joined(shared_from_this());
            return;
        }
        if (srv->client.get() != this) return;   // another iPad took over
        if (word == "bye") { drop(); return; }
        std::string rest;
        std::getline(is, rest);
        rest.erase(0, rest.find_first_not_of(' '));
        if (l && !(word == "cmd" && rest == "stop")) return;
        if (word == "in") {
            double v[4];
            if (sscanf(rest.c_str(), "%lf %lf %lf %lf", &v[0], &v[1], &v[2], &v[3]) != 4) return;
            for (double& x : v) {
                if (!std::isfinite(x)) return;
                x = std::max(-1.0, std::min(1.0, x));
            }
            std::lock_guard<std::mutex> lock(srv->mutex);
            srv->in = {v[0], v[1], v[2], v[3]};
            srv->heard = now_ms();
        } else if (word == "cmd" && rest.size() < 32) {
            std::lock_guard<std::mutex> lock(srv->mutex);
            if (rest == "stop") srv->in = WebInput();
            if (srv->cmds.size() < 64) srv->cmds.push_back(rest);
        }
    }
    void say(const std::string& s) { control.push_back(s); write(); }
    void write() {
        if (busy || closed) return;
        bool binary = false;
        if (!control.empty()) { writing = control.front(); control.pop_front(); }
        else if (closing) { drop(); return; }
        else if (have_state) { writing.swap(state_out); have_state = false; }
        else if (frame_out) { frame_writing.swap(frame_out); frame_out.reset(); binary = true; }
        else return;
        busy = true;
        ws.binary(binary);
        ws.async_write(binary ? asio::buffer(*frame_writing) : asio::buffer(writing),
                       [self = shared_from_this()](error_code ec, size_t) {
            self->busy = false;
            if (ec) self->drop();
            else self->write();
        });
    }
};

// ---- the pages ----
struct HttpSession : std::enable_shared_from_this<HttpSession> {
    std::shared_ptr<WebRemote::Impl> srv;
    std::shared_ptr<Counted> counted;
    TlsStream stream;
    beast::flat_buffer buf;
    std::unique_ptr<http::request_parser<http::string_body>> parser;
    http::response<http::string_body> res;

    HttpSession(tcp::socket s, std::shared_ptr<WebRemote::Impl> i)
        : srv(i), counted(std::make_shared<Counted>(i)), stream(beast::tcp_stream(std::move(s)), i->tls) {}

    void run() {
        beast::get_lowest_layer(stream).expires_after(std::chrono::seconds(10));
        stream.async_handshake(asio::ssl::stream_base::server, [self = shared_from_this()](error_code ec) {
            if (!ec) self->read();
        });
    }
    void read() {
        parser = std::make_unique<http::request_parser<http::string_body>>();
        parser->header_limit(8 * 1024);
        parser->body_limit(1024);
        beast::get_lowest_layer(stream).expires_after(std::chrono::seconds(20));
        http::async_read(stream, buf, *parser, [self = shared_from_this()](error_code ec, size_t) {
            if (!ec) self->answer();
        });
    }
    void answer() {
        auto req = parser->release();
        std::string host(req[http::field::host]), path(req.target());
        path = path.substr(0, path.find('?'));
        bool host_ok = !host.empty() && host.size() < 128 &&
            host.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-:") == std::string::npos;
        if (host_ok && websocket::is_upgrade(req)) {
            // only from our own page
            if (path != "/ws" || std::string(req[http::field::origin]) != "https://" + host) return;
            std::make_shared<WsSession>(std::move(stream), srv, counted)->run(std::move(req));
            return;
        }
        struct Page { const char *path, *file, *type; };
        static const Page PAGES[] = {{"/", "index.html", "text/html; charset=utf-8"},
                                     {"/app.js", "app.js", "text/javascript; charset=utf-8"},
                                     {"/mic.js", "mic.js", "text/javascript; charset=utf-8"},
                                     {"/style.css", "style.css", "text/css; charset=utf-8"},
                                     {"/manifest.webmanifest", "manifest.webmanifest", "application/manifest+json"},
                                     {"/icon.png", "icon.png", "image/png"}};
        res = {};
        res.version(req.version());
        res.result(http::status::not_found);
        res.set(http::field::content_type, "text/plain");
        if (!host_ok) res.result(http::status::bad_request);
        else if (req.method() != http::verb::get) res.result(http::status::method_not_allowed);
        else for (const Page& p : PAGES) {
            if (path != p.path) continue;
            std::ifstream f(srv->pages + "/" + p.file, std::ios::binary);
            if (!f) break;
            res.body().assign(std::istreambuf_iterator<char>(f), {});
            res.result(http::status::ok);
            res.set(http::field::content_type, p.type);
            break;
        }
        res.set(http::field::cache_control, "no-store");
        res.set("X-Content-Type-Options", "nosniff");
        res.set("Referrer-Policy", "no-referrer");
        // nothing from anywhere else, and nothing sent anywhere else
        if (host_ok)
            res.set("Content-Security-Policy", "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' blob:; "
                    "manifest-src 'self'; connect-src 'self' wss://" + host + "; frame-ancestors 'none'; base-uri 'none'; form-action 'none'");
        res.keep_alive(req.keep_alive());
        res.prepare_payload();
        http::async_write(stream, res, [self = shared_from_this()](error_code ec, size_t) {
            if (!ec && self->res.keep_alive()) self->read();
        });
    }
};

void WebRemote::Impl::accept() {
    acceptor.async_accept([self = shared_from_this()](error_code ec, tcp::socket s) {
        if (!self->running) return;
        if (!ec) {
            error_code e;
            auto from = s.remote_endpoint(e);
            if (!e && local_address(from.address()) && self->connections < MAX_CONNECTIONS) {
                s.set_option(tcp::no_delay(true), e);
                std::make_shared<HttpSession>(std::move(s), self)->run();
            }
            self->accept();
            return;
        }
        auto again = std::make_shared<asio::steady_timer>(self->io, std::chrono::milliseconds(200));
        again->async_wait([self, again](error_code e) { if (!e) self->accept(); });
    });
}

int WebRemote::Impl::check(const std::string& kind, const std::string& secret, std::string& key) {
    if (kind == "key") return secret.size() == 64 && paired.count(sha256(secret)) ? 1 : 0;
    if (kind != "code") return 0;
    if (now_ms() < locked_until) return -1;
    std::string want;
    {
        std::lock_guard<std::mutex> lock(mutex);
        want = code;
    }
    if (want.size() != 6 || secret != want) {
        if (++wrong < MAX_WRONG_CODES) return 0;
        wrong = 0;
        locked_until = now_ms() + PAIR_LOCK_MS;
        std::string c = random_code();
        printf("iPad app: %d wrong codes. No pairing for a minute; the new code is %s\n", MAX_WRONG_CODES, c.c_str());
        fflush(stdout);
        std::lock_guard<std::mutex> lock(mutex);
        code = c;
        return -1;
    }
    wrong = 0;
    key = random_key();
    if (key.empty()) return 0;
    paired.insert(sha256(key));
    std::string file = keys + "/paired.txt";
    std::ofstream f(file, std::ios::app);
    f << sha256(key) << "\n";
    f.close();
    chmod(file.c_str(), 0600);
    printf("iPad app: a new iPad is paired\n");
    fflush(stdout);
    return 2;
}

void WebRemote::Impl::joined(const std::shared_ptr<WsSession>& s) {
    std::shared_ptr<WsSession> old = client;
    client = s;
    {
        std::lock_guard<std::mutex> lock(mutex);
        in = WebInput();
        cmds.clear();
        heard = now_ms();
        s->state_out = last_state;
        s->have_state = true;
    }
    underway = 0;
    here = true;
    printf("iPad connected\n");
    fflush(stdout);
    if (old) {
        old->closing = true;
        old->say("{\"replaced\":true}");
    }
    s->write();
}
void WebRemote::Impl::left(WsSession* s) {
    if (client.get() != s) return;
    here = false;
    {
        std::lock_guard<std::mutex> lock(mutex);
        in = WebInput();
        heard = -1e12;
        spoken.clear();
    }
    mic_at = -1e12;
    client.reset();
    printf("iPad disconnected\n");
    fflush(stdout);
}
void WebRemote::Impl::send_state() {
    if (!client) return;
    {
        std::lock_guard<std::mutex> lock(mutex);
        client->state_out = last_state;
    }
    client->have_state = true;
    client->write();
}
void WebRemote::Impl::send_frame(const std::shared_ptr<std::string>& jpeg) {
    if (!client) return;
    if (!client->frame_out) underway++;   // (a frame still waiting is replaced)
    client->frame_out = jpeg;
    client->write();
}
void WebRemote::Impl::encode() {
    std::vector<unsigned char> out;
    while (running) {
        cv::Mat m;
        {
            std::unique_lock<std::mutex> lock(frame_mutex);
            frame_cv.wait_for(lock, std::chrono::milliseconds(200), [&] { return !frame.empty() || !running; });
            cv::swap(m, frame);
        }
        if (m.empty()) continue;
        cv::imencode(".jpg", m, out, {cv::IMWRITE_JPEG_QUALITY, 65});
        auto j = std::make_shared<std::string>(out.begin(), out.end());
        asio::post(io, [self = shared_from_this(), j] {
            self->send_frame(j);
            self->frame_waiting = false;
        });
    }
}

WebRemote::WebRemote() : p_(std::make_shared<Impl>()) {}
WebRemote::~WebRemote() { stop(); }

bool WebRemote::start(const std::string& pages, const std::string& keys, int port, std::string& error) {
    Impl& s = *p_;
    s.pages = pages;
    s.keys = keys;
    s.code = random_code();
    try {
        if (s.code.empty()) throw std::runtime_error("no random numbers");
        s.tls.set_options(asio::ssl::context::default_workarounds | asio::ssl::context::no_tlsv1 |
                          asio::ssl::context::no_tlsv1_1);
        s.tls.use_certificate_chain_file(keys + "/server.crt");
        s.tls.use_private_key_file(keys + "/server.key", asio::ssl::context::pem);
        std::ifstream f(keys + "/paired.txt");
        for (std::string l; std::getline(f, l);) if (l.size() == 64) s.paired.insert(l);
        tcp::endpoint at(tcp::v4(), (unsigned short)port);
        s.acceptor.open(at.protocol());
        s.acceptor.set_option(asio::socket_base::reuse_address(true));
        s.acceptor.bind(at);
        s.acceptor.listen();
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }
    s.running = true;
    s.accept();
    s.thread = std::thread([p = p_] {
        while (p->running) {
            try { p->io.run(); break; }
            catch (const std::exception& e) { fprintf(stderr, "iPad app: %s\n", e.what()); }
        }
    });
    s.encoder = std::thread([p = p_] { p->encode(); });
    return true;
}
void WebRemote::stop() {
    Impl& s = *p_;
    if (!s.running.exchange(false)) return;
    s.frame_cv.notify_all();
    if (s.encoder.joinable()) s.encoder.join();
    s.io.stop();
    if (s.thread.joinable()) s.thread.join();
    s.here = false;
    s.client.reset();
    error_code ec;
    s.acceptor.close(ec);
}
bool WebRemote::running() const { return p_->running; }
std::string WebRemote::code() const {
    std::lock_guard<std::mutex> lock(p_->mutex);
    return p_->code;
}
bool WebRemote::here() const { return p_->here; }
unsigned WebRemote::silent_ms() const {
    if (!p_->here) return 1u << 30;
    std::lock_guard<std::mutex> lock(p_->mutex);
    return (unsigned)std::min(1e9, std::max(0.0, now_ms() - p_->heard));
}
WebInput WebRemote::input() const {
    if (silent_ms() > WEB_SILENT_MS) return {};
    std::lock_guard<std::mutex> lock(p_->mutex);
    return p_->in;
}
std::vector<std::string> WebRemote::commands() {
    std::vector<std::string> c;
    std::lock_guard<std::mutex> lock(p_->mutex);
    c.swap(p_->cmds);
    return c;
}
void WebRemote::state(const std::string& json) {
    if (!p_->running) return;
    {
        std::lock_guard<std::mutex> lock(p_->mutex);
        p_->last_state = json;
    }
    if (p_->here) asio::post(p_->io, [p = p_] { p->send_state(); });
}
bool WebRemote::wants_frame() const {
    return p_->here && !p_->frame_waiting && p_->underway < FRAMES_UNDERWAY;
}
void WebRemote::frame(const cv::Mat& bgr) {
    p_->frame_waiting = true;
    {
        std::lock_guard<std::mutex> lock(p_->frame_mutex);
        p_->frame = bgr.clone();
    }
    p_->frame_cv.notify_one();
}
double WebRemote::mic_level() const { return now_ms() - p_->mic_at < 500 ? p_->mic_db.load() : -99; }
std::vector<int16_t> WebRemote::sound() {
    std::vector<int16_t> v;
    std::lock_guard<std::mutex> lock(p_->mutex);
    v.swap(p_->spoken);
    return v;
}
