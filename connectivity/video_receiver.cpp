#include "video_receiver.h"
#include "config.h"   // PACK_SIZE

#include <opencv2/imgcodecs.hpp>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <chrono>
#include <cstring>
#include <vector>

bool VideoReceiver::start(int port, std::string& error) {
    if (running_) return true;
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        error = std::string("socket: ") + strerror(errno);
        return false;
    }
    int size = 2 * 1024 * 1024;   // room for bursts; the thread drains it continuously anyway
    setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(port);
    if (bind(fd_, (struct sockaddr*)&a, sizeof(a)) != 0) {
        error = "UDP port " + std::to_string(port) + ": " + strerror(errno) +
                (errno == EADDRINUSE ? " (is another rc_remote3 running?)" : "");
        close(fd_);
        fd_ = -1;
        return false;
    }
    running_ = true;
    thread_ = std::thread(&VideoReceiver::run, this);
    return true;
}

void VideoReceiver::stop() {
    if (!running_) return;
    running_ = false;
    if (thread_.joinable()) thread_.join();
    close(fd_);
    fd_ = -1;
    cv_.notify_all();
}

bool VideoReceiver::latest(cv::Mat& out, uint64_t& seen) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (id_ == seen) return false;
    frame_.copyTo(out);
    seen = id_;
    return true;
}

bool VideoReceiver::wait_newer(cv::Mat& out, uint64_t& seen, int timeout_ms) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                      [&] { return id_ != seen || !running_; }) || id_ == seen)
        return false;
    frame_.copyTo(out);
    seen = id_;
    return true;
}

void VideoReceiver::publish(const cv::Mat& frame) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        frame_ = frame;   // decoded into a fresh Mat, so no copy is needed
        id_++;
    }
    cv_.notify_all();
}

void VideoReceiver::run() {
    std::vector<unsigned char> buf(65540), jpeg;
    int expected = 0, got = 0, frames = 0;
    auto window_start = std::chrono::steady_clock::now();
    struct pollfd pfd = {fd_, POLLIN, 0};

    while (running_) {
        if (poll(&pfd, 1, 100) <= 0) {   // wake up regularly so stop() is quick
            auto now = std::chrono::steady_clock::now();
            if (now - window_start > std::chrono::seconds(2)) fps_ = 0;
            continue;
        }
        ssize_t n = recv(fd_, buf.data(), buf.size(), 0);
        if (n <= 0) continue;

        if (n == (ssize_t)sizeof(int)) {   // header: number of packets in the next frame
            int count;
            memcpy(&count, buf.data(), sizeof(int));
            expected = (count > 0 && count < 200) ? count : 0;
            got = 0;
            jpeg.clear();
            continue;
        }
        if (expected == 0) continue;               // packet of a frame whose header was lost
        if (n != PACK_SIZE) { expected = 0; continue; }   // damaged frame: drop it
        jpeg.insert(jpeg.end(), buf.begin(), buf.begin() + n);
        if (++got < expected) continue;
        expected = 0;

        // complete frame; skip it if the next one is already arriving
        struct pollfd more = {fd_, POLLIN, 0};
        if (poll(&more, 1, 0) > 0) {
            skipped_++;
            continue;
        }
        cv::Mat frame = cv::imdecode(jpeg, cv::IMREAD_COLOR);
        if (frame.empty()) continue;
        publish(frame);

        frames++;
        auto now = std::chrono::steady_clock::now();
        double secs = std::chrono::duration<double>(now - window_start).count();
        if (secs >= 1.0) {
            fps_ = frames / secs;
            frames = 0;
            window_start = now;
        }
    }
}
