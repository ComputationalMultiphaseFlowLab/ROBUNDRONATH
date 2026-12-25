// Receives ROBU's camera stream (client.exe: a 4-byte packet count, then that many
// PACK_SIZE packets of JPEG) on a background thread and keeps only the newest frame.
//
// Low latency: the socket is read continuously, so frames never queue up in the
// operating system's buffer (which holds about a second of video), and a frame is not
// even decoded when a newer one is already waiting. A slow consumer (detection,
// display) therefore always gets the latest picture instead of falling behind.
#ifndef VIDEO_RECEIVER_H
#define VIDEO_RECEIVER_H

#include <opencv2/core.hpp>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

class VideoReceiver {
public:
    ~VideoReceiver() { stop(); }
    bool start(int port, std::string& error);   // binds the UDP port and starts the thread
    void stop();
    // newest frame if it is newer than seen (frame ids start at 1); updates seen
    bool latest(cv::Mat& out, uint64_t& seen);
    // as latest, waiting up to timeout_ms for a newer frame
    bool wait_newer(cv::Mat& out, uint64_t& seen, int timeout_ms);
    double fps() const { return fps_.load(); }          // frames shown per second
    uint64_t skipped() const { return skipped_.load(); }  // frames dropped as already stale

private:
    void run();
    void publish(const cv::Mat& frame);

    int fd_ = -1;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::mutex mutex_;
    std::condition_variable cv_;
    cv::Mat frame_;
    uint64_t id_ = 0;
    std::atomic<double> fps_{0};
    std::atomic<uint64_t> skipped_{0};
};

#endif
