// detection_worker.h: rc_remote3's object detection (YOLOX) and Follow Mickey's Mickey model, on
// a thread of their own, always on the newest video frame; keeps object.txt up to date.

#ifndef DETECTION_WORKER_H
#define DETECTION_WORKER_H

#include "mickey_colours.h"
#include "../connectivity/video_receiver.h"
#include "yolox_detector.h"
#include <opencv2/core.hpp>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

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
    uint64_t results = 0;           // guarded by mutex: detection passes finished (the ride log's row key)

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
                    for (Detection& b : z) b.colours = mickey_colours(frame, b.box);
                } else if (zoom) z = detector.detect_in(frame, roi, 0.3f, true);
                double took = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0).count();
                std::lock_guard<std::mutex> lock(mutex);
                found.swap(d);
                zoom_found.swap(z);
                zoom_done = zoom ? roi : cv::Rect();
                mickey_done = mk;
                ms = took;
                results++;
            }
        });
    }
    void stop() {
        running = false;
        if (thread.joinable()) thread.join();
    }
};

#endif
