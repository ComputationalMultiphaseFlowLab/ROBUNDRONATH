// Ride recording for rc_remote3: everything about a drive, saved on this computer only (never
// on ROBU), for tuning obstacle avoidance and the floor camera afterwards.
//
// A folder per recording, ~/ROBU_runs/rides/<date>_<time>/ (remote_config.h, rides_dir()):
//   drive.csv    every command sent to ROBU (cmd) and every telemetry packet (tele): what was
//                asked (direction, set speed, wheel balance, camera angles, mode) and what
//                ROBU did (PWM per wheel, ultrasonic distance, wheel speeds, encoder edges,
//                stall bits, obstacle avoidance state, head angles)
//   floor.csv    per analysed video frame: brightness, the floor boundary row and distance in
//                each strip, calibration, analysis time, and the saved frame's file name
//   frames/      camera frames as JPEG, FRAME_MS apart, named by milliseconds since the start
//   system.csv   ROBU's Pi once a second: CPU, temperature, under-voltage bits, Wi-Fi
//   events.csv   key presses that change modes, calibration samples, messages
//   mickey.csv   per detection pass while Follow / Find Mickey is on: the look (whole frame or the
//                magnified one, its crop), the Mickey model's boxes (score:x:y:w:h, frame pixels;
//                ';'-joined), what Follow Mickey made of them, the far-box hint, the head, and
//                Find Mickey's phase and encoder heading
//   objects.csv  per detection pass of the whole frame: every box (coco:score:x:y:w:h, frame pixels;
//                ';'-joined), the head, and Find Mickey's heading and place (cm) when it is on: the
//                objects as landmarks, for S-SLAM (docs/robu.tex) tried on recordings
//   turn.csv     every match of Find Mickey's camera turn check (turn_check.h): the keyframe, the drive
//                since it, the encoders' turn and the pictures', whether it corrected the heading
// drive.csv's telemetry rows also carry Find Mickey's pose (heading, place on its map) while it is on.
// Recording is for development test runs only: rc_remote3 records nothing unless asked (ROBU_RECORD=1, r).
// t_ms in every file: milliseconds since the recording started (the same clock everywhere).
// Frames are written on a background thread so the remote never waits for the disk.
#ifndef RIDE_LOG_H
#define RIDE_LOG_H

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <sys/stat.h>
#include <atomic>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

class RideLog {
public:
    static const unsigned FRAME_MS = 333;   // about 3 frames a second (~25 MB a minute); ROBU_FRAME_MS
    unsigned frame_ms = FRAME_MS;           // (environment) sets it: 100 is ~10 a second, ~75 MB a minute

    ~RideLog() { stop(); }
    bool on() const { return drive_ != nullptr; }
    const std::string& folder() const { return dir_; }

    // a new recording folder under base (base is created if needed)
    bool start(const std::string& base, unsigned now_ms)
    {
        stop();
        mkdir(base.c_str(), 0755);
        char name[64];
        time_t t = time(nullptr);
        strftime(name, sizeof(name), "%Y%m%d_%H%M%S", localtime(&t));
        dir_ = base + "/" + name;
        if (mkdir(dir_.c_str(), 0755) != 0 || mkdir((dir_ + "/frames").c_str(), 0755) != 0) return false;
        mkdir((dir_ + "/maps").c_str(), 0755);   // Find Mickey's floor map now and then (map())
        drive_ = open("drive.csv", "t_ms,type,seq,dir,speed_set,balance,pan,tilt,camera,auto,"
                                   "pwm_left,pwm_right,distance_cm,speed_left,speed_right,edges_left,edges_right,"
                                   "stalled,auto_state,head_pan,head_tilt,head_still_ms,"
                                   "robu_ms,pings,reading_cm,ping_ms,done_goal,done_why,goal,limit_edges,coast_ms,stop_cm,"
                                   "seek_on,seek_heading,seek_x,seek_y");
        floor_ = open("floor.csv", "t_ms,frame,light,valid,learning_floor,calibrated,horizon,k,nearest_cm,ms,sonar_cm,objects,surfaces,"
                                   "rows,ranges,blocked,verified");
        system_ = open("system.csv", "t_ms,cpu_pct,temp_c,throttled,wifi_dbm,arm_mhz,core_v");
        events_ = open("events.csv", "t_ms,event");
        mickey_ = open("mickey.csv", "t_ms,pass,look,roi_x,roi_y,roi_w,roi_h,boxes,seen,count,dist_cm,fill,meas_ms,meas_pan,"
                                     "meas_tilt,hint_ms,hint_pan,hint_dist_cm,head_pan,head_tilt,seek_phase,seek_heading,"
                                     "verified,doubted,rejected");
        objects_ = open("objects.csv", "t_ms,pass,boxes,head_pan,head_tilt,seek_on,seek_heading,seek_x,seek_y");
        turn_ = open("turn.csv", "t_ms,key_ms,moved_cm,pred_deg,matched,meas_deg,inliers,applied,corr_deg,heading,head_pan");
        if (!drive_ || !floor_ || !system_ || !events_ || !mickey_ || !objects_ || !turn_) { stop(); return false; }
        t0_ = now_ms;
        next_frame_ = 0;
        running_ = true;
        writer_ = std::thread([this] { write_frames(); });
        return true;
    }
    void stop()
    {
        if (running_) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                running_ = false;
            }
            cv_.notify_all();
            writer_.join();
        }
        for (FILE** f : {&drive_, &floor_, &system_, &events_, &mickey_, &objects_, &turn_})
            if (*f) { fclose(*f); *f = nullptr; }
    }
    unsigned t(unsigned now_ms) const { return now_ms - t0_; }

    void cmd(unsigned now, unsigned seq, int dir, int speed, int balance, int pan, int tilt, bool camera, bool autoreq)
    {
        if (drive_)
            fprintf(drive_, "%u,cmd,%u,%d,%d,%d,%d,%d,%d,%d,,,,,,,,,,,,,,,,,,,,,,,,,,\n", t(now), seq, dir, speed, balance,
                    pan, tilt, camera, autoreq);
    }
    // a step of obstacle avoidance sent to ROBU (ROBU3B); auto = the avoider's state
    void step(unsigned now, unsigned seq, int state, int dir, int speed, int balance, int pan, int goal, double limit,
              int coast_ms, double stop_cm)
    {
        if (drive_)
            fprintf(drive_, "%u,step,%u,%d,%d,%d,%d,90,,%d,,,,,,,,,,,,,,,,,,,%d,%.1f,%d,%.1f,,,,\n", t(now), seq, dir, speed,
                    balance, pan, state, goal, limit, coast_ms, stop_cm);
    }
    void tele(unsigned now, int dir, int pwm_l, int pwm_r, double dist, int camera, double sl, double sr, long el,
              long er, int stalled, int auto_state, int head_pan, int head_tilt, unsigned still,
              unsigned robu_ms = 0, unsigned pings = 0, double reading = -1, unsigned ping_ms = 0, int done_goal = -1,
              int done_why = 0, int seek_on = -1, double seek_heading = 0, double seek_x = 0, double seek_y = 0)
    {
        if (!drive_) return;
        fprintf(drive_, "%u,tele,,%d,,,,,%d,,%d,%d,%.0f,%.1f,%.1f,%ld,%ld,%d,%d,%d,%d,%u,%u,%u,%.1f,%u,%d,%d,,,,", t(now), dir,
                camera, pwm_l, pwm_r, dist, sl, sr, el, er, stalled, auto_state, head_pan, head_tilt, still, robu_ms, pings,
                reading, ping_ms, done_goal, done_why);
        if (seek_on >= 0) fprintf(drive_, ",%d,%.1f,%.1f,%.1f\n", seek_on, seek_heading, seek_x, seek_y);   // Find Mickey's pose
        else fprintf(drive_, ",,,,\n");
    }
    void system(unsigned now, double cpu, double temp, unsigned throttled, int dbm, double mhz, double volts)
    {
        if (system_) fprintf(system_, "%u,%.0f,%.1f,0x%x,%d,%.0f,%.4f\n", t(now), cpu, temp, throttled, dbm, mhz, volts);
    }
    // the floor result's strips as ';'-joined lists (rows in frame pixels, -1 floor to the
    // horizon; ranges cm, -1 none; blocked 0/1)
    void floor(unsigned now, const std::string& frame, double light, bool valid, bool learning, bool calibrated,
               double horizon, double k, double nearest, double ms, double sonar, int objects, int surfaces,
               const std::string& rows, const std::string& ranges, const std::string& blocked,
               const std::string& verified)
    {
        if (floor_)
            fprintf(floor_, "%u,%s,%.3f,%d,%d,%d,%.1f,%.0f,%.0f,%.2f,%.0f,%d,%d,%s,%s,%s,%s\n", t(now), frame.c_str(), light,
                    valid, learning, calibrated, horizon, k, nearest, ms, sonar, objects, surfaces, rows.c_str(),
                    ranges.c_str(), blocked.c_str(), verified.c_str());
    }
    // one detection pass (see mickey.csv above); times in the remote's clock, written as t_ms (0: none)
    void mickey(unsigned now, unsigned long long pass, bool zoom, const cv::Rect& roi, const std::string& boxes,
                bool seen, int count, double dist, double fill, unsigned meas_t, double meas_pan, double meas_tilt,
                unsigned hint_t, double hint_pan, double hint_dist, int head_pan, int head_tilt, int phase,
                double heading, int verify = 0)   // verify: bits 1 verified, 2 doubted, 4 set aside (follow_target.h)
    {
        if (!mickey_) return;
        auto tt = [this](unsigned x) { return x ? (long)x - (long)t0_ : 0L; };
        fprintf(mickey_, "%u,%llu,%s,%d,%d,%d,%d,%s,%d,%d,%.0f,%.3f,%ld,%.1f,%.1f,%ld,%.1f,%.0f,%d,%d,%d,%.1f,%d,%d,%d\n", t(now),
                pass, zoom ? "zoom" : "whole", roi.x, roi.y, roi.width, roi.height, boxes.c_str(), seen, count, dist,
                fill, tt(meas_t), meas_pan, meas_tilt, tt(hint_t), hint_pan, hint_dist, head_pan, head_tilt, phase,
                heading, verify & 1, (verify >> 1) & 1, (verify >> 2) & 1);
    }
    // one detection pass of the whole frame (see objects.csv above)
    void objects(unsigned now, unsigned long long pass, const std::string& boxes, int head_pan, int head_tilt, bool seek_on,
                 double heading, double x, double y)
    {
        if (!objects_) return;
        fprintf(objects_, "%u,%llu,%s,%d,%d,%d,%.1f,%.1f,%.1f\n", t(now), pass, boxes.c_str(), head_pan, head_tilt, seek_on,
                heading, x, y);
    }
    // one match of the turn check (see turn.csv above): the keyframe (its time in the remote's clock), how far
    // ROBU drove since, the encoders' turn and the pictures' (if matched), applied or not and the correction
    void turn(unsigned now, unsigned key_t, double moved, double pred, bool matched, double meas, int inliers, bool applied,
              double corr, double heading, double pan)
    {
        if (!turn_) return;
        fprintf(turn_, "%u,%ld,%.1f,%.2f,%d,%.2f,%d,%d,%.2f,%.1f,%.0f\n", t(now), (long)key_t - (long)t0_, moved, pred, matched,
                meas, inliers, applied, corr, heading, pan);
    }
    void event(unsigned now, const char* fmt, ...)
    {
        if (!events_) return;
        char text[256];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(text, sizeof(text), fmt, ap);
        va_end(ap);
        for (char* p = text; *p; p++) if (*p == '"') *p = '\'';
        fprintf(events_, "%u,\"%s\"\n", t(now), text);
        fflush(events_);
    }
    // a frame to save, if FRAME_MS have passed: returns its file name ("" when not saved)
    std::string frame(unsigned now, const cv::Mat& bgr)
    {
        if (!running_ || t(now) < next_frame_) return "";
        next_frame_ = t(now) + frame_ms;
        char name[32];
        snprintf(name, sizeof(name), "%08u.jpg", t(now));
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.size() >= 8) return "";   // the disk is behind: skip this one
        queue_.push_back({dir_ + "/frames/" + name, bgr.clone()});
        cv_.notify_one();
        return name;
    }
    // Find Mickey's floor map (explore_map.h's picture) into maps/, named by the time
    void map(unsigned now, const cv::Mat& bgr)
    {
        if (!running_) return;
        char name[32];
        snprintf(name, sizeof(name), "%08u.png", t(now));
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.size() >= 8) return;
        queue_.push_back({dir_ + "/maps/" + name, bgr.clone()});
        cv_.notify_one();
    }
    void flush()   // about once a second, so a crash loses little
    {
        for (FILE* f : {drive_, floor_, system_, mickey_, objects_, turn_}) if (f) fflush(f);
    }

private:
    std::string dir_;
    FILE *drive_ = nullptr, *floor_ = nullptr, *system_ = nullptr, *events_ = nullptr, *mickey_ = nullptr,
         *objects_ = nullptr, *turn_ = nullptr;
    unsigned t0_ = 0, next_frame_ = 0;
    std::thread writer_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::pair<std::string, cv::Mat>> queue_;
    bool running_ = false;

    FILE* open(const char* name, const char* header)
    {
        FILE* f = fopen((dir_ + "/" + name).c_str(), "w");
        if (f) fprintf(f, "%s\n", header);
        return f;
    }
    void write_frames()
    {
        for (;;) {
            std::pair<std::string, cv::Mat> job;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return !queue_.empty() || !running_; });
                if (queue_.empty()) return;   // stopping, all written
                job = std::move(queue_.front());
                queue_.pop_front();
            }
            bool jpg = job.first.size() > 4 && job.first.compare(job.first.size() - 4, 4, ".jpg") == 0;
            if (jpg) cv::imwrite(job.first, job.second, {cv::IMWRITE_JPEG_QUALITY, 85});
            else cv::imwrite(job.first, job.second);   // (the maps: PNG)
        }
    }
};

#endif
