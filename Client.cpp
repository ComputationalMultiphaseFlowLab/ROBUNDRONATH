/*
 *   C++ UDP socket client for live image upstreaming
 *   Modified from http://cs.ecs.baylor.edu/~donahoo/practical/CSockets/practical/UDPEchoClient.cpp
 *   Copyright (C) 2015
 *
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program; if not, write to the Free Software
 *   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

#include "PracticalSocket.h"      // For UDPSocket and SocketException
#include <iostream>               // For cout and cerr
#include <cstdlib>                // For atoi()
#include <chrono>                 // For real (wall-clock) FPS timing
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <linux/videodev2.h>

using namespace std;

#include "opencv2/opencv.hpp"
using namespace cv;
#include "config.h"


// Send one JPEG frame: a packet with the number of packs, then the packs (the last one
// padded to PACK_SIZE), as the receivers (server.exe, rc_remote3) expect.
static int send_jpeg(UDPSocket& sock, const string& addr, unsigned short port,
                     vector<uchar>& jpeg)
{
    int total_pack = 1 + ((int)jpeg.size() - 1) / PACK_SIZE;
    jpeg.resize(total_pack * PACK_SIZE);
    int ibuf[1] = {total_pack};
    sock.sendTo(ibuf, sizeof(int), addr, port);
    for (int i = 0; i < total_pack; i++)
        sock.sendTo(&jpeg[i * PACK_SIZE], PACK_SIZE, addr, port);
    return total_pack;
}

// Fast path: the Pi camera's own hardware JPEG encoder (V4L2 MJPEG from /dev/video0).
// The frames are sent as they come, never decoded or re-encoded on the CPU (the
// OpenCV path below converted every frame and encoded it in software: over one CPU
// core at 640x480, 28 fps). Only the newest frame is sent; older ones that queued up
// are dropped. Returns false, before streaming anything, if the camera cannot do it.
static bool stream_hardware_jpeg(UDPSocket& sock, const string& addr, unsigned short port)
{
    int fd = open("/dev/video0", O_RDWR | O_NONBLOCK);
    if (fd < 0) return false;
    auto xioctl = [fd](unsigned long req, void* arg) {
        int r;
        do r = ioctl(fd, req, arg); while (r < 0 && errno == EINTR);
        return r;
    };
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = FRAME_WIDTH;
    fmt.fmt.pix.height = FRAME_HEIGHT;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (xioctl(VIDIOC_S_FMT, &fmt) < 0 || fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
        close(fd);
        return false;
    }
    struct v4l2_streamparm parm;
    memset(&parm, 0, sizeof(parm));
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = FRAME_INTERVAL;
    parm.parm.capture.timeperframe.denominator = 1000;
    xioctl(VIDIOC_S_PARM, &parm);                  // frame rate: a request, not required
    // The Pi camera's MJPEG stream is sized by bitrate (its JPEG quality control has no
    // effect on it); the default 10 Mbit/s doubles the Wi-Fi load for little visible gain.
    struct v4l2_control bitrate;
    bitrate.id = V4L2_CID_MPEG_VIDEO_BITRATE;
    bitrate.value = HW_VIDEO_BITRATE;
    xioctl(VIDIOC_S_CTRL, &bitrate);               // not every camera has it

    const int NBUF = 3;
    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = NBUF;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
        close(fd);
        return false;
    }
    vector<void*> mem(req.count, MAP_FAILED);
    vector<size_t> len(req.count, 0);
    bool ok = true;
    for (unsigned i = 0; i < req.count && ok; i++) {
        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = i;
        ok = xioctl(VIDIOC_QUERYBUF, &b) == 0;
        if (ok) {
            len[i] = b.length;
            mem[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            ok = mem[i] != MAP_FAILED && xioctl(VIDIOC_QBUF, &b) == 0;
        }
    }
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ok) ok = xioctl(VIDIOC_STREAMON, &type) == 0;
    if (!ok) {
        for (unsigned i = 0; i < req.count; i++)
            if (mem[i] != MAP_FAILED) munmap(mem[i], len[i]);
        close(fd);
        return false;
    }
    cout << "Camera: hardware JPEG, " << fmt.fmt.pix.width << "x" << fmt.fmt.pix.height
         << ", " << HW_VIDEO_BITRATE / 1000000.0 << " Mbit/s" << endl;

    vector<uchar> jpeg;
    auto last_report = chrono::steady_clock::now();
    int frames = 0, dropped = 0, packs = 0;
    while (true) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd, &fds);
        struct timeval tv = {2, 0};
        int r = select(fd + 1, &fds, NULL, NULL, &tv);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) {
            cerr << "Camera: no frame for 2 s" << endl;
            continue;
        }
        // take every frame that is ready, keep only the newest
        struct v4l2_buffer b, newest;
        bool have = false;
        while (true) {
            memset(&b, 0, sizeof(b));
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            if (xioctl(VIDIOC_DQBUF, &b) < 0) break;   // EAGAIN: no more ready
            if (have) {
                xioctl(VIDIOC_QBUF, &newest);          // an older frame: give it back unsent
                dropped++;
            }
            newest = b;
            have = true;
        }
        if (!have) continue;
        if (newest.bytesused > 0 && !(newest.flags & V4L2_BUF_FLAG_ERROR)) {
            const uchar* data = (const uchar*)mem[newest.index];
            jpeg.assign(data, data + newest.bytesused);
            xioctl(VIDIOC_QBUF, &newest);              // back to the camera before sending
            packs = send_jpeg(sock, addr, port, jpeg);
            frames++;
        } else {
            xioctl(VIDIOC_QBUF, &newest);
        }
        auto now = chrono::steady_clock::now();
        double secs = chrono::duration<double>(now - last_report).count();
        if (secs >= 1.0) {
            cout << "\treal FPS:" << frames / secs << " \tframe:" << fmt.fmt.pix.width << "x"
                 << fmt.fmt.pix.height << " \tpacks/frame:" << packs << " \tdropped:" << dropped
                 << endl;
            frames = dropped = 0;
            last_report = now;
        }
    }
}

int main(int argc, char * argv[]) {
//    if ((argc < 3) || (argc > 3)) { // Test for correct number of arguments
//        cerr << "Usage: " << argv[0] << " <Server> <Server Port>\n";
//        exit(1);
//    }

    // optional first argument: the address to stream to (RCBot3 passes the remote's Mac)
    string servAddress = argc > 1 ? argv[1] : "192.168.1.10";
    unsigned short servPort = Socket::resolveService("2000","udp");//(argv[2], "udp");

    try {
        UDPSocket sock;
        if (stream_hardware_jpeg(sock, servAddress, servPort))
            return 0;
        cout << "Camera: no hardware JPEG, encoding with OpenCV" << endl;
        int jpegqual =  ENCODE_QUALITY; // Compression Parameter

        Mat frame, send;
        vector < uchar > encoded;
        VideoCapture cap(0); // Grab the camera
        //namedWindow("send", WINDOW_AUTOSIZE);
        if (!cap.isOpened()) {
            cerr << "OpenCV Failed to open camera";
            exit(1);
        }
        // Capture at the stream size so the Pi does not have to resize every frame
        cap.set(CAP_PROP_FRAME_WIDTH, FRAME_WIDTH);
        cap.set(CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT);
        vector < int > compression_params;
        compression_params.push_back(IMWRITE_JPEG_QUALITY);
        compression_params.push_back(jpegqual);

        // Grab thread: reads the camera as fast as it delivers and keeps only the newest
        // frame. Without it, whenever encoding and sending fall behind the camera, old frames
        // wait in the driver's buffers and the stream runs a few frames late.
        mutex frame_mutex;
        condition_variable frame_ready;
        Mat newest;
        unsigned long newest_id = 0, sent_id = 0;
        thread grabber([&] {
            Mat f;
            while (true) {
                if (!cap.read(f) || f.empty()) continue;   // skip erroneous data
                {
                    lock_guard<mutex> lock(frame_mutex);
                    newest = f;
                    newest_id++;
                }
                f = Mat();   // the next read gets a fresh buffer; newest keeps this one
                frame_ready.notify_one();
            }
        });
        grabber.detach();

        auto last_report = chrono::steady_clock::now();
        int frames = 0;
        while (1) {
            {
                unique_lock<mutex> lock(frame_mutex);
                frame_ready.wait(lock, [&] { return newest_id != sent_id; });
                frame = newest;
                sent_id = newest_id;
            }
            if (frame.cols != FRAME_WIDTH || frame.rows != FRAME_HEIGHT)
                resize(frame, send, Size(FRAME_WIDTH, FRAME_HEIGHT), 0, 0, INTER_LINEAR);
            else
                send = frame;

            imencode(".jpg", send, encoded, compression_params);
            //imshow("send", send);
            int total_pack = 1 + (encoded.size() - 1) / PACK_SIZE;
            encoded.resize(total_pack * PACK_SIZE);   // the last pack is sent whole: pad it

            int ibuf[1];
            ibuf[0] = total_pack;
            sock.sendTo(ibuf, sizeof(int), servAddress, servPort);

            for (int i = 0; i < total_pack; i++)
                sock.sendTo( & encoded[i * PACK_SIZE], PACK_SIZE, servAddress, servPort);

            // No waitKey here: waiting for the grab thread already paces the loop.

            // Report real FPS once a second (clock() measured CPU time, not elapsed time)
            frames++;
            auto now = chrono::steady_clock::now();
            double secs = chrono::duration<double>(now - last_report).count();
            if (secs >= 1.0) {
                cout << "\treal FPS:" << frames / secs << " \tframe:" << send.cols << "x" << send.rows
                     << " \tpacks/frame:" << total_pack << endl;
                frames = 0;
                last_report = now;
            }
        }
        // Destructor closes the socket

    } catch (SocketException & e) {
        cerr << e.what() << endl;
        exit(1);
    }

    return 0;
}
