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

using namespace std;

#include "opencv2/opencv.hpp"
using namespace cv;
#include "config.h"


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
