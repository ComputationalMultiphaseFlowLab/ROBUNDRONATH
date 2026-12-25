#include <fstream>
#include <iostream>
#include <cstdlib>
#include <iostream>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <signal.h>
#include <unistd.h>
#include <termios.h>

#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <stdio.h>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/core/utils/trace.hpp>
#include "PracticalSocket.h"      // For UDPSocket and SocketException
#include "UDPcomms.h"
#include "config.h"
#include "TCPcomms.h"
#include "yolox_detector.h"
#include "video_receiver.h"
#include <chrono>
string CLASSES[] = {"background", "aeroplane", "bicycle", "bird", "boat",
      "bottle", "bus", "car", "cat", "chair", "cow", "diningtable",
      "dog", "horse", "motorbike", "person", "pottedplant", "sheep",
      "sofa", "train", "tvmonitor"};

// Object detection lives in yolox_detector.cpp; the video receiver in video_receiver.cpp.


using namespace cv;
using namespace cv::dnn;
using namespace std;

void UDPcomms::server()
{
    unsigned short servPort = atoi("2000");//(argv[1]); // First arg:  local port

    namedWindow("recv", WINDOW_AUTOSIZE);
    try {
        UDPSocket sock(servPort);

        char buffer[BUF_LEN]; // Buffer for echo string
        int recvMsgSize; // Size of received message
        string sourceAddress; // Address of datagram source
        unsigned short sourcePort; // Port of datagram source

        clock_t last_cycle = clock();

        while (1) {
            // Block until receive message from a client
            do {
                recvMsgSize = sock.recvFrom(buffer, BUF_LEN, sourceAddress, sourcePort);
            } while (recvMsgSize > sizeof(int));
            int total_pack = ((int * ) buffer)[0];

            cout << "expecting length of packs:" << total_pack << endl;
            char * longbuf = new char[PACK_SIZE * total_pack];
            for (int i = 0; i < total_pack; i++) {
		//cout<<"grabbing packet no.:"<<i<<endl;
                recvMsgSize = sock.recvFrom(buffer, BUF_LEN, sourceAddress, sourcePort);
                if (recvMsgSize != PACK_SIZE) {
                    cerr << "Received unexpected size pack:" << recvMsgSize << endl;
                    continue;
                }
                memcpy( & longbuf[i * PACK_SIZE], buffer, PACK_SIZE);
            }

            cout << "Received packet from " << sourceAddress << ":" << sourcePort << endl;
 
            Mat rawData = Mat(1, PACK_SIZE * total_pack, CV_8UC1, longbuf);
            Mat frame = imdecode(rawData, IMREAD_COLOR);
            if (frame.size().width == 0) {
                cerr << "decode failure!" << endl;
                continue;
            }
            imshow("recv", frame);
            free(longbuf);

            waitKey(1);
            clock_t next_cycle = clock();
            double duration = (next_cycle - last_cycle) / (double) CLOCKS_PER_SEC;
            cout << "\teffective FPS:" << (1 / duration) << " \tkbps:" << (PACK_SIZE * total_pack / duration / 1024 * 8) << endl;

            last_cycle = next_cycle;
        }
    } catch (SocketException & e) {
        cerr << e.what() << endl;
        exit(1);
    }
};
//***********************************************************************************************

//***********************************************************************************************
void UDPcomms::serverDNN()
{
	// The receiver thread keeps only the newest frame, so detection never falls behind the
	// stream (the old loop read frames one by one and lagged up to a second when slower).
	VideoReceiver video;
	string error;
	if (!video.start(2000, error)) {
		cerr << error << endl;
		exit(1);
	}
	YoloxDetector detector;
	if (!detector.load(YOLOX_MODEL)) {
		cerr << "Can't load network from ONNX file: " << YOLOX_MODEL << endl;
		exit(-1);
	}
	cout << "Waiting for ROBU's video on UDP port 2000" << endl;

	Mat frame;
	uint64_t seen = 0;
	auto last_report = chrono::steady_clock::now();
	double detect_ms = 0;
	while (1) {
		if (!video.wait_newer(frame, seen, 100)) {
			waitKey(1);   // keep the window responsive
			continue;
		}
		auto t0 = chrono::steady_clock::now();
		vector<Detection> found = detector.detect(frame);
		detect_ms = chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();
		write_object_txt("object.txt", found);
		draw_detections(frame, found);
		imshow("Live", frame);
		waitKey(1);

		auto now = chrono::steady_clock::now();
		if (now - last_report >= chrono::seconds(1)) {   // one status line a second
			last_report = now;
			cout << "video " << (int)video.fps() << " fps, detection " << (int)detect_ms
			     << " ms, " << found.size() << " objects";
			for (size_t k = 0; k < found.size() && k < 3; k++)
				cout << (k ? ", " : ": ") << VOC_CLASSES[found[k].voc] << " " << found[k].score;
			cout << endl;
		}
	}
};
/*void UDPcomms::serverSENDCLASS()
{ 
	TCPcomms comm_server;
	comm_server.setup_server();
	comm_server.send_data_server[0] = 7;
	comm_server.send_data_server[1] = 8;
	comm_server.send_data_server[2] = 9;
	comm_server.send_server();
};*/

//***********************************************************************************************

//***********************************************************************************************
void UDPcomms::fetchDATAtest()
{
    unsigned short servPort = atoi("3000");//(argv[1]); // First arg:  local port

    try {
        UDPSocket sock(servPort);

        char buffer[BUF_LEN]; // Buffer for echo string
        int recvMsgSize; // Size of received message
        string sourceAddress; // Address of datagram source
        unsigned short sourcePort; // Port of datagram source
      
        while (1) {
            // Block until receive message from a client
            recvMsgSize = sock.recvFrom(buffer, BUF_LEN, sourceAddress, sourcePort);
            cout<<" recvMsgSize "<<recvMsgSize<<endl;
            int first_object = ((int * ) buffer)[0];

            //cout << "First_object:" << first_object <<" = "<<CLASSES[first_object]<< endl;
            int * longbuf = new int[15];
            memcpy( & longbuf[0], buffer, 15*sizeof(int));
            if(longbuf[0] < 0 || longbuf[0] > 20) longbuf[0] = 0;
            if(longbuf[5] < 0 || longbuf[5] > 20) longbuf[5] = 0;
            if(longbuf[10] < 0 || longbuf[10] > 20) longbuf[10] = 0;
            cout << "No. of elements:" << sizeof(longbuf)/sizeof(longbuf[0])<< endl;
	    cout << "first_object:" << longbuf[0] <<" = "<<CLASSES[longbuf[0]]<< endl;
            cout << "second_object:" << longbuf[5] <<" = "<<CLASSES[longbuf[5]]<< endl;
            cout << "third_object:" << longbuf[10] <<" = "<<CLASSES[longbuf[10]]<< endl;
            for(int info = 0;info<15;info++) object_class[info] = longbuf[info];
            free(longbuf);

        };
    } catch (SocketException & e) {
        cerr << e.what() << endl;
        exit(1);
    }
};
 
//***********************************************************************************************

//***********************************************************************************************
void UDPcommsfetch::fetchDATA()
{
    //unsigned short servPort = atoi("3000");//(argv[1]); // First arg:  local port

    try {
      
            recvMsgSize_fetch = sock_fetch->recvFrom(buffer_fetch, BUF_LEN, sourceAddress_fetch, sourcePort_fetch);
            //cout<<" recvMsgSize "<<recvMsgSize_fetch<<endl;

            int * longbuf = new int[15];
            memcpy( & longbuf[0], buffer_fetch, 15*sizeof(int));
            if(longbuf[0] < 0 || longbuf[0] > 20) longbuf[0] = 0;
            if(longbuf[5] < 0 || longbuf[5] > 20) longbuf[5] = 0;
            if(longbuf[10] < 0 || longbuf[10] > 20) longbuf[10] = 0;
            //cout << "No. of elements:" << sizeof(longbuf)/sizeof(longbuf[0])<< endl;
	    //cout << "first_object:" << longbuf[0] <<" = "<<CLASSES[longbuf[0]]<< endl;
            //cout << "second_object:" << longbuf[5] <<" = "<<CLASSES[longbuf[5]]<< endl;
            //cout << "third_object:" << longbuf[10] <<" = "<<CLASSES[longbuf[10]]<< endl;
            for(int info = 0;info<15;info++) object_class[info] = longbuf[info];
            free(longbuf);

    } catch (SocketException & e) {
        cerr << e.what() << endl;
        exit(1);
    }
};

