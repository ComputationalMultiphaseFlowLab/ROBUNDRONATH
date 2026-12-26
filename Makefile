# OpenCV flags: Linux (ROBU) uses the OpenCV 4 build in /usr/local; macOS uses Homebrew OpenCV 5.
UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
OPENCV_FLAGS = -std=c++17 -Wno-dynamic-exception-spec $(shell PKG_CONFIG_PATH=/opt/homebrew/lib/pkgconfig pkg-config --cflags --libs opencv5)
CXXFLAGS += -std=c++17 -Wno-dynamic-exception-spec
# ONNX Runtime, when unpacked here (the official onnxruntime-osx-arm64 release, outside the repo):
# object detection then runs on the GPU through CoreML, YOLOX-tiny in 8 ms with the CPU left free
# (yolox_detector.h). Without it, OpenCV DNN runs YOLOX-nano on the CPU as before.
ORT_DIR ?= $(HOME)/MyCodes/third_party/onnxruntime-osx-arm64-1.32.0
ifneq ($(wildcard $(ORT_DIR)/include/onnxruntime_cxx_api.h),)
OPENCV_FLAGS += -DUSE_ORT -I$(ORT_DIR)/include -L$(ORT_DIR)/lib -lonnxruntime -Wl,-rpath,$(ORT_DIR)/lib
endif
else
OPENCV_FLAGS = -I/usr/local/include/opencv4 -L/usr/local/lib -lopencv_dnn -lopencv_stitching -lopencv_superres -lopencv_videostab -lopencv_aruco -lopencv_bgsegm -lopencv_bioinspired -lopencv_ccalib -lopencv_dpm -lopencv_freetype -lopencv_fuzzy -lopencv_line_descriptor -lopencv_optflow -lopencv_reg -lopencv_saliency -lopencv_stereo -lopencv_structured_light -lopencv_phase_unwrapping -lopencv_rgbd -lopencv_surface_matching -lopencv_tracking -lopencv_datasets -lopencv_text -lopencv_face -lopencv_plot -lopencv_dnn -lopencv_xfeatures2d -lopencv_shape -lopencv_video -lopencv_ximgproc -lopencv_calib3d -lopencv_features2d -lopencv_flann -lopencv_xobjdetect -lopencv_objdetect -lopencv_ml -lopencv_xphoto -lopencv_highgui -lopencv_videoio -lopencv_imgcodecs -lopencv_photo -lopencv_imgproc -lopencv_core
endif

# shared by server.exe and rc_remote3 (defined before the rules that list it: make expands a
# rule's prerequisites when it reads the rule)
VIDEO_OBJS = video_receiver.o yolox_detector.o

# headers of the shared robot code (GPIO pins, motors, camera servos, sensors)
ROBOT_HEADERS = GPIOClass.h GPIOFun.h GOPIFun.h

CFLAGS=-O2 -g `pkg-config --cflags opencv`
LDFLAGS=`pkg-config --libs opencv`

all: GETBALL

# --- Remote control ---
# On ROBU: make RCBOT && ./RCBot2.exe [port]   (no port = keyboard; port = keys over TCP, e.g. nc)
RCBOT: RCBot2.cpp GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o $(ROBOT_HEADERS)
	g++ -O2 GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o -I/usr/include/python3.7/ RCBot2.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -lpthread -lpython3.7 -o RCBot2.exe

# RCBot3 on ROBU + rc_remote3 on the controller: hold-to-drive with a watchdog and ramping
RCBOT3: RCBot3.cpp GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o $(ROBOT_HEADERS) wheel_lock.h
	g++ -O2 GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o -I/usr/include/python3.7/ RCBot3.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -pthread -lpython3.7 -o RCBot3.exe

# rc_remote3 shows ROBU's video with object detection in its own window (needs SDL2 + OpenCV)
REMOTE: rc_remote3.cpp $(VIDEO_OBJS) floor_vision.o floor_vision.h ride_log.h wheel_log.h avoider.h
	$(CXX) -std=c++17 -O2 -Wall rc_remote3.cpp $(VIDEO_OBJS) floor_vision.o $(shell sdl2-config --cflags --libs) $(OPENCV_FLAGS) -o rc_remote3.exe
# tests on the Mac: replay recorded rides through the floor camera (ride_logs/<ride> [--search] [--dump dir]),
# and obstacle avoidance against a simulated ROBU and room
FLOOR_TUNE: floor_tune.cpp floor_vision.o floor_vision.h yolox_detector.o
	$(CXX) -std=c++17 -O2 -Wall floor_tune.cpp floor_vision.o yolox_detector.o $(OPENCV_FLAGS) -o floor_tune.exe
AVOID_SIM: avoid_sim.cpp avoider.h
	$(CXX) -std=c++17 -O2 -Wall avoid_sim.cpp -o avoid_sim.exe

# shared by server.exe and rc_remote3: newest-frame video receiver, YOLOX detector
video_receiver.o: video_receiver.cpp video_receiver.h config.h
	$(CXX) -O2 -c video_receiver.cpp $(OPENCV_FLAGS)
yolox_detector.o: yolox_detector.cpp yolox_detector.h
	$(CXX) -O2 -c yolox_detector.cpp $(OPENCV_FLAGS)
# rc_remote3's floor camera: where the floor ends in each frame (distances for obstacle avoidance)
floor_vision.o: floor_vision.cpp floor_vision.h
	$(CXX) -O2 -c floor_vision.cpp $(OPENCV_FLAGS)

# Burst-mode calibration on ROBU: wheel encoder counts per RCBot2 burst at several powers
BURSTCAL: burst_cal.cpp
	g++ -O2 -Wall burst_cal.cpp -lwiringPi -lpthread -o burst_cal.exe

# straight_cal (on ROBU): measure the wheel power ratios for driving straight -> wheel_cal.txt
STRAIGHTCAL: straight_cal.cpp wheel_lock.h GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o $(ROBOT_HEADERS)
	g++ -O2 -Wall GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o -I/usr/include/python3.7/ straight_cal.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -pthread -lpython3.7 -o straight_cal.exe

# wheel_lock_sim (anywhere): try the straight lock on a model of ROBU
WHEELSIM: wheel_lock_sim.cpp wheel_lock.h
	g++ -std=c++17 -O2 -Wall wheel_lock_sim.cpp -o wheel_lock_sim.exe

# CRAZYBot (formerly AUTOBot): drives about on its own, steering around obstacles
CRAZYBOT: CRAZYBot2.cpp GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o $(ROBOT_HEADERS)
	g++ -O2 GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o -I/usr/include/python3.7/ CRAZYBot2.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -lpthread -lpython3.7 -o CRAZYBot.exe


GETBALL: getball5.cpp GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o vision2.o $(ROBOT_HEADERS)
	g++ GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o vision2.o -I/usr/include/python3.7/ getball5.cpp $(CFLAGS) $(LDFLAGS) -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7 -lwiringPi -lpthread -o GETBALL.exe


GETSPEED: GetSpeed.cpp GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o $(ROBOT_HEADERS)
	g++ -O2 GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o -I/usr/include/python3.7/ GetSpeed.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -lpthread -lpython3.7 -o GetSpeed.exe
	
#SERVOTEST: ServoTest.cpp GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o
#	g++ GPIOClassDef.o GPIOFunDef.o GOPIFunDef.o -I/usr/include/python3.7/ ServoTest.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -lpthread -lpython3.7 -o ServoTest.exe

# objects are rebuilt when a header they include changes (classes changed size before
# without a rebuild, and old objects then disagreed with new programs)
GPIOClassDef.o: GPIOClassDef.cpp GPIOClass.h
	g++ -O2 -c GPIOClassDef.cpp
GPIOFunDef.o: GPIOFunDef.cpp GPIOFun.h GPIOClass.h
	g++ -O2 -c GPIOFunDef.cpp
GOPIFunDef.o: GOPIFunDef.cpp $(ROBOT_HEADERS)
	g++ -O2 -c -I/usr/include/python3.7/ GOPIFunDef.cpp
vision1.o: vision1.cpp $(ROBOT_HEADERS) vision.h
	g++  -c vision2.cpp -I/usr/include/python3.7/ $(CFLAGS) $(LDFLAGS) -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7 -lwiringPi
vision2.o: vision2.cpp $(ROBOT_HEADERS) vision.h
	g++  -c vision2.cpp -I/usr/include/python3.7/ $(CFLAGS) $(LDFLAGS) -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7 -lwiringPi


test: test1.cpp
	g++ -I/usr/include/python3.7/ -o test.exe test1.cpp -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7 

servotest: ServoTest.cpp
	g++ -I/usr/include/python3.7/ -o servotest.exe ServoTest.cpp -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7
clean:
	rm -f *.o *.exe

SimpleGrab: SimpleGrab.cpp
	g++  SimpleGrab.cpp -o SimpleGrab.exe $(CFLAGS) $(LDFLAGS)
GrabVideo: GrabVideo.cpp
	g++  GrabVideo.cpp -o GrabVideo.exe $(CFLAGS) $(LDFLAGS)

# --- Video + object detection ---
# On ROBU: make client && ./client.exe   (camera -> UDP port 2000 at the IP set in Client.cpp)
# On Mac:  make server && ./server.exe   (receives the video, runs YOLOX detection, shows the "Live"
#          window with boxes, writes object.txt; run it from this folder so it finds yolox_nano.onnx)
server: comms_server.cpp UDPcomms_server.o TCPcomms.o PracticalSocket.o $(VIDEO_OBJS)
	g++ PracticalSocket.o TCPcomms.o UDPcomms_server.o $(VIDEO_OBJS) comms_server.cpp -o server.exe $(OPENCV_FLAGS)
client: Client.cpp PracticalSocket.o config.h
	g++ -pthread PracticalSocket.o Client.cpp -o client.exe $(OPENCV_FLAGS)

TEST_CLIENT: Client.cpp PracticalSocket.o
	g++ -pthread PracticalSocket.o Client.cpp -o client.exe $(OPENCV_FLAGS)
TEST_SERVER: Server.cpp PracticalSocket.o
	g++ PracticalSocket.o Server.cpp -o video_server.exe $(OPENCV_FLAGS)

data_server: data_server.cpp UDPcomms_server.o TCPcomms.o PracticalSocket.o $(VIDEO_OBJS)
	g++ PracticalSocket.o TCPcomms.o UDPcomms_server.o $(VIDEO_OBJS) data_server.cpp -o data_server.exe $(OPENCV_FLAGS)

data_client: data_client.cpp UDPcomms_client.o TCPcomms.o PracticalSocket.o
	g++ PracticalSocket.o TCPcomms.o UDPcomms_client.o data_client.cpp -o data_client.exe $(OPENCV_FLAGS)

comms_server: comms_server.cpp UDPcomms_server.o TCPcomms.o PracticalSocket.o $(VIDEO_OBJS)
	g++ PracticalSocket.o TCPcomms.o UDPcomms_server.o $(VIDEO_OBJS) comms_server.cpp -o comms_server.exe $(OPENCV_FLAGS)

comms_client: comms_client.cpp UDPcomms_client.o TCPcomms.o PracticalSocket.o
	g++ PracticalSocket.o TCPcomms.o UDPcomms_client.o comms_client.cpp -o comms_client.exe $(OPENCV_FLAGS)

UDPcomms_client.o: UDPcomms_client.cpp TCPcomms.o PracticalSocket.o
	g++ -c PracticalSocket.o TCPcomms.o UDPcomms_client.cpp $(OPENCV_FLAGS)

UDPcomms_server.o: UDPcomms_server.cpp TCPcomms.o PracticalSocket.o yolox_detector.h video_receiver.h
	g++ -c PracticalSocket.o TCPcomms.o UDPcomms_server.cpp $(OPENCV_FLAGS)

PracticalSocket: PracticalSocket.cpp
	g++ -c PracticalSocket.o

TCPComms: TCPComms.cpp
	g++  -c TCPcomms.cpp


