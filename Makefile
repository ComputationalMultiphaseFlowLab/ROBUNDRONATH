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

# used by rc_remote3 (defined before the rules that list it: make expands a rule's
# prerequisites when it reads the rule)
VIDEO_OBJS = build/video_receiver.o build/yolox_detector.o

# rc_remote3's iPad app (connectivity/web_remote.h): needs Boost and OpenSSL (brew install boost openssl@3);
# without them the remote is built without it
BOOST_DIR ?= /opt/homebrew/opt/boost
SSL_DIR ?= /opt/homebrew/opt/openssl@3
ifneq ($(and $(wildcard $(BOOST_DIR)/include/boost/beast.hpp),$(wildcard $(SSL_DIR)/include/openssl/ssl.h)),)
IPAD_FLAGS = -DWITH_IPAD -I$(BOOST_DIR)/include -I$(SSL_DIR)/include
IPAD_LIBS = -L$(SSL_DIR)/lib -lssl -lcrypto
IPAD_OBJ = build/web_remote.o
endif

# rc_remote3's voice control: the listener (macOS 26's on-device speech recogniser). Where it cannot be
# built the remote works without it
ifeq ($(UNAME_S),Darwin)
VOICE_EXE = voice_listen.exe
endif

# Sources: motor/ (motor driver: GPIO, motors, encoders, camera servos), sensors/ (ultrasonic
# distance), vision/ (detection,
# floor and ball finding, models), connectivity/ (video streaming and sockets), main/ (RCBot3,
# rc_remote3, getball), telemetry/ (ride and wheel recordings), tools/ (calibration and tests).
# Programs and objects are built here, beside this Makefile (the programs find their files from here).

# headers of the shared robot code (GPIO pins, motors, camera servos, sensors)
ROBOT_HEADERS = motor/gpio_pin.h motor/motor.h motor/head_config.h

CFLAGS=-O2 -g `pkg-config --cflags opencv`
LDFLAGS=`pkg-config --libs opencv`

# make: the remote (rc_remote3). make ROBU: the robot programs (on ROBU).
all: REMOTE
ROBU: RCBOT3 client GETBALL

# --- Remote control ---
# RCBot3 on ROBU + rc_remote3 on the controller: hold-to-drive with a watchdog and ramping
RCBOT3: main/RCBot3.cpp build/gpio_pin.o build/motor.o $(ROBOT_HEADERS) motor/wheel_lock.h sensors/sonar.h
	g++ -O2 build/gpio_pin.o build/motor.o -I/usr/include/python3.7/ main/RCBot3.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -pthread -lpython3.7 -o RCBot3.exe

# rc_remote3 shows ROBU's video with object detection in its own window (needs SDL2 + OpenCV)
REMOTE: main/rc_remote3.cpp motor/head_config.h $(VOICE_EXE) main/voice_input.h main/voice_commands.h $(VIDEO_OBJS) $(IPAD_OBJ) connectivity/web_remote.h build/floor_vision.o vision/floor_vision.h vision/follow_target.h vision/detection_worker.h \
        connectivity/robu_link.h telemetry/ride_log.h telemetry/wheel_log.h telemetry/robu_status.h main/avoider.h main/mickey_seeker.h \
        main/remote_config.h main/remote_input.h main/remote_canvas.h main/remote_panels.h vision/turn_check.h vision/turn_match.h
	$(CXX) -std=c++17 -O2 -Wall $(IPAD_FLAGS) main/rc_remote3.cpp $(VIDEO_OBJS) $(IPAD_OBJ) build/floor_vision.o $(shell sdl2-config --cflags --libs) $(OPENCV_FLAGS) $(IPAD_LIBS) -o rc_remote3.exe
voice_listen.exe: tools/voice_listen.swift
	@swiftc -O -parse-as-library -target arm64-apple-macos26.0 tools/voice_listen.swift -o $@ || echo "voice_listen.exe not built (it needs macOS 26 and its command line tools): no voice control"
# the voice commands' tests (anywhere)
VOICE_TEST: tools/voice_test.cpp main/voice_commands.h
	$(CXX) -std=c++17 -O2 -Wall tools/voice_test.cpp -o voice_test.exe
# tests on the Mac: replay recorded rides through the floor camera (~/ROBU_runs/rides/<ride> [--search] [--dump dir]),
# and obstacle avoidance against a simulated ROBU and room
FLOOR_TUNE: tools/floor_tune.cpp build/floor_vision.o vision/floor_vision.h build/yolox_detector.o
	$(CXX) -std=c++17 -O2 -Wall tools/floor_tune.cpp build/floor_vision.o build/yolox_detector.o $(OPENCV_FLAGS) -o floor_tune.exe
AVOID_SIM: tools/avoid_sim.cpp motor/head_config.h main/avoider.h
	$(CXX) -std=c++17 -O2 -Wall tools/avoid_sim.cpp -o avoid_sim.exe
# seek_sim (on the Mac): Find Mickey (mickey_seeker.h, avoider.h, follow_target.h, unchanged) against a simulated
# ROBU in a simulated flat, with ROBU's measured wheels, turns, sonar, Wi-Fi and Mickey-model hit rates
SEEK_SIM: tools/seek_sim.cpp motor/head_config.h main/mickey_seeker.h main/avoider.h vision/follow_target.h vision/turn_check.h build/yolox_detector.o
	$(CXX) -std=c++17 -O2 -Wall tools/seek_sim.cpp build/yolox_detector.o $(OPENCV_FLAGS) -o seek_sim.exe

# rc_remote3's newest-frame video receiver (connectivity/) and YOLOX detector (vision/)
build/video_receiver.o: connectivity/video_receiver.cpp connectivity/video_receiver.h connectivity/config.h | build
	$(CXX) -O2 -c connectivity/video_receiver.cpp $(OPENCV_FLAGS) -o $@
build/web_remote.o: connectivity/web_remote.cpp connectivity/web_remote.h | build
	$(CXX) -O2 -Wall $(IPAD_FLAGS) -c connectivity/web_remote.cpp $(OPENCV_FLAGS) -o $@
build/yolox_detector.o: vision/yolox_detector.cpp vision/yolox_detector.h | build
	$(CXX) -O2 -c vision/yolox_detector.cpp $(OPENCV_FLAGS) -o $@
# rc_remote3's floor camera: where the floor ends in each frame (distances for obstacle avoidance)
build/floor_vision.o: vision/floor_vision.cpp vision/floor_vision.h | build
	$(CXX) -O2 -c vision/floor_vision.cpp $(OPENCV_FLAGS) -o $@

# Burst calibration on ROBU: wheel encoder counts per motor burst at several powers
BURSTCAL: tools/burst_cal.cpp motor/gpio_pin.h
	g++ -O2 -Wall tools/burst_cal.cpp -lwiringPi -lpthread -o burst_cal.exe

# straight_cal (on ROBU): measure the wheel power ratios for driving straight -> wheel_cal.txt
STRAIGHTCAL: tools/straight_cal.cpp motor/wheel_lock.h sensors/sonar.h build/gpio_pin.o build/motor.o $(ROBOT_HEADERS)
	g++ -O2 -Wall build/gpio_pin.o build/motor.o -I/usr/include/python3.7/ tools/straight_cal.cpp -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lwiringPi -pthread -lpython3.7 -o straight_cal.exe

# wheel_lock_sim (anywhere): try the straight lock on a model of ROBU
WHEELSIM: tools/wheel_lock_sim.cpp motor/wheel_lock.h
	g++ -std=c++17 -O2 -Wall tools/wheel_lock_sim.cpp -o wheel_lock_sim.exe

# getball (on ROBU): find a ball with the camera and drive to it
GETBALL: main/getball.cpp build/gpio_pin.o build/motor.o build/ball_finder.o $(ROBOT_HEADERS) vision/ball_finder.h
	g++ build/gpio_pin.o build/motor.o build/ball_finder.o -I/usr/include/python3.7/ main/getball.cpp $(CFLAGS) $(LDFLAGS) -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7 -lwiringPi -lpthread -o GETBALL.exe


# objects are rebuilt when a header they include changes (classes changed size before
# without a rebuild, and old objects then disagreed with new programs)
build/gpio_pin.o: motor/gpio_pin.cpp motor/gpio_pin.h | build
	g++ -O2 -c motor/gpio_pin.cpp -o $@
build/motor.o: motor/motor.cpp $(ROBOT_HEADERS) | build
	g++ -O2 -c -I/usr/include/python3.7/ motor/motor.cpp -o $@
build/ball_finder.o: vision/ball_finder.cpp $(ROBOT_HEADERS) vision/ball_finder.h | build
	g++  -c vision/ball_finder.cpp -I/usr/include/python3.7/ $(CFLAGS) $(LDFLAGS) -I/usr/local/include -L/usr/local/lib -L/usr/lib/python3.7/config-3.7m-arm-linux-gnueabihf -lpython3.7 -lwiringPi -o $@


# object files go in build/, the programs (*.exe) stay here beside their run-time files
build:
	mkdir -p build

# make clean: the object files (build/) and the programs; run-time files (wheel_cal.txt,
# floor_cam.txt, object.txt) are kept
clean:
	rm -rf build
	rm -f *.exe

# --- Video ---
# On ROBU: make client   (RCBot3 starts client.exe when the remote asks for the camera; it streams
#          to UDP port 2000 on the remote's computer, where rc_remote3 shows it with object detection)
client: connectivity/Client.cpp build/PracticalSocket.o connectivity/config.h
	g++ -pthread build/PracticalSocket.o connectivity/Client.cpp -o client.exe $(OPENCV_FLAGS)
build/PracticalSocket.o: connectivity/PracticalSocket.cpp connectivity/PracticalSocket.h | build
	g++ -O2 -c connectivity/PracticalSocket.cpp -o $@
