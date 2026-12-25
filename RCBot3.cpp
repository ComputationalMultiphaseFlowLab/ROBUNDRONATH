// RCBot3: drive ROBU from rc_remote3, the standard way.
//
//  * The remote sends ROBU's full state (direction, speed, wheel balance, camera angles)
//    about 20 times a second over UDP while its window is open. It reads real
//    key-down/key-up events, so holding a key drives and releasing it stops.
//    Keys match RCBot2: w a s d drive, up/down speed, left/right wheel balance,
//    q reset balance, Esc quit (see rc_remote3.cpp).
//  * Watchdog: if no command arrives for WATCHDOG_MS, ROBU stops (Wi-Fi drop, remote
//    closed or crashed, ...).
//  * Smooth camera: the servos glide toward the remote's angles (CAMERA_SMOOTH_S), and
//    Wi-Fi power saving is off while RCBot3 runs, so packets arrive evenly.
//  * Ramping: motor power climbs to the set speed instead of jumping, and drops
//    before a stop or a change of direction. This keeps starts smooth and avoids the
//    current surges that pull the battery down.
//  * ROBU sends back its state and the ultrasonic distance 5 times a second.
//  * Low latency: nothing slow runs in the control loop. The ultrasonic sensor is read on
//    its own thread (a reading can take up to 60 ms), and the camera servos are set by
//    writing the PCA9685's registers over I2C (about 0.3 ms) instead of calling servo.py
//    (about 17 ms). servo.py is still used once at start, to initialise the PCA9685.
//  * Camera: when the remote asks for it (rc_remote3 asks "Camera on?" at start),
//    RCBot3 starts client.exe, which streams video to the remote's computer, where
//    rc_remote3 has started server.exe (object detection). The camera stops when the
//    remote turns it off, quits, or has been silent for CAMERA_LINK_MS.
//
//   Controller:   make RC_REMOTE3 && ./rc_remote3.exe [host] [port]
//                 Answer y to "Connect with ROBU?": it starts RCBot3 here over ssh
//                 (nohup ./RCBot3.exe <port>, log in /tmp/rcbot3.log), building it if needed.
//   By hand:      make RCBOT3 && ./RCBot3.exe [port]          (default port 9100)
//   Esc on the remote, or Ctrl-C on ROBU, stops the motors and exits.
//
// Packets (text, one per datagram):
//   remote -> ROBU   "ROBU3 <seq> <dir> <speed> <balance> <pan> <tilt> <quit> [<camera>]"
//                    dir 0 stop, 1 forward, 2 left, 3 right, 4 backward; speed = PWM 0-1024;
//                    balance as GOPI::wheel_balance (+n: left wheel 1.1^n x right, -n: right);
//                    pan/tilt servo angles 0-180 (pan: larger = ROBU's left; tilt: larger = down);
//                    quit 1 = stop and exit RCBot3; camera 1 = stream video to the remote
//   ROBU -> remote   "ROBU3T <dir> <pwm_left> <pwm_right> <distance_cm> <camera>"
//                    distance -1 = no echo; camera 0 off, 1 streaming, 2 asked for but not running

#include <iostream>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <unistd.h>
#include <fcntl.h>
#include <limits.h>
#include <string>
#include <sys/wait.h>
#include <sys/prctl.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <atomic>
#include <cmath>
#include <thread>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <wiringPi.h>
#include "GPIOClass.h"
#include "GPIOFun.h"
#include "GOPIFun.h"
using namespace std;

static const int DEFAULT_PORT  = 9100;
static const int WATCHDOG_MS   = 300;    // stop when the remote has been silent this long
static const int LOOP_MS       = 10;     // control loop period
static const int TELEMETRY_MS  = 200;
static const double PWM_MIN    = 300;    // below this the motors do not turn: ramps start and end here
static const double RAMP_UP    = 3000;   // PWM units per second (300 -> 1024 in about 0.25 s)
static const double RAMP_DOWN  = 8000;   // PWM units per second
static const int MAX_BALANCE   = 10;
static const double CAMERA_SMOOTH_S = 0.08;   // camera glides toward the remote's angles with this time
                                              // constant: late or bunched Wi-Fi packets and 1-degree steps
                                              // then give smooth motion instead of stop-and-go
static const double CAMERA_DEG_PER_S = 300;   // ... and at most this fast
static const int TRIG = 23, ECHO = 24;   // HC-SR04
static const int CAMERA_LINK_MS  = 3000; // camera off when the remote has been silent this long
static const int CAMERA_RETRY_MS = 5000; // if client.exe dies while wanted, start it again after this

static volatile bool stop_requested = false;

// Wi-Fi power saving holds incoming packets and delivers them in bursts (measured: up to
// ~50 ms late): commands arrive unevenly. Off while RCBot3 runs; restored when it quits.
static bool wifi_power_save_was_on()
{
	FILE* p = popen("iw dev wlan0 get power_save 2>/dev/null", "r");
	if (!p) return false;
	char line[128] = "";
	bool on = fgets(line, sizeof(line), p) && strstr(line, ": on");
	pclose(p);
	return on;
}
// GOPIFunDef.cpp expects every program to define sig_handler
void sig_handler(int) { stop_requested = true; }

// ---- camera servos: PCA9685 registers over I2C, with Adafruit ServoKit's exact angle math ----
class CameraServos {
public:
	static const int PAN = 14, TILT = 15;   // channels; pan 600-2500 us, tilt 750-2250 us (servo.py)

	// needs the PCA9685 already set up by servo.py (50 Hz, auto-increment)
	bool open_bus()
	{
		fd = open("/dev/i2c-1", O_RDWR);
		if (fd < 0 || ioctl(fd, I2C_SLAVE, 0x40) < 0) return fail();
		int prescale = read_reg(0xFE), mode1 = read_reg(0x00);
		if (prescale < 3 || mode1 < 0 || !(mode1 & 0x20) || (mode1 & 0x10)) return fail();
		frequency = 25000000.0 / 4096 / prescale;   // as adafruit_pca9685 computes it
		return true;
	}
	bool set(int channel, double angle)
	{
		if (fd < 0) return false;
		int min_us = channel == PAN ? 600 : 750, max_us = channel == PAN ? 2500 : 2250;
		int min_duty = (int)(min_us * frequency / 1e6 * 0xffff);
		int duty_range = (int)(max_us * frequency / 1e6 * 0xffff - min_duty);
		int duty = min_duty + (int)(angle / 180.0 * duty_range);
		int off = (duty + 1) >> 4;                  // 16-bit duty -> 12-bit PCA9685 count
		if (off == last_off[channel]) return true;  // no visible change: skip the I2C write
		last_off[channel] = off;
		unsigned char msg[5] = {(unsigned char)(0x06 + 4 * channel), 0, 0,
		                        (unsigned char)(off & 0xff), (unsigned char)(off >> 8)};
		return write(fd, msg, 5) == 5;
	}
private:
	int fd = -1;
	double frequency = 50;
	int last_off[16] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
	int read_reg(unsigned char reg)
	{
		unsigned char v;
		if (write(fd, &reg, 1) != 1 || read(fd, &v, 1) != 1) return -1;
		return v;
	}
	bool fail()
	{
		if (fd >= 0) close(fd);
		fd = -1;
		return false;
	}
};

// HC-SR04 distance in cm, with timeouts so a missing echo cannot hang the loop. -1 = no echo.
static double read_distance_cm()
{
	digitalWrite(TRIG, 0);
	delayMicroseconds(2);
	digitalWrite(TRIG, 1);
	delayMicroseconds(10);
	digitalWrite(TRIG, 0);
	unsigned int t0 = micros();
	while (digitalRead(ECHO) == 0)
		if (micros() - t0 > 30000) return -1;
	unsigned int start = micros();
	while (digitalRead(ECHO) == 1)
		if (micros() - start > 30000) return -1;
	return (micros() - start) * 0.01715;   // speed of sound, there and back
}

// ---- camera: client.exe streams video to the remote's computer (server.exe there) ----
static pid_t camera_pid = -1;

static void start_camera(const char* dest_ip, int sock)
{
	char exe[PATH_MAX];
	ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
	std::string dir = ".";
	if (n > 0) {
		exe[n] = 0;
		dir = exe;
		dir = dir.substr(0, dir.rfind('/'));
	}
	std::string client = dir + "/client.exe";
	if (access(client.c_str(), X_OK) != 0) {
		cout << "Camera: " << client << " not found. Build it with: make client" << endl;
		return;
	}
	pid_t pid = fork();
	if (pid == 0) {
		prctl(PR_SET_PDEATHSIG, SIGTERM);   // stop streaming if RCBot3 dies
		setpgid(0, 0);                      // Ctrl-C in RCBot3's terminal does not reach it
		close(sock);
		int in = open("/dev/null", O_RDONLY);
		int log = open("/tmp/robu_camera.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (in >= 0) dup2(in, STDIN_FILENO);
		if (log >= 0) { dup2(log, STDOUT_FILENO); dup2(log, STDERR_FILENO); }
		execl(client.c_str(), "client.exe", dest_ip, (char *)NULL);
		_exit(127);
	}
	if (pid < 0) {
		perror("Camera: fork");
		return;
	}
	camera_pid = pid;
	cout << "Camera on: streaming to " << dest_ip << " (log: /tmp/robu_camera.log)" << endl;
}

static void stop_camera()
{
	if (camera_pid <= 0) return;
	kill(camera_pid, SIGTERM);
	waitpid(camera_pid, NULL, 0);
	camera_pid = -1;
	cout << "Camera off" << endl;
}

// true while client.exe runs; notices when it has exited by itself
static bool camera_running()
{
	if (camera_pid <= 0) return false;
	if (waitpid(camera_pid, NULL, WNOHANG) == camera_pid) {
		camera_pid = -1;
		cout << "Camera stopped by itself: see /tmp/robu_camera.log" << endl;
		return false;
	}
	return true;
}


int main(int argc, char** argv)
{
	int port = argc > 1 ? atoi(argv[1]) : DEFAULT_PORT;
	if (wiringPiSetupGpio() == -1) {
		cerr << "trouble with wiringPi" << endl;
		return 1;
	}
	GOPI pi;   // exports the direction pins, sets the PWM and sensor pins, loads servo.py

	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = sig_handler;
	sigemptyset(&sa.sa_mask);
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);

	int sock = socket(AF_INET, SOCK_DGRAM, 0);
	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = INADDR_ANY;
	addr.sin_port = htons(port);
	if (sock < 0 || ::bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
		perror("UDP socket");
		pi.cleanGPIO();
		return 1;
	}

	double pan = 90, tilt = 90;              // angles sent to the servos
	double cam_pan = 90, cam_tilt = 90;      // smoothed camera position
	int target_pan = 90, target_tilt = 90;   // what the remote asks for
	pi.look(90, 90);      // through servo.py: initialises the PCA9685
	CameraServos servos;
	bool direct_servos = servos.open_bus();
	if (!direct_servos) cout << "Camera servos: no direct I2C access, using servo.py (slower)" << endl;

	// ultrasonic sensor on its own thread, so a slow echo never holds up the control loop
	std::atomic<int> distance_mm(-1);   // int: atomic<double> needs libatomic on the Pi
	std::thread sensor([&] {
		while (!stop_requested) {
			double d = read_distance_cm();
			distance_mm = d < 0 ? -1 : (int)(d * 10);
			delay(100);
		}
	});
	bool restore_power_save = wifi_power_save_was_on();
	if (restore_power_save && system("iw dev wlan0 set power_save off") == 0)
		cout << "Wi-Fi power saving off while RCBot3 runs (steadier commands)" << endl;
	else
		restore_power_save = false;
	cout << "RCBot3 listening for rc_remote3 on UDP port " << port << endl;

	// what the remote asks for
	int target_dir = 0, target_speed = 500;
	unsigned int last_seq = 0;
	unsigned int last_rx = 0;
	bool have_remote = false, watchdog_stopped = true;
	struct sockaddr_in peer;
	memset(&peer, 0, sizeof(peer));
	// what the motors are doing
	int cur_dir = 0;
	double cur_pwm = 0;
	unsigned int last_tick = millis(), last_telemetry = 0;
	// camera
	bool want_camera = false;
	unsigned int camera_started = 0;   // millis() of the last start, 0 = none since it was turned off

	pi.set_power(0);
	pi.move_bot(10);

	while (!stop_requested) {
		fd_set fds;
		FD_ZERO(&fds);
		FD_SET(sock, &fds);
		struct timeval tv = {0, LOOP_MS * 1000};
		int ready = select(sock + 1, &fds, NULL, NULL, &tv);
		unsigned int now = millis();

		// read every waiting packet; the newest one wins
		while (ready > 0) {
			char buf[128];
			struct sockaddr_in from;
			socklen_t flen = sizeof(from);
			ssize_t n = recvfrom(sock, buf, sizeof(buf) - 1, MSG_DONTWAIT,
			                     (struct sockaddr*)&from, &flen);
			if (n <= 0) break;
			buf[n] = 0;
			unsigned int seq;
			int dir, speed, balance, p, t, quit, cam = 0;
			if (sscanf(buf, "ROBU3 %u %d %d %d %d %d %d %d", &seq, &dir, &speed, &balance, &p, &t,
			           &quit, &cam) < 7) continue;   // older remotes send no camera field
			bool new_peer = !have_remote || from.sin_addr.s_addr != peer.sin_addr.s_addr
			                || from.sin_port != peer.sin_port;
			bool stale_link = now - last_rx > (unsigned)WATCHDOG_MS;
			if (!new_peer && !stale_link && seq <= last_seq) continue;   // out of order
			if (new_peer) cout << "Remote " << inet_ntoa(from.sin_addr) << " connected" << endl;
			peer = from;
			have_remote = true;
			last_seq = seq;
			last_rx = now;
			if (quit) {
				cout << "Quit from the remote" << endl;
				stop_requested = true;
				break;
			}
			target_dir = (dir >= 0 && dir <= 4) ? dir : 0;
			target_speed = speed < 0 ? 0 : speed > 1024 ? 1024 : speed;
			if (balance < -MAX_BALANCE) balance = -MAX_BALANCE;
			if (balance > MAX_BALANCE) balance = MAX_BALANCE;
			if (balance != pi.wheel_balance) {
				pi.wheel_balance = balance;
				int l, r;
				pi.wheel_pwm(target_speed, l, r);
				cout << "Wheel balance " << balance << " (PWM left " << l << ", right " << r << ")" << endl;
			}
			want_camera = cam == 1;
			target_pan = p < 0 ? 0 : p > 180 ? 180 : p;
			target_tilt = t < 0 ? 0 : t > 180 ? 180 : t;
		}

		// watchdog
		if (have_remote && now - last_rx > (unsigned)WATCHDOG_MS) {
			target_dir = 0;
			if (!watchdog_stopped) cout << "No commands from the remote: stopping" << endl;
			watchdog_stopped = true;
		} else if (have_remote) {
			watchdog_stopped = false;
		}

		// camera follows the remote's request while the remote is there
		bool camera_on = camera_running();
		bool remote_there = have_remote && now - last_rx <= (unsigned)CAMERA_LINK_MS;
		if (want_camera && remote_there) {
			if (!camera_on && (camera_started == 0 || now - camera_started >= (unsigned)CAMERA_RETRY_MS)) {
				camera_started = now ? now : 1;
				start_camera(inet_ntoa(peer.sin_addr), sock);
				camera_on = camera_running();
			}
		} else {
			if (camera_on) {
				if (!remote_there) cout << "Remote silent: ";
				stop_camera();
				camera_on = false;
			}
			camera_started = 0;
		}

		double dt = (now - last_tick) / 1000.0;
		last_tick = now;

		// camera: glide toward the target every loop (exponential smoothing, speed capped), so it
		// pans fluidly although the remote's angles arrive every 20-50 ms, sometimes late
		double cam_step = CAMERA_DEG_PER_S * dt, follow = 1 - exp(-dt / CAMERA_SMOOTH_S);
		double dp = (target_pan - cam_pan) * follow, dtl = (target_tilt - cam_tilt) * follow;
		cam_pan  += dp  > cam_step ? cam_step : dp  < -cam_step ? -cam_step : dp;
		cam_tilt += dtl > cam_step ? cam_step : dtl < -cam_step ? -cam_step : dtl;
		if (direct_servos) {   // fractions of a degree: smoother; a write (~0.3 ms) only on change
			servos.set(CameraServos::PAN, cam_pan);
			servos.set(CameraServos::TILT, cam_tilt);
		} else if ((int)(cam_pan + 0.5) != (int)pan || (int)(cam_tilt + 0.5) != (int)tilt) {
			pan = (int)(cam_pan + 0.5);
			tilt = (int)(cam_tilt + 0.5);
			pi.look((int)pan, (int)tilt);   // ~17 ms through servo.py
		}

		// ramping
		double want_pwm = target_dir ? target_speed : 0;
		if (cur_dir != target_dir) {
			if (cur_pwm > PWM_MIN) {
				cur_pwm -= RAMP_DOWN * dt;            // slow down before stopping or turning round
			} else {
				cur_pwm = 0;
				pi.set_power(0);
				if (target_dir == 0) {
					pi.move_bot(10);
					cout << "STOP" << endl;
				} else {
					pi.move_bot(target_dir);          // prints the direction
					cur_pwm = want_pwm < PWM_MIN ? want_pwm : PWM_MIN;
				}
				cur_dir = target_dir;
			}
		} else if (cur_dir != 0) {
			if (cur_pwm < want_pwm) {
				cur_pwm += RAMP_UP * dt;
				if (cur_pwm > want_pwm) cur_pwm = want_pwm;
			} else if (cur_pwm > want_pwm) {
				cur_pwm -= RAMP_DOWN * dt;
				if (cur_pwm < want_pwm) cur_pwm = want_pwm;
			}
		}
		pi.set_power((int)cur_pwm);   // applies the wheel balance

		// telemetry
		if (have_remote && now - last_telemetry >= (unsigned)TELEMETRY_MS) {
			last_telemetry = now;
			int mm = distance_mm;
			double distance = mm < 0 ? -1 : mm / 10.0;
			int l, r;
			pi.wheel_pwm((int)cur_pwm, l, r);
			char msg[64];
			int cam_state = camera_on ? 1 : want_camera ? 2 : 0;
			int len = snprintf(msg, sizeof(msg), "ROBU3T %d %d %d %.0f %d", cur_dir, l, r, distance,
			                   cam_state);
			sendto(sock, msg, len, 0, (struct sockaddr*)&peer, sizeof(peer));
		}
	}

	pi.set_power(0);
	pi.move_bot(10);
	stop_requested = true;
	sensor.join();
	stop_camera();
	pi.cleanGPIO();
	close(sock);
	if (restore_power_save && system("iw dev wlan0 set power_save on") == 0)
		cout << "Wi-Fi power saving back on" << endl;
	cout << "RCBot3 stopped" << endl;
	return 0;
}
