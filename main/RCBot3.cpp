// RCBot3: drive ROBU from rc_remote3, the standard way.
//
//  * The remote sends ROBU's full state (direction, speed, wheel balance, camera angles)
//    about 20 times a second over UDP while its window is open. It reads real
//    key-down/key-up events, so holding a key drives and releasing it stops.
//    Keys: w a s d drive, up/down speed, left/right wheel balance,
//    q reset balance, Esc quit (see rc_remote3.cpp).
//  * Watchdog: if no command arrives for WATCHDOG_MS, ROBU stops (Wi-Fi drop, remote
//    closed or crashed, ...).
//  * Smooth camera: the servos glide toward the remote's angles (CAMERA_SMOOTH_S), and
//    Wi-Fi power saving is off while RCBot3 runs, so packets arrive evenly.
//  * Ramping: motor power climbs to the set speed instead of jumping, and drops
//    before a stop or a change of direction. This keeps starts smooth and avoids the
//    current surges that pull the battery down.
//  * ROBU sends back its state, the ultrasonic distance and both wheel speeds (from the
//    encoders, counted by interrupts) 10 times a second.
//  * Low latency: nothing slow runs in the control loop. The ultrasonic sensor is read on
//    its own thread (a reading can take up to 60 ms), and the camera servos are set by
//    writing the PCA9685's registers over I2C (about 0.3 ms) instead of calling servo.py
//    (about 17 ms). servo.py is still used once at start, to initialise the PCA9685.
//  * Obstacle avoidance (gamepad LB on the remote): decided on the remote's computer
//    (rc_remote3, avoider.h: scans, the camera's floor view, where to go), so ROBU's Pi stays
//    free. ROBU carries out each step itself (ROBU3B), with its own sensors and no round trip:
//    a turn ends on the encoders (less the coasting the remote has learned), a back-up after so
//    many edges, and driving ahead stops at once on a reading under the step's stop distance.
//    Meanwhile ROBU sends telemetry every BRAIN_TELEMETRY_MS and at once on each ultrasonic
//    reading, and its head moves straight to its angle (BRAIN_HEAD_DEG_PER_S). ROBU stops if
//    the steps stop coming for WATCHDOG_MS.
//  * Camera: when the remote asks for it (rc_remote3 asks "Camera on?" at start),
//    RCBot3 starts client.exe, which streams video to the remote's computer, where
//    rc_remote3 receives it (object detection). The camera stops when the
//    remote turns it off, quits, or has been silent for CAMERA_LINK_MS.
//  * Straight lock (the remote's right stick double press, or G): driving straight ahead or back,
//    the wheels' power is set from the encoders (wheel_lock.h), so ROBU holds the heading it
//    started with, including the push of the front caster at a start from a stop; the wheel
//    balance then steers. The wheels' power ratios come from wheel_cal.txt (straight_cal), and
//    the lock refines and saves them as it drives. Not used in obstacle avoidance's steps.
//
//   Controller:   make REMOTE && ./rc_remote3.exe [host] [port]
//                 Answer y to "Connect with ROBU?": it starts RCBot3 here over ssh
//                 (nohup ./RCBot3.exe <port>, log in /tmp/rcbot3.log), building it if needed.
//   By hand:      make RCBOT3 && ./RCBot3.exe [port]          (default port 9100)
//   Esc on the remote, or Ctrl-C on ROBU, stops the motors and exits.
//
// Packets (text, one per datagram):
//   remote -> ROBU   "ROBU3 <seq> <dir> <speed> <balance> <pan> <tilt> <quit> [<camera> [<auto> [<snap> [<lock>]]]]"
//                    (snap 1: the head goes nearly straight to pan/tilt instead of gliding: Follow Mickey;
//                    lock 1: the straight lock, while the remote drives)
//                    dir 0 stop, 1 forward, 2 left, 3 right, 4 backward; speed = PWM 0-500 (WHEEL_MAX_SPEED);
//                    balance as GOPI::wheel_balance (+n: the left wheel n x 5 PWM more than the
//                    right, -n: the right more; up to 40);
//                    pan/tilt servo angles 0-180 (pan: larger = ROBU's left; tilt: larger = down,
//                    held at CAMERA_TILT_DOWN_MAX or less);
//                    quit 1 = stop and exit RCBot3; camera 1 = stream video to the remote;
//                    auto: ignored (obstacle avoidance runs on the remote: ROBU3B)
//   remote -> ROBU   "ROBU3B <seq> <goal> <dir> <speed> <balance> <pan> <limit_edges> <coast_ms> <stop_cm>"
//                    a step of the remote's obstacle avoidance (while these come, ROBU3's dir, speed,
//                    balance, pan and tilt are ignored; tilt is level): goal numbers the step (-1:
//                    avoidance off); limit_edges > 0: the step ends after that many encoder edges
//                    (both wheels averaged, counted once the motors run its way), less the edges
//                    coast_ms of the present speed will add; stop_cm > 0, driving ahead: it ends on
//                    a reading under stop_cm from a head settled straight ahead. An ended step
//                    keeps ROBU stopped until the next goal. Optional: the <ms> of the telemetry
//                    the step answers (ROBU logs the decision loop's delay from it), then <tilt>
//                    (the head's tilt; else level) and <flags>: 1 the straight lock on a straight
//                    drive, the balance steering it; 2 the stop_cm check with the head within
//                    BRAIN_LOOSE_DEG of ahead, moving or not (Find Mickey's drive: the head follows
//                    the doll)
//   ROBU -> remote   "ROBU3T <dir> <pwm_left> <pwm_right> <distance_cm> <camera> <speed_left> <speed_right>
//                    <tseq> <edges_left> <edges_right> <stalled> <auto> <pan> <tilt> <still_ms>"
//                    distance -1 = no echo; camera 0 off, 1 streaming, 2 asked for but not running;
//                    wheel speeds from the encoders (wheel_speed_now: get_speed's units);
//                    tseq numbers the telemetry (the remote counts the loss from ROBU);
//                    edges: encoder edges since RCBot3 started (odometer); stalled: bit 1 left,
//                    bit 2 right: powered but no encoder edge for STALL_MS (stuck, or the
//                    encoder disc is not passing through its sensor); auto: 1 while ROBU3B steps
//                    come; pan, tilt: where the head is (degrees); still_ms: how long it has been
//                    there (the remote learns its floor camera calibration only from a still, level
//                    head); then <ms> <pings> <reading_cm> <ping_ms> <done_goal> <done_why>: ROBU's
//                    millis(), ultrasonic readings so far, the last one (-1 no echo, 500 nothing in
//                    range) and the millis() its ping went out, and the last step ROBU ended itself
//                    (-1 none; why 1 its edge limit, 2 something close ahead); then <lock>
//                    <lock_edges>: the straight lock 0 off, 1 on, 2 holding a straight drive, and
//                    how far off it is (edges, + the right wheel behind; one edge ~2.2 degrees)
//   ROBU -> remote   "ROBU3W <t0_ms> <el0> <er0> <dt>,<dir>,<base>,<pwm_l>,<pwm_r>,<del>,<der>,<balance>,<flags> ..."
//                    wheel samples, about every 10 ms while ROBU drives and for WHEEL_TAIL_MS after it
//                    stops, WHEEL_BATCH at a time: the power and encoder edges of each wheel, so the
//                    remote can learn how to drive straight (wheel_log.h explains the fields)
//   ROBU -> remote   "ROBU3S <cpu_pct> <load1> <ram_used_mb> <ram_total_mb> <temp_c> <throttled>
//                    <wifi_dbm> <wifi_link> <uptime_s> <wifi_mbps> <tx_kbps> <rx_kbps> <ip> <ssid>"
//                    once a second: ROBU's Pi (system panel). throttled = the firmware's
//                    get_throttled bits in hex (0x1 under-voltage now, 0x4 throttled now, 0x10000
//                    under-voltage since boot, ...); wifi_dbm 0 = unknown; wifi_mbps the Wi-Fi
//                    link's bit rate (0 unknown); tx/rx_kbps wlan0's traffic over the last second;
//                    ip wlan0's address ("-" none); ssid the network's name, the rest of the line
//   ROBU -> remote   "ROBU3H <arm_mhz> <arm_max_mhz> <core_v> <sd_used_gb> <sd_total_gb> <pings>
//                    <echoes> <far> <cmd_rx> <cmd_expected>" once a second: health. arm_mhz the
//                    clock the firmware really runs (it halves it on under-voltage, which Linux's
//                    cpufreq does not show), arm_max_mhz the clock asked for; ultrasound pings
//                    sent, echoes heard and echoes too long (out of range) since the last
//                    ROBU3H; command packets received and expected (from their numbers) since
//                    then: the loss toward ROBU
//   remote -> ROBU   "ROBU3P <id>"  ping: answered at once with "ROBU3Q <id>" (round-trip delay)
//   (ROBU3V, the camera's floor distances, is no longer sent: the remote uses them itself)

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
#include <sys/statvfs.h>
#include <stdint.h>
#include <net/if.h>
#include <linux/wireless.h>
#include <linux/i2c-dev.h>
#include <atomic>
#include <cmath>
#include <ctime>
#include <algorithm>
#include <thread>
#include <mutex>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <wiringPi.h>
#include "../motor/gpio_pin.h"
#include "../motor/motor.h"
#include "../motor/wheel_lock.h"
#include "../sensors/sonar.h"
using namespace std;

static const int DEFAULT_PORT  = 9100;
static const int WATCHDOG_MS   = 300;    // stop when the remote has been silent this long
static const int LOOP_MS       = 10;     // control loop period
static const int TELEMETRY_MS  = 100;    // state, distance and wheel speeds to the remote
static const int WHEEL_SAMPLE_MS = 10;   // wheel samples (ROBU3W) this often while driving ...
static const int WHEEL_TAIL_MS   = 1000; // ... and this long after a stop (coasting)
static const int WHEEL_BATCH     = 10;   // samples per packet (a packet stays under 512 bytes)
static const int SYSTEM_MS     = 1000;
static const int STALL_MS      = 800;    // a wheel powered this long without an encoder edge: stalled   // ROBU's Pi: CPU, RAM, temperature, power, Wi-Fi
static const double PWM_MIN    = 270;    // the lowest power used (remote control: 270-500): ramps start and end here
static const double RAMP_UP    = 3000;   // PWM units per second (300 -> 1024 in about 0.25 s)
static const double RAMP_DOWN  = 8000;   // PWM units per second
// the remote's brain (Find Mickey, obstacle avoidance) driving ahead or back: a gentle start, from the lowest power
// up to the set speed (290 -> 470 in ~0.6 s), the straight lock (the learned wheel ratios) holding all the way;
// its spins a little gentler too. Stopping stays quick. It never drives below BRAIN_PWM_MIN
static const double BRAIN_PWM_MIN   = 290;
static const double BRAIN_PWM_START = BRAIN_PWM_MIN;
static const double BRAIN_RAMP_UP   = 300;    // PWM units per second, driving ahead or back
static const double BRAIN_SPIN_RAMP_UP = 1000;   // spinning
static const int MAX_BALANCE   = WHEEL_BALANCE_MAX;      // the remote's balance: steps of 5 PWM
static const int BRAIN_MAX_BALANCE = WHEEL_BALANCE_PCT_MAX;   // obstacle avoidance's: steps of 5%
static const double CAMERA_SMOOTH_S = 0.08;   // camera glides toward the remote's angles with this time
                                              // constant: late or bunched Wi-Fi packets and 1-degree steps
                                              // then give smooth motion instead of stop-and-go
static const double CAMERA_DEG_PER_S = 300;   // ... and at most this fast
// snap (the remote's Follow Mickey, ROBU3's snap field): the head goes nearly straight to each angle,
// the remote's angles being steady (28 a second, already smoothed there) and quickness what counts
static const double CAMERA_SNAP_S = 0.02, CAMERA_SNAP_DEG_PER_S = 500;
static const int CAMERA_TILT_DOWN_MAX = 129;  // lowest the camera may look (larger tilt = down; 90 level),
                                              // measured 2026-12-25; whatever the remote sends
// obstacle avoidance runs on the remote's computer (rc_remote3, avoider.h); ROBU carries out its
// motion steps (ROBU3B): the head moves straight to its angle at this speed meanwhile
static const double BRAIN_HEAD_DEG_PER_S = 400;
static const int BRAIN_TELEMETRY_MS = 20;   // telemetry this often meanwhile, and at once on each reading
static const int BRAIN_SETTLE_MS = 60;      // a reading counts for ROBU's own stop from this long after the head stops
static const double BRAIN_LOOSE_DEG = 12;   // ... or, with ROBU3B flag 2, with the head this close to ahead (moving or not)
static const int CAMERA_LINK_MS  = 3000; // camera off when the remote has been silent this long
static const int CAMERA_RETRY_MS = 5000; // if client.exe dies while wanted, start it again after this

static volatile bool stop_requested = false;

// ---- ROBU's Pi, for the remote's system panel: read on their own thread (file reads only,
// a few times a second at most), so they never hold up the control loop ----
struct SystemInfo {
	double cpu_pct = 0, load1 = 0, temp_c = 0, ram_used_mb = 0, ram_total_mb = 0, uptime_s = 0;
	unsigned throttled = 0;
	int wifi_dbm = 0, wifi_link = 0;
	double wifi_mbps = 0, tx_kbps = 0, rx_kbps = 0;
	double arm_mhz = 0, arm_max_mhz = 0, core_v = 0, sd_used_gb = 0, sd_total_gb = 0;
	char ip[INET_ADDRSTRLEN] = "-";
	char ssid[IW_ESSID_MAX_SIZE + 1] = "";
};
// the previous reading, for CPU use and Wi-Fi traffic since then
struct SystemPrev {
	unsigned long long busy = 0, total = 0, rx = 0, tx = 0;
	double t = 0;
};
static bool read_file(const char* path, char* buf, size_t len)
{
	FILE* f = fopen(path, "r");
	if (!f) return false;
	size_t n = fread(buf, 1, len - 1, f);
	fclose(f);
	buf[n] = 0;
	return n > 0;
}
// wlan0's link bit rate, address and network name: ioctls, no program to start
static void read_wifi(SystemInfo& s)
{
	int fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (fd < 0) return;
	struct iwreq w;
	memset(&w, 0, sizeof(w));
	strncpy(w.ifr_name, "wlan0", IFNAMSIZ - 1);
	if (ioctl(fd, SIOCGIWRATE, &w) == 0) s.wifi_mbps = w.u.bitrate.value / 1e6;
	memset(&w, 0, sizeof(w));
	strncpy(w.ifr_name, "wlan0", IFNAMSIZ - 1);
	char essid[IW_ESSID_MAX_SIZE + 1] = "";
	w.u.essid.pointer = essid;
	w.u.essid.length = IW_ESSID_MAX_SIZE;
	if (ioctl(fd, SIOCGIWESSID, &w) == 0) {
		size_t n = 0;
		for (size_t i = 0; essid[i] && n < sizeof(s.ssid) - 1; i++)
			s.ssid[n++] = (essid[i] >= 32 && essid[i] < 127) ? essid[i] : '?';
		s.ssid[n] = 0;
	}
	struct ifreq r;
	memset(&r, 0, sizeof(r));
	strncpy(r.ifr_name, "wlan0", IFNAMSIZ - 1);
	if (ioctl(fd, SIOCGIFADDR, &r) == 0)
		inet_ntop(AF_INET, &((struct sockaddr_in*)&r.ifr_addr)->sin_addr, s.ip, sizeof(s.ip));
	close(fd);
}
// a firmware mailbox property (as vcgencmd asks): tag with one id in, its value out
static bool firmware_value(uint32_t tag, uint32_t id, uint32_t& value)
{
	int fd = open("/dev/vcio", O_RDONLY);
	if (fd < 0) return false;
	uint32_t p[8] __attribute__((aligned(16))) = {8 * 4, 0, tag, 8, 0, id, 0, 0};
	int r = ioctl(fd, _IOWR(100, 0, char*), p);
	close(fd);
	if (r < 0 || p[1] != 0x80000000) return false;
	value = p[6];
	return true;
}
static void read_system(SystemInfo& s, SystemPrev& prev)
{
	unsigned long long& prev_busy = prev.busy;
	unsigned long long& prev_total = prev.total;
	char buf[2048];
	unsigned long long u, ni, sy, id, io, irq, sirq, st;
	if (read_file("/proc/stat", buf, sizeof(buf)) &&
	    sscanf(buf, "cpu %llu %llu %llu %llu %llu %llu %llu %llu", &u, &ni, &sy, &id, &io, &irq, &sirq, &st) == 8) {
		unsigned long long busy = u + ni + sy + irq + sirq + st, total = busy + id + io;
		if (total > prev_total) s.cpu_pct = 100.0 * (busy - prev_busy) / (total - prev_total);
		prev_busy = busy;
		prev_total = total;
	}
	if (read_file("/proc/loadavg", buf, sizeof(buf))) sscanf(buf, "%lf", &s.load1);
	if (read_file("/proc/meminfo", buf, sizeof(buf))) {
		const char* t = strstr(buf, "MemTotal:");
		const char* a = strstr(buf, "MemAvailable:");
		long total_kb = 0, avail_kb = 0;
		if (t) sscanf(t, "MemTotal: %ld", &total_kb);
		if (a) sscanf(a, "MemAvailable: %ld", &avail_kb);
		s.ram_total_mb = total_kb / 1024.0;
		s.ram_used_mb = (total_kb - avail_kb) / 1024.0;
	}
	if (read_file("/sys/class/thermal/thermal_zone0/temp", buf, sizeof(buf))) s.temp_c = atoi(buf) / 1000.0;
	if (read_file("/sys/devices/platform/soc/soc:firmware/get_throttled", buf, sizeof(buf)))
		s.throttled = (unsigned)strtoul(buf, NULL, 16);
	if (read_file("/proc/net/wireless", buf, sizeof(buf))) {
		const char* w = strstr(buf, "wlan0:");
		float link = 0, level = 0;
		if (w && sscanf(w, "wlan0: %*s %f %f", &link, &level) == 2) {
			s.wifi_link = (int)link;
			s.wifi_dbm = (int)level;
		}
	}
	if (read_file("/proc/uptime", buf, sizeof(buf))) sscanf(buf, "%lf", &s.uptime_s);
	// wlan0's traffic: bytes received and sent, as rates since the last reading
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	double t = ts.tv_sec + ts.tv_nsec * 1e-9;
	if (read_file("/proc/net/dev", buf, sizeof(buf))) {
		const char* w = strstr(buf, "wlan0:");
		unsigned long long rx = 0, tx = 0;
		if (w && sscanf(w, "wlan0: %llu %*u %*u %*u %*u %*u %*u %*u %llu", &rx, &tx) == 2) {
			if (prev.t > 0 && t > prev.t && rx >= prev.rx && tx >= prev.tx) {
				s.rx_kbps = (rx - prev.rx) * 8 / 1000.0 / (t - prev.t);
				s.tx_kbps = (tx - prev.tx) * 8 / 1000.0 / (t - prev.t);
			}
			prev.rx = rx;
			prev.tx = tx;
			prev.t = t;
		}
	}
	read_wifi(s);
	uint32_t v;
	if (firmware_value(0x00030047, 3, v)) s.arm_mhz = v / 1e6;       // ARM clock, measured
	if (firmware_value(0x00030002, 3, v)) s.arm_max_mhz = v / 1e6;   // ARM clock, asked for
	if (firmware_value(0x00030003, 1, v)) s.core_v = v / 1e6;        // core voltage, uV
	struct statvfs fs;
	if (statvfs("/", &fs) == 0) {
		s.sd_total_gb = fs.f_blocks * (double)fs.f_frsize / 1e9;
		s.sd_used_gb = (fs.f_blocks - fs.f_bavail) * (double)fs.f_frsize / 1e9;
	}
}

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
// Ctrl-C / SIGTERM: stop the loop (the motors stop and the pins are released on the way out)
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

// ---- camera: client.exe streams video to the remote's computer (rc_remote3 there) ----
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
	GOPI pi;   // exports the direction pins, sets the PWM and encoder pins, loads servo.py
	sonar_setup();   // the ultrasonic sensor (sensors/sonar.h)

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
	// commands and telemetry go out ahead of the video: Wi-Fi (WMM) sends packets marked
	// expedited (DSCP EF) from its voice queue. Without it, telemetry waited behind video
	// frames: the decision loop's delay rose from 10 ms to 35 ms, at times 200 ms (2026-12-25)
	{
		int tos = 0xb8, prio = 6;
		setsockopt(sock, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
		setsockopt(sock, SOL_SOCKET, SO_PRIORITY, &prio, sizeof(prio));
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
	std::mutex system_mutex;
	SystemInfo system_info;
	std::thread system_reader([&] {
		SystemPrev prev;
		while (!stop_requested) {
			SystemInfo s;
			read_system(s, prev);
			{
				std::lock_guard<std::mutex> lock(system_mutex);
				system_info = s;
			}
			for (int i = 0; i < SYSTEM_MS / 50 && !stop_requested; i++) delay(50);
		}
	});
	std::atomic<unsigned> sonar_pings(0), sonar_echoes(0), sonar_far(0);   // for ROBU3H
	std::atomic<int> sample_mm(-1);          // the last reading for obstacle avoidance: 5000 = nothing in range
	std::atomic<unsigned> sample_t(0);       // ... and millis() when its ping was sent
	std::atomic<bool> avoiding(false);       // the remote's obstacle avoidance on: read the sensor faster
	std::thread sensor([&] {
		while (!stop_requested) {
			unsigned t = millis();
			double d = sonar_read_cm();   // cm, SONAR_NO_ECHO (also under 2 cm) or SONAR_FAR
			sample_t = t;
			distance_mm = d < 0 ? -1 : (int)(d * 10);
			sample_mm = d == SONAR_FAR ? 5000 : d < 0 ? -1 : (int)(d * 10);
			if (d != SONAR_NO_ECHO) sonar_echoes++;
			if (d == SONAR_FAR) sonar_far++;
			sonar_pings++;                   // last: a new reading is complete
			delay(avoiding ? 40 : 100);      // 40 ms: the echoes of the last ping have died away
		}
	});
	bool restore_power_save = wifi_power_save_was_on();
	if (restore_power_save && system("iw dev wlan0 set power_save off") == 0)
		cout << "Wi-Fi power saving off while RCBot3 runs (steadier commands)" << endl;
	else
		restore_power_save = false;
	cout << "RCBot3 listening for rc_remote3 on UDP port " << port << endl;

	// what the remote asks for, and what ROBU does (the remote's driving, or a step of its obstacle
	// avoidance: ROBU3B)
	int remote_dir = 0, remote_speed = 500, remote_pan = 90, remote_tilt = 90, remote_balance = 0;
	bool remote_snap = false;   // the remote asks for a quick head (Follow Mickey)
	// straight lock (wheel_lock.h), asked for by the remote; only while the remote drives, never in a
	// step of its obstacle avoidance (that sets the balance itself: trim and steering)
	bool remote_lock = false;
	WheelLock lock;
	int lock_dir = 0;
	if (lock.cal.load()) cout << "Wheel calibration from " << WHEEL_CAL_FILE << endl;
	else cout << "No " << WHEEL_CAL_FILE << ": the straight lock steers on the encoders alone until it has learned" << endl;
	int out_l = 0, out_r = 0;   // the PWM values written to the wheels
	int target_dir = 0, target_speed = 500;
	unsigned seen_pings = 0;
	// obstacle avoidance's present step (ROBU3B), and how it ended
	bool brain_on = false, goal_counting = false, goal_ended = false, tele_now = false;
	unsigned brain_seq = 0, brain_rx = 0;
	int brain_goal = -1, brain_dir = 0, brain_speed = 0, brain_balance = 0, brain_pan = 90, brain_coast_ms = 0;
	int brain_tilt = 90;          // the head's tilt (Find Mickey; obstacle avoidance: level)
	bool brain_lock = false;      // the straight lock on its straight drives (Find Mickey)
	bool brain_loose = false;     // stop_cm with the head roughly ahead, moving or not (Find Mickey)
	double brain_limit = 0, brain_stop_cm = 0;
	long goal_el = 0, goal_er = 0, rate_e = 0;
	unsigned rate_t = 0;
	double edge_rate = 0;                    // edges/s, both wheels averaged
	int done_goal = -1, done_why = 0;        // the last step ROBU ended itself: 1 its edge limit, 2 something close
	unsigned loop_sum = 0, loop_n = 0, loop_max = 0, loop_report = 0;   // telemetry -> its step back, ms
	unsigned int last_seq = 0;
	unsigned int last_rx = 0;
	bool have_remote = false, watchdog_stopped = true;
	struct sockaddr_in peer;
	memset(&peer, 0, sizeof(peer));
	// what the motors are doing
	int cur_dir = 0;
	// head held still (the remote's floor camera learns only from a still head; ROBU's own stop
	// uses readings from a settled head)
	unsigned head_still_since = 0;
	double still_pan = -1, still_tilt = -1;
	double cur_pwm = 0;
	unsigned int last_tick = millis(), last_telemetry = 0, last_system = 0;
	// wheel samples for the remote (ROBU3W)
	char wheel_msg[512];
	int wheel_len = 0, wheel_n = 0;
	unsigned wheel_t0 = 0, wheel_last = 0, wheel_moving = 0;
	long wheel_el0 = 0, wheel_er0 = 0;
	// health: command packets received / expected, telemetry numbering, ultrasound counts
	unsigned int cmd_rx = 0, cmd_first = 0, cmd_newest = 0, tseq = 0;
	bool cmd_counting = false;
	unsigned int prev_pings = 0, prev_echoes = 0, prev_far = 0;
	// stall: a wheel powered but without encoder edges
	long stall_edges[2] = {-1, -1};
	unsigned int stall_since[2] = {0, 0};
	bool stalled[2] = {false, false};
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
			char buf[512];   // ROBU3V (camera floor distances) is ~350 bytes
			struct sockaddr_in from;
			socklen_t flen = sizeof(from);
			ssize_t n = recvfrom(sock, buf, sizeof(buf) - 1, MSG_DONTWAIT,
			                     (struct sockaddr*)&from, &flen);
			if (n <= 0) break;
			buf[n] = 0;
			if (!strncmp(buf, "ROBU3B ", 7)) {   // a step of the remote's obstacle avoidance
				unsigned bseq, answers = 0;
				int g, d, sp, bal, bp, cms, bt = 90, blk = 0;
				double lim, scm;
				int got = sscanf(buf, "ROBU3B %u %d %d %d %d %d %lf %d %lf %u %d %d", &bseq, &g, &d, &sp, &bal, &bp, &lim, &cms,
				                 &scm, &answers, &bt, &blk);
				if (got < 9) continue;
				if (got == 10 && answers && now - answers < 5000) {   // the telemetry it answers: the loop's delay
					loop_sum += now - answers;
					loop_n++;
					loop_max = std::max(loop_max, now - answers);
				}
				if (!have_remote || from.sin_addr.s_addr != peer.sin_addr.s_addr) continue;
				if (brain_on && bseq <= brain_seq && now - brain_rx <= (unsigned)WATCHDOG_MS) continue;   // out of order
				brain_seq = bseq;
				brain_rx = now;
				last_rx = now;
				if (g < 0) {   // avoidance off
					if (brain_on) cout << "Obstacle avoidance off (the remote)" << endl;
					brain_on = false;
					continue;
				}
				if (!brain_on) cout << "Obstacle avoidance on (decided on the remote)" << endl;
				brain_on = true;
				if (g != brain_goal) {   // a new step: count its edges once the motors run its way
					brain_goal = g;
					goal_counting = false;
					goal_ended = false;
				}
				brain_dir = (d >= 0 && d <= 4) ? d : 0;
				brain_speed = sp < 0 ? 0 : sp > WHEEL_MAX_SPEED ? WHEEL_MAX_SPEED : sp;
				brain_balance = bal < -BRAIN_MAX_BALANCE ? -BRAIN_MAX_BALANCE : bal > BRAIN_MAX_BALANCE ? BRAIN_MAX_BALANCE : bal;
				brain_pan = bp < 0 ? 0 : bp > 180 ? 180 : bp;
				brain_tilt = got >= 11 ? (bt < 0 ? 0 : bt > CAMERA_TILT_DOWN_MAX ? CAMERA_TILT_DOWN_MAX : bt) : 90;
				brain_lock = got >= 12 && (blk & 1);
				brain_loose = got >= 12 && (blk & 2);
				brain_limit = lim;
				brain_coast_ms = cms < 0 ? 0 : cms > 500 ? 500 : cms;
				brain_stop_cm = scm;
				continue;
			}
			if (!strncmp(buf, "ROBU3P ", 7)) {   // ping: answer at once
				char reply[64];
				int len = snprintf(reply, sizeof(reply), "ROBU3Q %.40s", buf + 7);
				sendto(sock, reply, len, 0, (struct sockaddr*)&from, flen);
				continue;
			}
			unsigned int seq;
			int dir, speed, balance, p, t, quit, cam = 0, autoreq = 0, snap = 0, lk = 0;
			if (sscanf(buf, "ROBU3 %u %d %d %d %d %d %d %d %d %d %d", &seq, &dir, &speed, &balance, &p, &t,
			           &quit, &cam, &autoreq, &snap, &lk) < 7) continue;   // older remotes send no camera, auto, snap, lock fields
			bool new_peer = !have_remote || from.sin_addr.s_addr != peer.sin_addr.s_addr
			                || from.sin_port != peer.sin_port;
			bool stale_link = now - last_rx > (unsigned)WATCHDOG_MS;
			if (!new_peer && !stale_link && seq <= last_seq) continue;   // out of order
			if (new_peer) cout << "Remote " << inet_ntoa(from.sin_addr) << " connected" << endl;
			if (new_peer || stale_link || !cmd_counting) {   // count from here
				cmd_rx = 0;
				cmd_first = seq;
				cmd_counting = true;
			}
			cmd_rx++;
			cmd_newest = seq;
			peer = from;
			have_remote = true;
			last_seq = seq;
			last_rx = now;
			if (quit) {
				cout << "Quit from the remote" << endl;
				stop_requested = true;
				break;
			}
			remote_dir = (dir >= 0 && dir <= 4) ? dir : 0;
			remote_speed = speed < 0 ? 0 : speed > WHEEL_MAX_SPEED ? WHEEL_MAX_SPEED : speed;
			(void)autoreq;   // obstacle avoidance now runs on the remote (ROBU3B)
			if (balance < -MAX_BALANCE) balance = -MAX_BALANCE;
			if (balance > MAX_BALANCE) balance = MAX_BALANCE;
			if (balance != remote_balance) {
				remote_balance = balance;
				pi.wheel_balance = balance;
				int l, r;
				pi.wheel_pwm(remote_speed, l, r);
				cout << "Wheel balance " << balance << " (PWM left " << l << ", right " << r << ")" << endl;
			}
			want_camera = cam == 1;
			remote_snap = snap == 1;
			if ((lk == 1) != remote_lock) {
				remote_lock = lk == 1;
				cout << "Straight lock " << (remote_lock ? "on" : "off") << endl;
			}
			remote_pan = p < 0 ? 0 : p > 180 ? 180 : p;
			remote_tilt = t < 0 ? 0 : t > CAMERA_TILT_DOWN_MAX ? CAMERA_TILT_DOWN_MAX : t;
		}

		// obstacle avoidance's step: ROBU ends it itself on its edge limit (a turn, less the coasting
		// expected at this speed; a back-up) or, driving ahead, on a reading under its stop distance
		if (brain_on && now - brain_rx > (unsigned)WATCHDOG_MS) {
			cout << "Obstacle avoidance: nothing from the remote: stopping" << endl;
			brain_on = false;
		}
		avoiding = brain_on;
		if (loop_n && now - loop_report >= 1000) {
			cout << "Decision loop (telemetry to the remote's step back): " << loop_sum / loop_n << " ms average, "
			     << loop_max << " ms most, " << loop_n << " steps" << endl;
			loop_sum = loop_n = loop_max = 0;
			loop_report = now;
		}
		{
			long el = encoder_edges(LEFT_ENCODER_PIN), er = encoder_edges(RIGHT_ENCODER_PIN);
			if (now - rate_t >= 50) {
				if (rate_t) edge_rate = (el + er - rate_e) / 2.0 / ((now - rate_t) / 1000.0);
				rate_e = el + er;
				rate_t = now;
			}
			unsigned pings = sonar_pings;
			bool fresh = pings != seen_pings;
			seen_pings = pings;
			if (fresh && brain_on) tele_now = true;   // each reading to the remote at once
			if (brain_on && !goal_ended && brain_dir) {
				if (!goal_counting && cur_dir == brain_dir) {
					goal_counting = true;
					goal_el = el;
					goal_er = er;
				}
				double done = goal_counting ? ((el - goal_el) + (er - goal_er)) / 2.0 : 0;
				int mm = sample_mm;
				unsigned ping_t = sample_t;
				int why = 0;
				if (brain_limit > 0 && goal_counting && done + edge_rate * brain_coast_ms / 1000.0 >= brain_limit)
					why = 1;
				else if (brain_stop_cm > 0 && brain_dir == 1 && fresh && mm >= 0 && mm < 5000 &&
				         (brain_loose ? fabs(cam_pan - 90) < BRAIN_LOOSE_DEG
				                      : fabs(cam_pan - 90) < 2 && (int)(ping_t - head_still_since) >= BRAIN_SETTLE_MS) &&
				         mm / 10.0 < brain_stop_cm) {
					why = 2;
					cout << "Something " << mm / 10 << " cm ahead: stopped" << endl;
				}
				if (why) {
					goal_ended = true;
					done_goal = brain_goal;
					done_why = why;
					tele_now = true;
				}
			}
		}
		if (brain_on) {
			target_dir = goal_ended ? 0 : brain_dir;
			target_speed = brain_speed;
			target_pan = brain_pan;
			target_tilt = brain_tilt;   // obstacle avoidance: level, for the sensor
			pi.wheel_balance = brain_balance;   // its steering and the encoders' trim
			pi.balance_percent = true;          // in steps of 5% (avoider.h), not the remote's 5 PWM
		} else {
			target_dir = remote_dir;
			target_speed = remote_speed;
			target_pan = remote_pan;
			target_tilt = remote_tilt;
			pi.wheel_balance = remote_balance;
			pi.balance_percent = false;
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
		// (obstacle avoidance: straight there at BRAIN_HEAD_DEG_PER_S, so a scan is quick and the
		// remote knows when the head has arrived; snap, for the remote's Follow Mickey: nearly straight)
		double cam_step = (brain_on ? BRAIN_HEAD_DEG_PER_S : remote_snap ? CAMERA_SNAP_DEG_PER_S : CAMERA_DEG_PER_S) * dt;
		double follow = brain_on ? 1 : 1 - exp(-dt / (remote_snap ? CAMERA_SNAP_S : CAMERA_SMOOTH_S));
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

		// still: the head not moved, ROBU not turned or backed up (since when)
		if (fabs(cam_pan - still_pan) > 0.05 || fabs(cam_tilt - still_tilt) > 0.05) {
			still_pan = cam_pan;
			still_tilt = cam_tilt;
			head_still_since = now;
		}

		// ramping
		double want_pwm = target_dir ? target_speed : 0;
		if (brain_on && target_dir && want_pwm < BRAIN_PWM_MIN) want_pwm = BRAIN_PWM_MIN;   // (automatic: 290 at least)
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
					double start = brain_on ? BRAIN_PWM_START : PWM_MIN;
					cur_pwm = want_pwm < start ? want_pwm : start;
				}
				cur_dir = target_dir;
			}
		} else if (cur_dir != 0) {
			if (cur_pwm < want_pwm) {
				bool straight = cur_dir == 1 || cur_dir == 4;
				cur_pwm += (brain_on ? (straight ? BRAIN_RAMP_UP : BRAIN_SPIN_RAMP_UP) : RAMP_UP) * dt;
				if (cur_pwm > want_pwm) cur_pwm = want_pwm;
			} else if (cur_pwm > want_pwm) {
				cur_pwm -= RAMP_DOWN * dt;
				if (cur_pwm < want_pwm) cur_pwm = want_pwm;
			}
		}
		// the wheels' power: the wheel balance, or the straight lock driving straight ahead or back
		// (it holds the heading from the start of each straight drive; the balance then steers)
		{
			long el = encoder_edges(LEFT_ENCODER_PIN), er = encoder_edges(RIGHT_ENCODER_PIN);
			bool use_lock = (brain_on ? brain_lock : remote_lock) && (cur_dir == 1 || cur_dir == 4) && cur_pwm > 0;
			if (use_lock && (!lock.active() || lock_dir != cur_dir)) {
				lock.start(cur_dir, now, el, er);
				lock_dir = cur_dir;
			}
			if (!use_lock && lock.active()) {
				lock.stop();
				cout << "Straight lock: " << std::showpos << lock.error_edges() << std::noshowpos
				     << " edges off at the end, " << lock.start_peak() << " at most in the start" << endl;
				if (lock.learned() && lock.cal.save(WHEEL_CAL_FILE, "RCBot3"))
					cout << "Straight lock: learned wheel ratios saved to " << WHEEL_CAL_FILE << endl;
			}
			if (lock.active()) lock.power(now, (int)cur_pwm, pi.wheel_balance, el, er, out_l, out_r);
			else pi.wheel_pwm((int)cur_pwm, out_l, out_r);
			pi.set_wheels(out_l, out_r);
		}

		// stall: a wheel powered (at least PWM_MIN) with no encoder edge for STALL_MS
		{
			long edges[2] = {encoder_edges(LEFT_ENCODER_PIN), encoder_edges(RIGHT_ENCODER_PIN)};
			int pw[2] = {out_l, out_r};
			for (int i = 0; i < 2; i++) {
				bool powered = cur_dir != 0 && pw[i] >= PWM_MIN;
				if (!powered || edges[i] != stall_edges[i]) {
					stall_edges[i] = edges[i];
					stall_since[i] = now;
				}
				bool st = powered && now - stall_since[i] >= (unsigned)STALL_MS;
				if (st && !stalled[i]) cout << (i ? "Right" : "Left") << " wheel stalled (no encoder edges)" << endl;
				stalled[i] = st;
			}
		}

		// wheel samples: power and edges of each wheel, while driving and just after (ROBU3W)
		if (cur_dir != 0) wheel_moving = now;
		if (have_remote && wheel_moving && now - wheel_moving <= (unsigned)WHEEL_TAIL_MS &&
		    now - wheel_last >= (unsigned)WHEEL_SAMPLE_MS) {
			long el = encoder_edges(LEFT_ENCODER_PIN), er = encoder_edges(RIGHT_ENCODER_PIN);
			if (wheel_n == 0) {
				wheel_t0 = now;
				wheel_el0 = el;
				wheel_er0 = er;
				wheel_len = snprintf(wheel_msg, sizeof(wheel_msg), "ROBU3W %u %ld %ld", now, el, er);
			}
			int flags = (!(brain_on ? brain_lock : remote_lock) ? 0 : lock.active() ? 2 : 1) | (brain_on ? 4 : 0);
			wheel_len += snprintf(wheel_msg + wheel_len, sizeof(wheel_msg) - wheel_len, " %u,%d,%d,%d,%d,%ld,%ld,%d,%d",
			                      now - wheel_t0, cur_dir, (int)cur_pwm, out_l, out_r, el - wheel_el0, er - wheel_er0,
			                      pi.wheel_balance, flags);
			wheel_last = now;
			if (++wheel_n >= WHEEL_BATCH || wheel_len > (int)sizeof(wheel_msg) - 60) {
				sendto(sock, wheel_msg, wheel_len, 0, (struct sockaddr*)&peer, sizeof(peer));
				wheel_n = 0;
			}
		} else if (wheel_n > 0 && (now - wheel_moving > (unsigned)WHEEL_TAIL_MS || !have_remote)) {
			if (have_remote) sendto(sock, wheel_msg, wheel_len, 0, (struct sockaddr*)&peer, sizeof(peer));
			wheel_n = 0;   // the tail after a stop is over: what is left goes now
		}

		// telemetry
		if (have_remote && now - last_system >= (unsigned)SYSTEM_MS) {
			last_system = now;
			SystemInfo si;
			{
				std::lock_guard<std::mutex> lock(system_mutex);
				si = system_info;
			}
			char msg[256];
			int len = snprintf(msg, sizeof(msg), "ROBU3S %.0f %.2f %.0f %.0f %.1f 0x%x %d %d %.0f %.1f %.0f %.0f %s %s",
			                   si.cpu_pct, si.load1, si.ram_used_mb, si.ram_total_mb, si.temp_c,
			                   si.throttled, si.wifi_dbm, si.wifi_link, si.uptime_s, si.wifi_mbps,
			                   si.tx_kbps, si.rx_kbps, si.ip, si.ssid);
			len = std::min(len, (int)sizeof(msg) - 1);
			sendto(sock, msg, len, 0, (struct sockaddr*)&peer, sizeof(peer));
			// health
			unsigned int pings = sonar_pings, echoes = sonar_echoes, far = sonar_far;
			unsigned int expected = cmd_counting ? cmd_newest + 1 - cmd_first : 0;
			len = snprintf(msg, sizeof(msg), "ROBU3H %.0f %.0f %.4f %.2f %.2f %u %u %u %u %u",
			               si.arm_mhz, si.arm_max_mhz, si.core_v, si.sd_used_gb, si.sd_total_gb,
			               pings - prev_pings, echoes - prev_echoes, far - prev_far, cmd_rx, expected);
			sendto(sock, msg, len, 0, (struct sockaddr*)&peer, sizeof(peer));
			prev_pings = pings;
			prev_echoes = echoes;
			prev_far = far;
			if (cmd_counting) {   // the next window starts right after this one's newest packet
				cmd_first = cmd_newest + 1;
				cmd_rx = 0;
			}
		}
		if (have_remote && (tele_now || now - last_telemetry >= (unsigned)(brain_on ? BRAIN_TELEMETRY_MS : TELEMETRY_MS))) {
			last_telemetry = now;
			tele_now = false;
			int mm = distance_mm;
			double distance = mm < 0 ? -1 : mm / 10.0;
			int l = out_l, r = out_r;
			char msg[240];
			int cam_state = camera_on ? 1 : want_camera ? 2 : 0;
			int smm = sample_mm;
			int lock_state = !(brain_on ? brain_lock : remote_lock) ? 0 : lock.active() ? 2 : 1;
			int len = snprintf(msg, sizeof(msg), "ROBU3T %d %d %d %.0f %d %.1f %.1f %u %ld %ld %d %d %.0f %.0f %u %u %u %.1f %u %d %d %d %.0f",
			                   cur_dir,
			                   l, r, distance, cam_state, wheel_speed_now(LEFT_ENCODER_PIN),
			                   wheel_speed_now(RIGHT_ENCODER_PIN), ++tseq, encoder_edges(LEFT_ENCODER_PIN),
			                   encoder_edges(RIGHT_ENCODER_PIN), (stalled[0] ? 1 : 0) | (stalled[1] ? 2 : 0),
			                   brain_on ? 1 : 0, cam_pan, cam_tilt, std::min(now - head_still_since, 60000u), now,
			                   (unsigned)sonar_pings, smm < 0 ? -1.0 : smm / 10.0, (unsigned)sample_t, done_goal, done_why,
			                   lock_state, lock.active() ? lock.error_edges() : 0.0);
			sendto(sock, msg, len, 0, (struct sockaddr*)&peer, sizeof(peer));
		}
	}

	pi.set_power(0);
	pi.move_bot(10);
	stop_requested = true;
	sensor.join();
	system_reader.join();
	stop_camera();
	pi.cleanGPIO();
	close(sock);
	if (restore_power_save && system("iw dev wlan0 set power_save on") == 0)
		cout << "Wi-Fi power saving back on" << endl;
	cout << "RCBot3 stopped" << endl;
	return 0;
}
