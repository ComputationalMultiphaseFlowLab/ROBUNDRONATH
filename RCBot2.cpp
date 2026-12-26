#include <iostream>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <unistd.h>
#include <termios.h>
#include <wiringPi.h>
#include <softPwm.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <cstring>
#include <cmath>
#include <sys/select.h>
#include <sys/wait.h>
#include <sys/prctl.h>
#include <fcntl.h>
#include <limits.h>
#include <string>
#include "GPIOClass.h"
#include "GPIOFun.h"
#include "GOPIFun.h"
using namespace std;

void sig_handler(int sig);
bool ctrl_c_pressed = false;

// Remote control over TCP.
// "RCBot2.exe <port>" waits for a TCP client (for example nc 192.168.1.9 <port>) to
// connect on <port> and puts the connection on stdin, so its keys go through the same
// getinput code as the keyboard. With no port, RCBot2 reads the keyboard as before.
// For proper hold-to-drive from another computer, use RCBot3 with rc_remote3.
int listen_fd = -1;

int open_listener(int port)
{
	int fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) { perror("socket"); return -1; }
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = INADDR_ANY;
	addr.sin_port = htons(port);
	if (::bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 1) < 0) {
		perror("bind/listen");
		close(fd);
		return -1;
	}
	return fd;
}

// Wait for a remote and make its connection our stdin. False on Ctrl-C or error.
bool accept_remote()
{
	cout << "Waiting for a remote control connection ..." << endl;
	struct sockaddr_in peer;
	socklen_t len = sizeof(peer);
	int fd = accept(listen_fd, (struct sockaddr *)&peer, &len);
	if (fd < 0) return false;
	dup2(fd, STDIN_FILENO);
	close(fd);
	clearerr(stdin);
	cout << "Remote connected from " << inet_ntoa(peer.sin_addr) << endl;
	return true;
}

// Burst mode "hold to drive".
// A terminal never reports key releases, only the characters a held key repeats.
// So the repeats are used as a heartbeat: a single key press gives one burst of
// tap_us, and while the same key keeps repeating the motors stay on, stopping
// HOLD_GAP_US after the last repeat. Repeats are read as they arrive, so they no
// longer queue up and keep ROBU moving after the key is released.
const long HOLD_GAP_US = 150000;   // longer than the key-repeat interval (about 30-90 ms)
const int TIMEOUT_KEY = -2;

int key_direction(int c)
{
	switch (c) {
	case 'w': return 1;   // forward
	case 'a': return 2;   // left
	case 'd': return 3;   // right
	case 's': return 4;   // backward
	}
	return 0;
}

// Next key from stdin within timeout_us; TIMEOUT_KEY if none, EOF at end of input.
int wait_key(long timeout_us)
{
	if (timeout_us < 0) timeout_us = 0;
	fd_set fds;
	FD_ZERO(&fds);
	FD_SET(STDIN_FILENO, &fds);
	struct timeval tv;
	tv.tv_sec = timeout_us / 1000000;
	tv.tv_usec = timeout_us % 1000000;
	if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) <= 0) return TIMEOUT_KEY;
	return getchar();
}

// Drive in `direction` for one burst, and for as long as movement keys keep arriving.
// A key that is not a movement key ends the drive and is left for the main loop.
void drive_burst(GOPI &pi, int direction, int power, long tap_us)
{
	static unsigned int last_end = 0;
	static int last_direction = 0;

	// a repeat of the key that just finished a burst: the key is being held
	bool held = (direction == last_direction) && (micros() - last_end < (unsigned)HOLD_GAP_US);
	unsigned int deadline = micros() + (held ? HOLD_GAP_US : tap_us);

	// keep the terminal unbuffered while waiting for repeats (harmless on a socket)
	struct termios old_tio, new_tio;
	bool tty = (tcgetattr(STDIN_FILENO, &old_tio) == 0);
	if (tty) {
		new_tio = old_tio;
		new_tio.c_lflag &= (~ICANON & ~ECHO);
		tcsetattr(STDIN_FILENO, TCSANOW, &new_tio);
	}

	pi.set_power(power);   // applies the wheel balance
	pi.move_bot(direction);
	int current = direction;
	for (;;) {
		long left = (long)(deadline - micros());
		if (left <= 0) break;
		int c = wait_key(left);
		if (c == TIMEOUT_KEY) continue;          // loop ends at the deadline
		if (c == EOF) break;                     // main loop handles the disconnect
		int d = key_direction(c);
		if (d == 0) {                            // another command: stop, hand it back
			ungetc(c, stdin);
			break;
		}
		if (d != current) {
			pi.move_bot(d);
			current = d;
		}
		unsigned int extend = micros() + HOLD_GAP_US;
		if ((int)(extend - deadline) > 0) deadline = extend;
	}
	pi.move_bot(10);   // stop
	if (tty) tcsetattr(STDIN_FILENO, TCSANOW, &old_tio);
	last_end = micros();
	last_direction = current;
}

// Camera keys: move pan/tilt for one key code. False if it is not a camera key.
const int CAMERA_STEP_DEG = 5;   // per tap; holding a key pans continuously (camera_keys)
bool apply_camera_key(int code, int &pan, int &tilt)
{
	switch (code) {
	case 6:  tilt -= CAMERA_STEP_DEG; break;   // i up
	case 8:  tilt += CAMERA_STEP_DEG; break;   // k down
	case 7:  pan  += CAMERA_STEP_DEG; break;   // j left (larger pan = ROBU's left)
	case 9:  pan  -= CAMERA_STEP_DEG; break;   // l right
	case 12: pan = 90; tilt = 90; break;       // m centre
	default: return false;
	}
	pan  = pan  < 0 ? 0 : pan  > 180 ? 180 : pan;
	tilt = tilt < 0 ? 0 : tilt > 180 ? 180 : tilt;
	return true;
}

int camera_code(int c)
{
	switch (c) {
	case 'i': return 6;
	case 'j': return 7;
	case 'k': return 8;
	case 'l': return 9;
	case 'm': return 12;
	}
	return 0;
}

// Camera hold-to-pan. A tap moves CAMERA_STEP_DEG. Once the key starts repeating, the
// camera pans continuously at CAMERA_DEG_PER_S in small steps, and stops HOLD_GAP_US
// after the repeats stop. Other keys end it and are left for the main loop.
const double CAMERA_DEG_PER_S = 150;
const long CAMERA_TICK_US = 15000;            // update period while panning
const long CAMERA_FIRST_REPEAT_US = 600000;   // wait this long for the key to start repeating

void camera_keys(GOPI &pi, int code, int &pan, int &tilt)
{
	apply_camera_key(code, pan, tilt);       // the tap
	pi.look(pan, tilt);
	if (code == 12) return;                  // centre: nothing to hold

	struct termios old_tio, new_tio;
	bool tty = (tcgetattr(STDIN_FILENO, &old_tio) == 0);
	if (tty) {
		new_tio = old_tio;
		new_tio.c_lflag &= (~ICANON & ~ECHO);
		tcsetattr(STDIN_FILENO, TCSANOW, &new_tio);
	}
	double fpan = pan, ftilt = tilt;
	int current = code;
	bool holding = false;
	unsigned int last = micros();
	unsigned int deadline = last + CAMERA_FIRST_REPEAT_US;
	for (;;) {
		long left = (long)(deadline - micros());
		if (left <= 0) break;
		int c = wait_key(holding && left > CAMERA_TICK_US ? CAMERA_TICK_US : left);
		unsigned int now = micros();
		if (holding) {                       // pan by however long it has been
			double d = CAMERA_DEG_PER_S * (now - last) / 1e6;
			if (current == 6) ftilt -= d;
			if (current == 8) ftilt += d;
			if (current == 7) fpan  += d;
			if (current == 9) fpan  -= d;
			fpan  = fpan  < 0 ? 0 : fpan  > 180 ? 180 : fpan;
			ftilt = ftilt < 0 ? 0 : ftilt > 180 ? 180 : ftilt;
			int np = (int)(fpan + 0.5), nt = (int)(ftilt + 0.5);
			if (np != pan || nt != tilt) {
				pan = np;
				tilt = nt;
				pi.look(pan, tilt);
			}
		}
		last = now;
		if (c == TIMEOUT_KEY) continue;
		if (c == EOF) break;                 // the main loop sees the end of input
		int k = camera_code(c);
		if (k == 0 || k == 12) {             // not a camera key, or centre: hand it back
			ungetc(c, stdin);
			break;
		}
		if (!holding && k != current) {      // a tap on another camera key
			current = k;
			apply_camera_key(k, pan, tilt);
			fpan = pan;
			ftilt = tilt;
			pi.look(pan, tilt);
			deadline = now + CAMERA_FIRST_REPEAT_US;
			continue;
		}
		current = k;                         // repeating: keep panning
		holding = true;
		deadline = now + HOLD_GAP_US;
	}
	if (tty) tcsetattr(STDIN_FILENO, TCSANOW, &old_tio);
}

// Manual wheel balance: left arrow gives the left wheel 1.1x more power than the
// right (again on each press), right arrow the other way. q resets it to equal.
// Esc quits RCBot2.
const int LEFT_ARROW = 13, RIGHT_ARROW = 14, MAX_BALANCE = WHEEL_BALANCE_MAX;
// Up/down arrows change the speed in steps of SPEED_STEP between SPEED_MIN and SPEED_MAX.
const int UP_ARROW = 15, DOWN_ARROW = 16;
const int RESET_KEY = 10, ESC_KEY = 17;   // q, Esc
// Camera keys work directly (no camera mode): i up, k down, j left, l right, m centre.
const int CAMERA_KEY = 11;   // c: used to enter camera mode
const int SPEED_STEP = 25, SPEED_MIN = 300, SPEED_MAX = WHEEL_MAX_SPEED;   // 500 (GOPIFun.h)

void print_balance(GOPI &pi, int power)
{
	int left, right;
	pi.wheel_pwm(power, left, right);
	int n = pi.wheel_balance < 0 ? -pi.wheel_balance : pi.wheel_balance;
	if (n == 0)
		printf("Wheel balance: equal (PWM left %d, right %d)\n", left, right);
	else
		printf("Wheel balance: %s wheel +%d PWM (PWM left %d, right %d)\n",
		       pi.wheel_balance > 0 ? "left" : "right", n * WHEEL_BALANCE_POINTS, left, right);
	fflush(stdout);
}

// Camera feed: client.exe (next to RCBot2.exe) streams ROBU's camera to the Mac,
// where server.exe shows it with object detection. RCBot2 starts it if the user
// answers y at start-up and stops it on exit.
pid_t camera_pid = -1;

void start_camera()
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
		prctl(PR_SET_PDEATHSIG, SIGTERM);   // stop streaming if RCBot2 dies
		setpgid(0, 0);                      // Ctrl-C in RCBot2's terminal does not stop it
		if (listen_fd >= 0) close(listen_fd);
		int in = open("/dev/null", O_RDONLY);   // never read RCBot2's keys (or its remote socket)
		int log = open("/tmp/robu_camera.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (in >= 0) dup2(in, STDIN_FILENO);
		if (log >= 0) { dup2(log, STDOUT_FILENO); dup2(log, STDERR_FILENO); }
		execl(client.c_str(), "client.exe", (char *)NULL);
		_exit(127);
	}
	if (pid < 0) {
		perror("Camera: fork");
		return;
	}
	camera_pid = pid;
	cout << "Camera on: streaming to the Mac; run server.exe there to see it with object detection."
	     << endl << "(camera log: /tmp/robu_camera.log)" << endl;
}

void stop_camera()
{
	if (camera_pid <= 0) return;
	kill(camera_pid, SIGTERM);
	waitpid(camera_pid, NULL, 0);
	camera_pid = -1;
	cout << "Camera off" << endl;
}

int main (int argc, char** argv)
{
	// no stdio buffering on stdin: wait_key() checks the descriptor directly
	setvbuf(stdin, NULL, _IONBF, 0);

//Start and check wiringPi
   	if (wiringPiSetupGpio() == -1){
		std::cout<<"trouble with wiringPi"<<endl;
		exit (1) ;
	}

//initiate viriables for direction control	
	const int continuous_control  = 1;
	const int burst_control       = 2;
	const long int second         = 100000;
	getinput input;//gets direction and power
	GOPI pi;	
//initiate variables and GPIO for PWM speed control
	int direction;
	int control_mode;
	int power;
	string inputstate;
	double distance;
	long double halt_time;

	power = SPEED_MAX;	
	halt_time = 0.3;
	
	struct sigaction sig_struct;
	sig_struct.sa_handler = sig_handler;
	sig_struct.sa_flags = 0;
	sigemptyset(&sig_struct.sa_mask);

	if (sigaction(SIGINT, &sig_struct, NULL) == -1) {
		cout << "Problem with sigaction" << endl;
		exit(1);
	}

	if (argc > 1) {
		int port = atoi(argv[1]);
		listen_fd = open_listener(port);
		if (listen_fd < 0) {
			pi.cleanGPIO();
			exit(1);
		}
		cout << "Remote control on TCP port " << port << endl;
		if (!accept_remote()) {
			pi.cleanGPIO();
			exit(1);
		}
	}

	//SetGPIOpwm(gpio5,gpio6);
	
	int pan = 90, tilt = 90;   // camera, degrees: larger pan = ROBU's left, larger tilt = down
	pi.look(pan, tilt);

	std::string camera_answer;
	std::cout<<"Camera on? (y/n)"<<endl;
	std::cin>>camera_answer;
	if (!camera_answer.empty() && (camera_answer[0] == 'y' || camera_answer[0] == 'Y'))
		start_camera();

	direction = 0;
	std::cout<<"Keys: w a s d drive, up/down speed +/-25, left/right wheel balance,\n"
	         <<"      q reset wheel balance, e then 1-6 speed gear,\n"
	         <<"      i k j l camera up/down/left/right, m centre camera, Esc quit\n"<<endl;
	std::cout<<"Enter 1 for continuous control\n"<<"Enter 2 for burst control\n"<<endl;
	std::cin>>control_mode;
	// control_mode = 2;
	if(control_mode == continuous_control){
		std::cout<<"Enter speed (up to "<<SPEED_MAX<<"):\n"<<endl;
		std::cin>>power;
		if (power > SPEED_MAX) { power = SPEED_MAX; cout << "Speed=" << power << " (the most)" << endl; }
	}
	if(control_mode == burst_control){
		//std::cout<<"Enter halt time in seconds:\n"<<endl;
		//std::cin>>halt_time;
		halt_time = 0.3;
		//std::cout<<"Enter speed:\n"<<endl;
		//std::cin>>power;
		power = 460;
	}
    while(1)
    {
		
		direction=input.direction();
		
		if(direction == 5 ){
			power = input.power();
			if (power > SPEED_MAX) power = SPEED_MAX;
			direction=input.direction();
		}

		// Remote mode: end of input means the remote disconnected (or Ctrl-C here).
		if (listen_fd >= 0 && direction == 0 && (feof(stdin) || ferror(stdin))) {
			pi.move_bot(10, halt_time*second, power);  // make sure the motors are off
			cout << "Remote disconnected" << endl;
			if (ctrl_c_pressed || !accept_remote()) {
				pi.cleanGPIO();
				break;
			}
			continue;
		}

		// speed keys: change the speed, keep whatever the motors are doing
		if (direction == UP_ARROW || direction == DOWN_ARROW) {
			power += (direction == UP_ARROW) ? SPEED_STEP : -SPEED_STEP;
			if (power < SPEED_MIN) power = SPEED_MIN;
			if (power > SPEED_MAX) power = SPEED_MAX;
			cout << "Speed=" << power << endl;
			print_balance(pi, power);
			if (control_mode == continuous_control) pi.set_power(power);  // takes effect while driving
			continue;
		}

		// camera keys: move the camera, keep whatever the motors are doing
		if (direction == 6 || direction == 7 || direction == 8 || direction == 9 ||
		    direction == 12) {   // i j k l m
			camera_keys(pi, direction, pan, tilt);
			continue;
		}
		if (direction == CAMERA_KEY) {
			cout << "No camera mode any more: i k j l move the camera directly, m centres it" << endl;
			continue;
		}

		// wheel balance keys: change the balance, keep whatever the motors are doing
		bool balance_key = (direction == LEFT_ARROW || direction == RIGHT_ARROW ||
		                    direction == RESET_KEY);
		if (balance_key) {
			if (direction == LEFT_ARROW && pi.wheel_balance < MAX_BALANCE) pi.wheel_balance++;
			else if (direction == RIGHT_ARROW && pi.wheel_balance > -MAX_BALANCE) pi.wheel_balance--;
			else if (direction == RESET_KEY) {
				pi.wheel_balance = 0;
				cout << "Wheel balance reset" << endl;
			}
			print_balance(pi, power);
			if (control_mode == continuous_control) pi.set_power(power);  // takes effect while driving
			continue;
		}

		if (direction == ESC_KEY) direction = 10;   // Esc: stop the motors and quit

        if(control_mode == burst_control){
			if (direction >= 1 && direction <= 4)   // w a d s
				drive_burst(pi, direction, power, (long)(halt_time*second));
			else
				pi.move_bot(direction,halt_time*second,power);
		}
		if(control_mode == continuous_control){
			distance =pi.get_distance();	
			std::cout<<"obstacle"<<distance<<"cm away!!"<<endl;
			pi.move_bot(direction,power);
		}
		
				
		
		
		if(direction !=10){
			continue;
		}
        

         if(ctrl_c_pressed || direction == 10){
			pi.cleanGPIO();
     		break;
        }

    }
    stop_camera();
    cout << "Exiting....." << endl;
    return 0;
}

void sig_handler(int sig){
    write(0,"nCtrl^C pressed in sig handlern",32);
    ctrl_c_pressed = true;
 }

