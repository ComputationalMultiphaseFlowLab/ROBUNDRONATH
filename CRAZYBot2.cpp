// CRAZYBot (formerly AUTOBot2): ROBU drives about on its own and steers around obstacles.
//
// It drives forward, slowing down as obstacles get closer (GOPI::get_power). When
// something is closer than STOP_CM, or ROBU is stuck (the distance stops changing and the
// wheels are not turning), it stops, looks right and left with the ultrasonic sensor on
// its head, and turns toward the side with more room until the way ahead is clear. When
// stuck, it backs up first.
//
//   make CRAZYBOT && ./CRAZYBot.exe        Ctrl-C stops the motors and exits.
//
// Bugs fixed from AUTOBot2:
//  * Ctrl-C did nothing while ROBU was driving or turning: it was only checked after an
//    obstacle had been avoided. Now every loop and pause checks it.
//  * After stopping for an obstacle, the choice between "turn until clear" and "turn once"
//    used the previous distance reading instead of the current one, so ROBU often turned
//    once and drove on without checking the way was clear.
//  * The turn loop measured the wheel speed after stopping the motors, so the wheels always
//    read 0 and the stuck test was meaningless. It also had no way out (no Ctrl-C, no limit).
//  * One stray ultrasonic reading stopped ROBU, and a distance changing by less than 1 cm in
//    one 100 ms step counted as "stuck", which at low speed is normal driving. Readings are
//    now the median of three, and stuck needs STUCK_STEPS steps in a row.
//  * A disconnected sensor used to hang the program (get_distance waited for ever). Now
//    get_distance gives -1 and CRAZYBot stops and says so.

#include <iostream>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <cmath>
#include <algorithm>
#include <wiringPi.h>
#include "GPIOClass.h"
#include "GPIOFun.h"
#include "GOPIFun.h"
using namespace std;

static const int GOforward = 1, GOleft = 2, GOright = 3, GObackward = 4, halt = 10;
static const int LOOK_FORWARD = 90, LOOK_LEFT = 180, LOOK_RIGHT = 0;   // pan angles

static const double STOP_CM       = 20;      // stop and steer when an obstacle is closer
static const int    STEP_MS       = 100;     // driving loop period
static const double STILL_CM      = 1.0;     // distance change below this counts as not moving
static const int    STUCK_STEPS   = 5;       // ... for this many steps in a row (0.5 s): check the wheels
static const double STUCK_SPEED   = 20;      // wheel speed (GOPI units) below this = wheels not turning
static const int    TURN_POWER    = 450;
static const long   TURN_US       = 280000;  // one turning burst (AUTOBot2: 0.7 * 4.0 * 100000)
static const long   BACKUP_US     = 490000;  // back up when stuck (AUTOBot2: 4.9 * 100000)
static const long   ESCAPE_US     = 400000;  // back up when a turn changed nothing (AUTOBot2: 4.0 * 100000)
static const int    ESCAPE_POWER  = 500;
static const int    MAX_TURNS     = 12;      // then give up on this side: back up and look again
static const int    HALT_MS       = 300;     // let ROBU come to rest before measuring
static const int    SETTLE_MS     = 400;     // let the head settle after turning it
static const int    SENSOR_FAILS  = 5;       // readings in a row without an echo: stop

static volatile sig_atomic_t stop_requested = 0;
// GOPIFunDef.cpp expects every program to define sig_handler
void sig_handler(int) { stop_requested = 1; }

// Sleep, waking early on Ctrl-C. False if a stop was requested.
static bool pause_ms(int ms)
{
	for (int t = 0; t < ms && !stop_requested; t += 20) delay(ms - t < 20 ? ms - t : 20);
	return !stop_requested;
}

// Median of three readings, ignoring ones without an echo. -1 if none answered;
// 500 means nothing within about 5 m (GOPI::get_distance).
static double read_distance(GOPI &pi)
{
	double d[3];
	int n = 0;
	for (int i = 0; i < 3; i++) {
		double v = pi.get_distance();
		if (v >= 0) d[n++] = v;
		if (i < 2) delayMicroseconds(10000);   // let the last echo die away
	}
	if (n == 0) return -1;
	sort(d, d + n);
	return d[n / 2];
}

static bool wheels_stopped(GOPI &pi)
{
	// each call takes up to 1 s when its wheel is not turning
	double speed = 0.5 * (pi.left_wheel_speed() + pi.right_wheel_speed());
	cout << "wheel speed " << speed << endl;
	return speed < STUCK_SPEED;
}

// Look right and left, return the direction with more room (GOleft or GOright).
static int choose_side(GOPI &pi)
{
	pi.look(LOOK_RIGHT);
	pause_ms(SETTLE_MS);
	double right = read_distance(pi);
	pi.look(LOOK_LEFT);
	pause_ms(SETTLE_MS);
	double left = read_distance(pi);
	pi.look(LOOK_FORWARD);
	pause_ms(SETTLE_MS);
	cout << "room: right " << right << " cm, left " << left << " cm" << endl;
	return left >= right ? GOleft : GOright;   // no echo (-1) counts as no room
}

// Stop, pick a side, and turn in bursts until the way ahead is clear.
static void avoid(GOPI &pi, bool stuck)
{
	pi.move_bot(halt);
	if (!pause_ms(HALT_MS)) return;
	if (stuck) {
		cout << "I'm stuck :( backing up" << endl;
		pi.move_bot(GObackward, (long double)BACKUP_US, TURN_POWER);
		if (!pause_ms(HALT_MS)) return;
	}
	int direction = choose_side(pi);
	for (int turns = 0; turns < MAX_TURNS && !stop_requested; turns++) {
		double before = read_distance(pi);
		pi.move_bot(direction, (long double)TURN_US, TURN_POWER);
		if (!pause_ms(HALT_MS)) return;
		double after = read_distance(pi);
		cout << "after turning: " << after << " cm ahead" << endl;
		if (after >= STOP_CM) return;                          // clear
		if (before >= 0 && after >= 0 && fabs(after - before) < STILL_CM) {
			cout << "the turn changed nothing: backing up" << endl;   // wedged against something
			pi.move_bot(GObackward, (long double)ESCAPE_US, ESCAPE_POWER);
			if (!pause_ms(HALT_MS)) return;
		}
	}
	if (stop_requested) return;
	cout << "still blocked after " << MAX_TURNS << " turns: backing up to look again" << endl;
	pi.move_bot(GObackward, (long double)BACKUP_US, TURN_POWER);
}

int main(void)
{
	if (wiringPiSetupGpio() == -1) {
		cout << "trouble with wiringPi" << endl;
		return 1;
	}
	cout << "Initialize Pi" << endl;
	GOPI pi;

	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = sig_handler;
	sigemptyset(&sa.sa_mask);
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);

	pi.look(LOOK_FORWARD);
	pause_ms(SETTLE_MS);

	bool driving = false;
	double last = -1;
	int still_steps = 0, sensor_fails = 0;
	while (!stop_requested) {
		double distance = read_distance(pi);
		if (distance < 0) {
			pi.move_bot(halt);
			driving = false;
			if (++sensor_fails >= SENSOR_FAILS) {
				cout << "The ultrasonic sensor is not answering: stopping" << endl;
				break;
			}
			pause_ms(STEP_MS);
			continue;
		}
		sensor_fails = 0;

		bool stuck = false;
		if (driving && last >= 0 && fabs(distance - last) < STILL_CM) {
			if (++still_steps >= STUCK_STEPS) {
				still_steps = 0;
				stuck = wheels_stopped(pi);
			}
		} else {
			still_steps = 0;
		}
		last = distance;

		if (distance < STOP_CM || stuck) {
			cout << "obstacle " << distance << " cm away" << endl;
			avoid(pi, stuck);
			driving = false;
			last = -1;
			still_steps = 0;
			continue;
		}

		int power = pi.get_power(distance);   // slower as obstacles get closer
		if (!driving) {
			pi.move_bot(GOforward, power);
			driving = true;
		} else {
			pi.set_power(power);
		}
		cout << "obstacle " << distance << " cm away" << endl;
		pause_ms(STEP_MS);
	}

	pi.move_bot(halt);
	pi.set_power(0);
	pi.look(LOOK_FORWARD);
	pi.cleanGPIO();
	cout << "Exiting....." << endl;
	return 0;
}
