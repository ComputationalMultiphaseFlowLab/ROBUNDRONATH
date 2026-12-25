// GetSpeed: wheel encoder test. Turn the wheels by hand (or drive) and watch each wheel's
// speed and encoder edge count; Ctrl-C stops it. Reads the encoder inputs only.
//
//   make GETSPEED && ./GetSpeed.exe
//
// Speed is get_speed()'s value (0 = fewer than 11 edges within 1 s); edges are counted by
// interrupts on LEFT_ENCODER_PIN (BCM 5) and RIGHT_ENCODER_PIN (BCM 6).
#include <iostream>
#include <cstdio>
#include <csignal>
#include <wiringPi.h>
#include "GPIOClass.h"
#include "GPIOFun.h"
#include "GOPIFun.h"
using namespace std;

static volatile bool stop_requested = false;
// GOPIFunDef.cpp expects every program to define sig_handler
void sig_handler(int) { stop_requested = true; }

int main(void)
{
	if (wiringPiSetupGpio() == -1) {
		cout << "trouble with wiringPi" << endl;
		return 1;
	}
	pinMode(LEFT_ENCODER_PIN, INPUT);
	pinMode(RIGHT_ENCODER_PIN, INPUT);
	signal(SIGINT, sig_handler);
	signal(SIGTERM, sig_handler);
	encoder_edges(LEFT_ENCODER_PIN);   // sets up the interrupts
	cout << "Wheel encoders: turn the wheels, Ctrl-C to stop" << endl;
	while (!stop_requested) {
		double left = get_speed(LEFT_ENCODER_PIN);   // each waits up to 1 s
		double right = get_speed(RIGHT_ENCODER_PIN);
		printf("left  speed %7.1f  edges %6ld   |   right speed %7.1f  edges %6ld\n", left,
		       encoder_edges(LEFT_ENCODER_PIN), right, encoder_edges(RIGHT_ENCODER_PIN));
		fflush(stdout);
	}
	return 0;
}
