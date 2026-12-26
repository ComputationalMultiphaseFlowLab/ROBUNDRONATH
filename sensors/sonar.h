// sonar.h: ROBU's ultrasonic distance sensor (HC-SR04: trigger BCM 23, echo BCM 24).
//
// A 10 us pulse on the trigger pin sends a ping; the echo pin then stays high for the sound's
// round trip. Both waits have a time limit, so a missing echo can never hang the caller.
// Used by RCBot3 (its sensor thread: obstacle avoidance, stall checks, telemetry) and
// straight_cal (room ahead before and during its runs). Needs wiringPiSetupGpio() first.

#ifndef SONAR_H
#define SONAR_H

#include <wiringPi.h>

static const int SONAR_TRIG = 23, SONAR_ECHO = 24;   // BCM pins
static const double SONAR_NO_ECHO = -1;   // no reading: no echo pulse started (sensor fault,
                                          // wiring), or a reading under SONAR_MIN_CM
static const double SONAR_FAR = -2;       // nothing within range: the echo pulse ran past the time
                                          // limit (the HC-SR04 holds it high ~38 ms then; ~5 m)
static const double SONAR_MIN_CM = 2;     // the sensor's least range. Below it is not a reading: it
                                          // reads 0 cm when the battery sags (test 2026-12-25), and
                                          // taken for an obstacle that made ROBU back up
static const unsigned SONAR_TIMEOUT_US = 30000;

// the pins' modes: once, after wiringPiSetupGpio()
inline void sonar_setup()
{
	pinMode(SONAR_TRIG, OUTPUT);
	pinMode(SONAR_ECHO, INPUT);
	digitalWrite(SONAR_TRIG, 0);
}

// One ping: the distance in cm, or SONAR_NO_ECHO / SONAR_FAR. Takes up to about 60 ms; leave
// about 40 ms before the next ping so the last one's echoes have died away.
inline double sonar_read_cm()
{
	digitalWrite(SONAR_TRIG, 0);
	delayMicroseconds(2);
	digitalWrite(SONAR_TRIG, 1);
	delayMicroseconds(10);
	digitalWrite(SONAR_TRIG, 0);
	unsigned int t0 = micros();
	while (digitalRead(SONAR_ECHO) == 0)
		if (micros() - t0 > SONAR_TIMEOUT_US) return SONAR_NO_ECHO;
	unsigned int start = micros();
	while (digitalRead(SONAR_ECHO) == 1)
		if (micros() - start > SONAR_TIMEOUT_US) return SONAR_FAR;
	double cm = (micros() - start) * 0.01715;   // 343 m/s, there and back
	return cm < SONAR_MIN_CM ? SONAR_NO_ECHO : cm;
}

#endif
