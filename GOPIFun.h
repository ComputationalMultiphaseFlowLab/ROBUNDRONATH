#ifndef GOPI_FUN_H
#define GOPI_FUN_H

#include <iostream>
#include "GPIOClass.h"
#include <Python.h>
using namespace std;

// Wheel encoder inputs (BCM; checked on the robot by turning each wheel by hand)
const int LEFT_ENCODER_PIN = 5, RIGHT_ENCODER_PIN = 6;

// Manual wheel balance: each step gives one wheel WHEEL_BALANCE_POINTS more PWM than the other
// (out of 1024), up to WHEEL_BALANCE_MAX steps (40 x 5 = 200 PWM).
const int WHEEL_BALANCE_POINTS = 5;
const int WHEEL_BALANCE_MAX = 40;
// Obstacle avoidance (RCBot3's ROBU3B steps) still steers in steps of 5% (compounding), up to
// WHEEL_BALANCE_PCT_MAX steps: its steering and trim were tuned that way (avoider.h).
const double WHEEL_BALANCE_STEP = 1.05;
const int WHEEL_BALANCE_PCT_MAX = 20;
static const int WHEEL_MAX_SPEED = 500;   // the most power RCBot2/RCBot3 drive at (2026-12-26: above about
                                          // 520 the right wheel gets no faster, so ROBU only turns)

/* Bot movement functions
 */

// Camera pan/tilt servos on the Adafruit PCA9685 board (I2C address 0x40), written
// directly over I2C: channel 14 pan (600-2500 us), channel 15 tilt (750-2250 us), with
// Adafruit ServoKit's angle math, so angles mean exactly what they meant through
// servo.py. A write takes about 1 ms (I2C at 100 kHz) instead of about 10 ms through
// servo.py, and no Python interpreter is needed.
class CameraHead
{
public:
	bool open();                          // false: no I2C access (servo.py is used instead)
	bool ok() const { return fd >= 0; }
	void set(double pan, double tilt);    // jump straight there
	void move(double pan, double tilt);   // like servo.py's moveservo: large jumps glide
private:
	int fd = -1;
	double frequency = 50;
	bool have_pos = false;
	double pos_pan = 90, pos_tilt = 90;
	int last_off[2] = {-1, -1};
	int read_reg(unsigned char reg);
	bool write_reg(unsigned char reg, unsigned char val);
	void write_angle(int channel, double angle);
};

class GOPI
{
private:
	GPIOClass* gpio12 = new GPIOClass("12");
	GPIOClass* gpio16 = new GPIOClass("16");
	GPIOClass* gpio19 = new GPIOClass("19");
	GPIOClass* gpio26 = new GPIOClass("26");
	//variables for ultrasound sensor
	int echo = 24;
	int trig = 23;
	//variables for the speed encoder
	const int lsp = LEFT_ENCODER_PIN;    // left speed port
	const int rsp = RIGHT_ENCODER_PIN;   // right speed port
	//variables for servo control
	CameraHead head;          // direct I2C (normal case)
        PyObject* myModuleString = NULL;
        PyObject* myModule = NULL;
	PyObject* myFunction = NULL;  // servo.py, only if direct I2C is not available
	void init_python();
	// direction pins: write each pin once, the ones turning off first
	void set_pins(int p12, int p16, int p19, int p26);
	void drive_pins(int direction);   // 1-4 drive (prints the direction), anything else: all off

public:
	// Wheel balance: 0 = same power to both wheels (default).
	// +n: the left wheel gets n x WHEEL_BALANCE_POINTS more PWM than the right; -n: the right more.
	// With balance_percent (obstacle avoidance's steps): +n gives the left WHEEL_BALANCE_STEP^n x the right.
	int wheel_balance = 0;
	bool balance_percent = false;
	void wheel_pwm(int power, int &left, int &right);   // the two PWM values for a power
	void set_power(int power);                          // write both PWM pins
	void set_wheels(int left, int right);               // write each wheel's PWM (no balance applied)
	GOPI();
	void cleanGPIO();
	void move_bot(int direction);
	void move_bot(int direction,int power);
	void move_bot(int direction,int power,double distacne);
	void move_bot(int direction,long double halt_time,int power);
	double get_distance();
	double left_wheel_speed();
	double right_wheel_speed();
	int get_power(double distance);
	void look(int direction);
	void look(int x_direction,int y_direction);
};
 void move_bot(int direction,GPIOClass* gpio1,GPIOClass* gpio2,GPIOClass* gpio3,GPIOClass* gpio4);
 void move_bot(int direction,long double halt_time,int power,GPIOClass* gpio1,GPIOClass* gpio2,GPIOClass* gpio3,GPIOClass* gpio4);
 void move_bot(int direction,int power,GPIOClass* gpio1,GPIOClass* gpio2,GPIOClass* gpio3,GPIOClass* gpio4);
 void move_bot(int direction,int power,double distacne, GPIOClass* gpio1,GPIOClass* gpio2,GPIOClass* gpio3,GPIOClass* gpio4);
 void move_bot_to_get_ball(int direction,int power,GPIOClass* gpio1,GPIOClass* gpio2,GPIOClass* gpio3,GPIOClass* gpio4);
 void look(void);
 void look(int direction,PyObject* myFunction);
 void look(int x_direction,int y_direction,PyObject* myFunction);
 //void move_bot(int direction,long double halt_time,int power,GPIOClass* gpio12,GPIOClass* gpio16,GPIOClass* gpio19,GPIOClass* gpio26)
 double get_distance(int trig,int echo);
 int get_power(double distance);
 double get_speed(int port);     // a wheel's speed (port: LEFT_ENCODER_PIN or RIGHT_ENCODER_PIN)
 double wheel_speed_now(int port); // the same without waiting (from the last edges' times)
 long encoder_edges(int port);    // encoder edges counted since the first use (-1: not an encoder pin)
 int correct_direction(int power);
 
#endif
