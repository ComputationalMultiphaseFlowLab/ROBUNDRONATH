#include <iostream>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <unistd.h>
#include <termios.h>
#include <cmath>
#include "GPIOClass.h"
#include "GPIOFun.h"
#include "GOPIFun.h"
#include <wiringPi.h>
#include <softPwm.h>
#include <Python.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <atomic>
#include <mutex>

using namespace std;

GOPI::GOPI()
{
	cout << " GPIO pins exported" << endl;
	gpio12->export_gpio();
	gpio16->export_gpio();
	gpio19->export_gpio();
	gpio26->export_gpio();
	cout << " Set GPIO pin directions" << endl;
	gpio12->setdir_gpio("out");
	gpio16->setdir_gpio("out");
	gpio19->setdir_gpio("out");
	gpio26->setdir_gpio("out");
	cout << " Set pin mode for PWM speed control" << endl;
	pinMode(13, PWM_OUTPUT);
	pinMode(18, PWM_OUTPUT);
	cout << "Set pin mode for ultrasound sensor" << endl;
	pinMode(trig, OUTPUT);
	pinMode(echo, INPUT);
	cout << "Set pin mode for speed measurement" << endl;
	pinMode(lsp, INPUT);
	pinMode(rsp, INPUT);
	if (head.open()) {
		cout << "Camera servos: direct I2C" << endl;
	} else {
		cout << "Camera servos: no direct I2C access, using servo.py (slower)" << endl;
		init_python();
	}
}
void GOPI::init_python()
{
	cout << "Set-up python env. for servo control" << endl;
        Py_Initialize();
        PyRun_SimpleString("import sys");
        PyRun_SimpleString("sys.path.append(\"/root/AutoBot18\")");
        myModuleString = PyUnicode_FromString("servo");
        myModule = PyImport_Import(myModuleString);
	if (myModule)
		myFunction = PyObject_GetAttrString(myModule,(char*)"moveservo");
	if (!myFunction) {
		PyErr_Print();
		cout << "servo.py not found: the camera servos will not move" << endl;
	}
}

// ---- camera servos over I2C ----
static const int PCA_ADDR = 0x40, PCA_MODE1 = 0x00, PCA_PRESCALE = 0xFE;
static const int PCA_PRESCALE_50HZ = 122;   // int(25 MHz / 4096 / 50 Hz + 0.5), as Adafruit sets it
static const int PAN_CH = 14, TILT_CH = 15;

int CameraHead::read_reg(unsigned char reg)
{
	unsigned char v;
	if (write(fd, &reg, 1) != 1 || read(fd, &v, 1) != 1) return -1;
	return v;
}
bool CameraHead::write_reg(unsigned char reg, unsigned char val)
{
	unsigned char msg[2] = {reg, val};
	return write(fd, msg, 2) == 2;
}
bool CameraHead::open()
{
	fd = ::open("/dev/i2c-1", O_RDWR);
	if (fd < 0) return false;
	int mode1 = -1, prescale = -1;
	if (ioctl(fd, I2C_SLAVE, PCA_ADDR) >= 0) {
		mode1 = read_reg(PCA_MODE1);
		prescale = read_reg(PCA_PRESCALE);
	}
	if (mode1 < 0 || prescale < 0) {      // no PCA9685 on the bus
		close(fd);
		fd = -1;
		return false;
	}
	// Not set up yet (after power-up it sleeps): the same sequence as ServoKit(channels=16),
	// that is PCA9685.reset() then frequency = 50.
	if ((mode1 & 0x10) || !(mode1 & 0x20) || prescale != PCA_PRESCALE_50HZ) {
		write_reg(PCA_MODE1, 0x00);
		int old = read_reg(PCA_MODE1);
		if (old < 0) old = 0;
		write_reg(PCA_MODE1, (old & 0x7F) | 0x10);   // sleep, to change the prescaler
		write_reg(PCA_PRESCALE, PCA_PRESCALE_50HZ);
		write_reg(PCA_MODE1, old);
		usleep(5000);
		write_reg(PCA_MODE1, old | 0xA1);            // restart, auto-increment, all-call
		prescale = read_reg(PCA_PRESCALE);
		if (prescale < 3) prescale = PCA_PRESCALE_50HZ;
	}
	frequency = 25000000.0 / 4096 / prescale;    // as adafruit_pca9685 computes it
	// pulses start at count 0 (as Adafruit writes them): then only the OFF count changes
	for (int ch = PAN_CH; ch <= TILT_CH; ch++) {
		unsigned char msg[3] = {(unsigned char)(0x06 + 4 * ch), 0, 0};
		if (write(fd, msg, 3) != 3) { close(fd); fd = -1; return false; }
	}
	return true;
}
void CameraHead::write_angle(int channel, double angle)
{
	if (angle < 0) angle = 0;
	if (angle > 180) angle = 180;
	int min_us = channel == PAN_CH ? 600 : 750, max_us = channel == PAN_CH ? 2500 : 2250;
	int min_duty = (int)(min_us * frequency / 1e6 * 0xffff);          // adafruit_motor.servo
	int duty_range = (int)(max_us * frequency / 1e6 * 0xffff - min_duty);
	int duty = min_duty + (int)(angle / 180.0 * duty_range);
	int off = (duty + 1) >> 4;                                         // 16 -> 12 bit, as adafruit_pca9685
	int &last = last_off[channel - PAN_CH];
	if (off == last) return;                                           // no change: no I2C write
	unsigned char msg[3] = {(unsigned char)(0x08 + 4 * channel),       // OFF_L, OFF_H
	                        (unsigned char)(off & 0xff), (unsigned char)(off >> 8)};
	if (write(fd, msg, 3) == 3) last = off;
}
void CameraHead::set(double pan, double tilt)
{
	if (fd < 0) return;
	write_angle(PAN_CH, pan);
	write_angle(TILT_CH, tilt);
	pos_pan = pan;
	pos_tilt = tilt;
	have_pos = true;
}
void CameraHead::move(double pan, double tilt)
{
	if (fd < 0) return;
	// servo.py: changes of up to 4 degrees at once, larger ones glide at 400 deg/s in 10 ms steps
	const double MAX_DEG_PER_S = 400.0, TICK_S = 0.01;
	if (!have_pos) {
		set(pan, tilt);
		return;
	}
	double px = pos_pan, py = pos_tilt;
	int steps = (int)ceil(fmax(fabs(pan - px), fabs(tilt - py)) / (MAX_DEG_PER_S * TICK_S));
	for (int i = 1; i < steps; i++) {
		set(px + (pan - px) * i / steps, py + (tilt - py) * i / steps);
		usleep((useconds_t)(TICK_S * 1e6));
	}
	set(pan, tilt);
}

// ---- direction pins ----
void GOPI::set_pins(int p12, int p16, int p19, int p26)
{
	// pins turning off first, so a wheel never has both of its pins on together
	if (!p12) gpio12->setval_gpio(0);
	if (!p16) gpio16->setval_gpio(0);
	if (!p19) gpio19->setval_gpio(0);
	if (!p26) gpio26->setval_gpio(0);
	if (p12) gpio12->setval_gpio(1);
	if (p16) gpio16->setval_gpio(1);
	if (p19) gpio19->setval_gpio(1);
	if (p26) gpio26->setval_gpio(1);
}
void GOPI::drive_pins(int direction)
{
	switch (direction) {
	case 1: cout << "FORWARD"  << endl; set_pins(0, 0, 1, 1); break;
	case 2: cout << "LEFT"     << endl; set_pins(0, 1, 0, 1); break;
	case 3: cout << "RIGHT"    << endl; set_pins(1, 0, 1, 0); break;
	case 4: cout << "BACKWARD" << endl; set_pins(1, 1, 0, 0); break;
	default: set_pins(0, 0, 0, 0); break;   // halt (10) and anything else
	}
}
void GOPI::wheel_pwm(int power, int &left, int &right)
{
	int n = wheel_balance < 0 ? -wheel_balance : wheel_balance;
	double strong, weak;
	if (power <= 0) {
		strong = weak = 0;        // stopped: no power to either wheel, whatever the balance
	} else if (balance_percent) {
		double ratio = pow(WHEEL_BALANCE_STEP, n);
		strong = power * ratio;
		weak = power;
		if (strong > 1024) {      // keep the ratio when the stronger wheel hits full power
			strong = 1024;
			weak = 1024 / ratio;
		}
	} else {
		int diff = n * WHEEL_BALANCE_POINTS;
		strong = power + diff;
		weak = power;
		if (strong > 1024) {      // keep the difference when the stronger wheel hits full power
			strong = 1024;
			weak = 1024 - diff > 0 ? 1024 - diff : 0;
		}
	}
	int s = (int)(strong + 0.5), w = (int)(weak + 0.5);
	left  = wheel_balance >= 0 ? s : w;
	right = wheel_balance >= 0 ? w : s;
}
void GOPI::set_power(int power)
{
	int left, right;
	wheel_pwm(power, left, right);
	pwmWrite(13, right);
	pwmWrite(18, left);
}
void GOPI::set_wheels(int left, int right)
{
	pwmWrite(13, right);
	pwmWrite(18, left);
}
void GOPI::cleanGPIO()
{
	cout << "App Stopped" << endl;
	cout << "unexporting pins" << endl;
	gpio12->unexport_gpio();
	gpio16->unexport_gpio();
	gpio19->unexport_gpio();
	gpio26->unexport_gpio();
	cout << "deallocating GPIO Objects" << endl;
	delete gpio12;
	delete gpio16;
	delete gpio19;
	delete gpio26;
	gpio12 = 0;
	gpio16 = 0;
	gpio19 = 0;
	gpio26 = 0;
	
	pwmWrite(13,0);
	pwmWrite(18,0);	

	if (Py_IsInitialized()) Py_Finalize();
}
void GOPI::move_bot(int direction)
{
	drive_pins(direction);
}
void GOPI::move_bot(int direction,int power)
{
	set_power(power);
	drive_pins(direction);
}
void GOPI::move_bot(int direction,long double halt_time,int power)
{
	// one burst: drive for halt_time microseconds, then stop
	set_power(power);
	if (direction >= 1 && direction <= 4) {
		drive_pins(direction);
		usleep(halt_time);
	}
	set_pins(0, 0, 0, 0);
}
void GOPI::move_bot(int direction,int power,double distance)
{
	const int GObackward = 4;
	set_power(power);
	drive_pins(direction);
	if (direction == GObackward && distance >= 100) {
		if (correct_direction(power) == 1) {
			cout << "err_correct_direction"<<endl;
			set_pins(0, 0, 0, 0);
		}
	}
}
double GOPI::get_distance()
{
	// HC-SR04: 10 us trigger pulse, then the echo pin stays high for the sound's round
	// trip. Both waits have a time limit (the old loops could wait for ever).
	//   -1  the sensor did not answer (no echo pulse started): sensor fault or wiring
	//   500 nothing within about 5 m (the echo pulse ran past 30 ms; out of range, the
	//       HC-SR04 holds it high for about 38 ms)
	const unsigned int TIMEOUT_US = 30000;
	digitalWrite(trig,0);
	delayMicroseconds(2);
	digitalWrite(trig,1);
	delayMicroseconds(10);
	digitalWrite(trig,0);

	unsigned int t0 = micros();
	while(digitalRead(echo) == 0){
		if (micros() - t0 > TIMEOUT_US) return -1;
	}
	unsigned int pulse_start = micros();
	while(digitalRead(echo) == 1){
		if (micros() - pulse_start > TIMEOUT_US) return 500;
	}
	unsigned int pulse_duration = micros() - pulse_start;
	return pulse_duration * 0.01715;   // cm: 343 m/s, there and back
}

// both measured like get_speed(): see there
double GOPI::left_wheel_speed()  { return get_speed(lsp); }
double GOPI::right_wheel_speed() { return get_speed(rsp); }

int GOPI::get_power(double distance){
	int power;
	if(distance >= 700){
		power = 400;
	}	
	if(distance >= 100.0 && distance<700){
		power = 480;
	}
	else if(distance >= 70.0 && distance < 100.0){
		power = 440;
	}
	else if(distance >= 50.0 && distance < 70.0){
		power = 420;
	}
	else if(distance >= 30 && distance < 50.0){
		power = 400;
	}
	else if(distance >= 10 && distance < 30.0){
		power = 390;
	}
	else if(distance  < 10.0){
		power = 380;
	}
	std::cout<<"Power ::"<<power<<endl;
	return power;
}
void GOPI::look(int direction)
{
	look(direction, 90);
}
void GOPI::look(int x_direction,int y_direction)
{

	if(x_direction <= 0) x_direction = 0;
	if(x_direction >= 180) x_direction = 180;
	if(y_direction <=0) y_direction = 0;
	if(y_direction >= 180) y_direction = 180;

	if (head.ok()) {
		head.move(x_direction, y_direction);
		return;
	}
	if (!myFunction) return;
        PyObject* args = Py_BuildValue("(dd)", (double)x_direction, (double)y_direction);
        PyObject* myResult = PyObject_CallObject(myFunction, args);
        Py_XDECREF(myResult);
        Py_XDECREF(args);
        return;
}

void move_bot(int direction,GPIOClass* gpio12,GPIOClass* gpio16,GPIOClass* gpio19,GPIOClass* gpio26)
{
	const int GOforward = 1;
	const int GOleft    = 2;
	const int GOright   = 3;
	const int GObackward= 4;
	const int halt    = 10;
	
	gpio12->setval_gpio("0");
	gpio19->setval_gpio("0");
	gpio16->setval_gpio("0");
	gpio26->setval_gpio("0");

	switch(direction){
        		
		case GObackward:{	 
	                cout << "BACKWARD"<<endl;
	                gpio12->setval_gpio("1");
			gpio16->setval_gpio("1");
	                break;
		}
			 
		case GOright:{			 
			cout << "RIGHT"<<endl;
			gpio12->setval_gpio("1");
			gpio19->setval_gpio("1");
			break;
		}
		case GOleft:{	 
			cout << "LEFT"<<endl;
			gpio16->setval_gpio("1");
			gpio26->setval_gpio("1");
			break;
		}
		case GOforward:{
			cout << "FORWARD"<<endl;
			gpio19->setval_gpio("1");
			gpio26->setval_gpio("1");
			break;
		}
		case halt:{
			gpio12->setval_gpio("0");
			gpio19->setval_gpio("0");
			gpio16->setval_gpio("0");
			gpio26->setval_gpio("0");
			break;
		}
		gpio12->setval_gpio("0");
		gpio19->setval_gpio("0");
		gpio16->setval_gpio("0");
		gpio26->setval_gpio("0");
	}
	return;
}
void move_bot(int direction,long double halt_time,int power,GPIOClass* gpio12,GPIOClass* gpio16,GPIOClass* gpio19,GPIOClass* gpio26)
{
	const int GOforward = 1;
	const int GOleft    = 2;
	const int GOright   = 3;
	const int GObackward= 4;
	const int halt    = 10;
	pwmWrite(13,power);
	pwmWrite(18,power);	
	
	switch(direction){
        		
		case GObackward:{	 
	                cout << "BACKWARD"<<endl;
	                gpio12->setval_gpio("1");
			gpio16->setval_gpio("1");
			usleep(halt_time);
			break;
		}
			 
		case GOright:{			 
	                cout << "RIGHT"<<endl;
	                gpio12->setval_gpio("1");
			gpio19->setval_gpio("1");
			usleep(halt_time);
			break;
		}
		case GOleft:{	 
	                cout << "LEFT"<<endl;
	                gpio16->setval_gpio("1");
			gpio26->setval_gpio("1");
			usleep(halt_time);
			break;
		}
		case GOforward:{
			cout << "FORWARD"<<endl;
			gpio19->setval_gpio("1");
			gpio26->setval_gpio("1");
			usleep(halt_time);
			break;
		}
		case halt:{
			gpio12->setval_gpio("0");
			gpio19->setval_gpio("0");
			gpio16->setval_gpio("0");
			gpio26->setval_gpio("0");
			break;
		}
		gpio12->setval_gpio("0");
		gpio19->setval_gpio("0");
		gpio16->setval_gpio("0");
		gpio26->setval_gpio("0");
	}
	gpio12->setval_gpio("0");
	gpio19->setval_gpio("0");
	gpio16->setval_gpio("0");
	gpio26->setval_gpio("0");		
	return;
}
void move_bot(int direction,int power,GPIOClass* gpio12,GPIOClass* gpio16,GPIOClass* gpio19,GPIOClass* gpio26)
{
	int err_correct_direction;
	const int GOforward = 1;
	const int GOleft    = 2;
	const int GOright   = 3;
	const int GObackward= 4;
	const int halt      = 10;
	int powerL,powerR;

	powerR = power;
	powerL = power;
	pwmWrite(13,powerR);
	pwmWrite(18,powerL);	

	
	gpio12->setval_gpio("0");
	gpio19->setval_gpio("0");
	gpio16->setval_gpio("0");
	gpio26->setval_gpio("0");
	switch(direction){
        		
		case GObackward:{	 
	        cout << "BACKWARD"<<endl;
        	gpio12->setval_gpio("1");
			gpio16->setval_gpio("1");
			/*err_correct_direction = correct_direction(power);
			if(err_correct_direction == 1){
				cout << "err_correct_direction"<<endl;
				gpio12->setval_gpio("0");
				gpio19->setval_gpio("0");
				gpio16->setval_gpio("0");
				gpio26->setval_gpio("0");
			}*/
        	break;
			}
		case GOright:{			 
			cout << "RIGHT"<<endl;
			gpio12->setval_gpio("1");
			gpio19->setval_gpio("1");
			break;
			}
		case GOleft:{	 
			cout << "LEFT"<<endl;
			gpio16->setval_gpio("1");
			gpio26->setval_gpio("1");
			break;
			}
		case GOforward:{
			cout << "FORWARD"<<endl;
			gpio19->setval_gpio("1");
			gpio26->setval_gpio("1");
			break;
			}
		case halt:{
			gpio12->setval_gpio("0");
			gpio19->setval_gpio("0");
			gpio16->setval_gpio("0");
			gpio26->setval_gpio("0");
			break;
			}
		gpio12->setval_gpio("0");
		gpio19->setval_gpio("0");
		gpio16->setval_gpio("0");
		gpio26->setval_gpio("0");
		}
	return;
}


void move_bot(int direction,int power,double distance, GPIOClass* gpio12,GPIOClass* gpio16,GPIOClass* gpio19,GPIOClass* gpio26)
{
	int err_correct_direction;
	const int GOforward = 1;
	const int GOleft    = 2;
	const int GOright   = 3;
	const int GObackward= 4;
	const int halt      = 10;
	int powerL,powerR;

	powerR = power;
	powerL = power;
	pwmWrite(13,powerR);
	pwmWrite(18,powerL);	

	
	gpio12->setval_gpio("0");
	gpio19->setval_gpio("0");
	gpio16->setval_gpio("0");
	gpio26->setval_gpio("0");
	switch(direction){
        		
		case GObackward:{	 
			cout << "BACKWARD"<<endl;
        	gpio12->setval_gpio("1");
			gpio16->setval_gpio("1");
			if(distance >= 100){
				err_correct_direction = correct_direction(power);
				if(err_correct_direction == 1){
					cout << "err_correct_direction"<<endl;
					gpio12->setval_gpio("0");
					gpio19->setval_gpio("0");
					gpio16->setval_gpio("0");
					gpio26->setval_gpio("0");
				}
			}
        	break;
		}
		case GOright:{			 
			cout << "RIGHT"<<endl;
			gpio12->setval_gpio("1");
			gpio19->setval_gpio("1");
			break;
		}
		case GOleft:{	 
			cout << "LEFT"<<endl;
			gpio16->setval_gpio("1");
			gpio26->setval_gpio("1");
			break;
		}
		case GOforward:{
			cout << "FORWARD"<<endl;
			gpio19->setval_gpio("1");
			gpio26->setval_gpio("1");
			break;
		}
		case halt:{
			gpio12->setval_gpio("0");
			gpio19->setval_gpio("0");
			gpio16->setval_gpio("0");
			gpio26->setval_gpio("0");
			break;
		}
		gpio12->setval_gpio("0");
		gpio19->setval_gpio("0");
		gpio16->setval_gpio("0");
		gpio26->setval_gpio("0");
	}
	return;
}

double get_distance(int trig, int echo)
{
	// HC-SR04: 10 us trigger pulse, then the echo pin stays high for the sound's round
	// trip. Both waits have a time limit (the old loops could wait for ever).
	//   -1  the sensor did not answer (no echo pulse started): sensor fault or wiring
	//   500 nothing within about 5 m (the echo pulse ran past 30 ms; out of range, the
	//       HC-SR04 holds it high for about 38 ms)
	const unsigned int TIMEOUT_US = 30000;
	digitalWrite(trig,0);
	delayMicroseconds(2);
	digitalWrite(trig,1);
	delayMicroseconds(10);
	digitalWrite(trig,0);

	unsigned int t0 = micros();
	while(digitalRead(echo) == 0){
		if (micros() - t0 > TIMEOUT_US) return -1;
	}
	unsigned int pulse_start = micros();
	while(digitalRead(echo) == 1){
		if (micros() - pulse_start > TIMEOUT_US) return 500;
	}
	unsigned int pulse_duration = micros() - pulse_start;
	return pulse_duration * 0.01715;   // cm: 343 m/s, there and back
}

int get_power(double distance){
	int power;
	if(distance >= 700){
		power = 380;
	}	
	if(distance >= 100.0 && distance<700){
		power = 450;
	}
	else if(distance >= 70.0 && distance < 100.0){
		power = 420;
	}
	else if(distance >= 50.0 && distance < 70.0){
		power = 400;
	}
	else if(distance >= 30 && distance < 50.0){
		power = 380;
	}
	else if(distance >= 10 && distance < 30.0){
		power = 370;
	}
	else if(distance  < 10.0){
		power = 370;
	}
	std::cout<<"Power ::"<<power<<endl;
	return power;
}

// ---- wheel encoders: BCM 5 left, BCM 6 right (LEFT_ENCODER_PIN, RIGHT_ENCODER_PIN) ----
// Edges (rising and falling) are counted by interrupts: wiringPiISR's thread sleeps in the
// kernel until a pin changes, so nothing polls the pins. Each edge's time is kept for
// get_speed(). The interrupts are set up on first use.
namespace {
const unsigned ENC_RING = 64;          // edge times kept per wheel
const unsigned ENC_DEBOUNCE_US = 300;  // an edge this soon after the last one is sensor chatter
                                       // (a slot edge passing slowly); real edges stay further
                                       // apart even at 3000 edges a second
struct Encoder {
	std::atomic<unsigned> count{0};
	unsigned stamp[ENC_RING];   // micros() of edge n at stamp[n % ENC_RING]
	unsigned last = 0;          // micros() of the last edge seen, counted or not
	void edge() {
		unsigned now = micros(), since = now - last;
		last = now;
		if (since < ENC_DEBOUNCE_US) return;
		unsigned n = count.load(std::memory_order_relaxed);
		stamp[n % ENC_RING] = now;
		count.store(n + 1, std::memory_order_release);
	}
};
Encoder enc_left, enc_right;
void isr_left()  { enc_left.edge(); }
void isr_right() { enc_right.edge(); }

Encoder* encoder(int port)
{
	static std::once_flag started;
	std::call_once(started, [] {
		if (wiringPiISR(LEFT_ENCODER_PIN, INT_EDGE_BOTH, isr_left) < 0 ||
		    wiringPiISR(RIGHT_ENCODER_PIN, INT_EDGE_BOTH, isr_right) < 0)
			cout << "Wheel encoders: cannot set up the interrupts" << endl;
	});
	return port == LEFT_ENCODER_PIN ? &enc_left : port == RIGHT_ENCODER_PIN ? &enc_right : NULL;
}
}

long encoder_edges(int port)
{
	Encoder* e = encoder(port);
	return e ? (long)e->count.load(std::memory_order_acquire) : -1;
}

// Wheel speed now, without waiting: from the times of the last (up to) 11 edges, in
// get_speed()'s units. While the wheel slows down, the wait since the last edge counts
// too, so the value falls smoothly; 0 once no edge has come for 0.5 s.
double wheel_speed_now(int port)
{
	Encoder* e = encoder(port);
	if (!e) return 0;
	unsigned n = e->count.load(std::memory_order_acquire);
	if (n < 2) return 0;
	unsigned now = micros(), newest = e->stamp[(n - 1) % ENC_RING];
	if (now - newest > 500000) return 0;
	unsigned k = n - 1 < 10 ? n - 1 : 10;               // intervals used
	while (k > 1 && now - e->stamp[(n - 1 - k) % ENC_RING] > 1000000) k--;   // last second only
	unsigned oldest = e->stamp[(n - 1 - k) % ENC_RING];
	double span = newest - oldest;                       // us for k intervals
	if (now - newest > span / k) span = (now - oldest) * k / (k + 1.0);   // slowing: count the wait
	if (span <= 0) return 0;
	return 0.25 * 19949113.35 * (k / span) / 11;   // get_speed: this constant / (us for 11 edges)
}

// Wheel speed: from the call to the 11th encoder edge after it, as the original polling
// loop measured it (same units); 0 if the wheel makes fewer than 11 edges within 1 s.
// It sleeps while it waits instead of reading the pin in a busy loop.
double get_speed(int port)
{
	Encoder* e = encoder(port);
	if (!e) return 0;
	unsigned start = micros();
	unsigned c0 = e->count.load(std::memory_order_acquire);
	while (e->count.load(std::memory_order_acquire) - c0 < 11) {
		if (micros() - start > 1000000) return 0;
		delay(1);
	}
	unsigned time = e->stamp[(c0 + 10) % ENC_RING] - start;
	return time ? 0.25 * 19949113.35 / time : 0;
}

int correct_direction(int power)
{
	int count;
	const int lsp = LEFT_ENCODER_PIN;    // left speed port
	const int rsp = RIGHT_ENCODER_PIN;   // right speed port
	double right_speed,left_speed,diff_speed,diff_speed_initial;	
	int powerL,powerR;

	count = 0;
        powerR = power;
	powerL = power;
	right_speed = get_speed(rsp);
	left_speed  = get_speed(lsp);
	diff_speed_initial = 2*(right_speed - left_speed)/(right_speed + left_speed);
	diff_speed = diff_speed_initial;
        cout << "right_speed="<<right_speed<<",left_speed="<<left_speed<<endl;
        while(std::abs(2*diff_speed/(right_speed + left_speed)) > 0.025 ){
		right_speed = get_speed(rsp);
		left_speed  = get_speed(lsp);
                cout << "right_speed="<<right_speed<<",left_speed="<<left_speed<<endl;
		diff_speed = (right_speed - left_speed);//2*(right_speed - left_speed)/(right_speed + left_speed);
		if(diff_speed < 0){
			powerR = powerR - diff_speed;
			//powerR = powerR + 5;
		}
		else if(diff_speed > 0){
			powerL = powerL - diff_speed;
			//powerL = powerL + 5;
		}
		else if(std::abs(diff_speed) > std::abs(diff_speed_initial) ){
			return 1;
		}	
		if(right_speed == 0 || left_speed ==0){
			return 1;
		}	
		pwmWrite(13,powerR);
		pwmWrite(18,powerL);
                count++;
		cout<<"count:"<<count<<endl;
		if(count >7){
			return 1;
		}
		delay(500);
	}
	return 0;
}

void look(int direction,PyObject* myFunction)
{
	double angle_x;
        angle_x = (double)direction;
        PyObject* args = PyTuple_Pack(2,PyFloat_FromDouble(angle_x),PyFloat_FromDouble(90.0));
        PyObject* myResult = PyObject_CallObject(myFunction, args);
	//softPwmWrite (x_axis,direction ) ;//x//max 22,min 7, mean 15
	//softPwmWrite (20,15 ) 
	return;
}
void look(int x_direction,int y_direction,PyObject* myFunction)
{

	if(x_direction <= 0) x_direction = 0;
	if(x_direction >= 180) x_direction = 180;
	if(y_direction <=0) y_direction = 0;
	if(y_direction >= 180) y_direction = 180;

        double angle_x,angle_y;
        angle_x = (double)x_direction;
	angle_y = (double)y_direction;

        PyObject* args = PyTuple_Pack(2,PyFloat_FromDouble(angle_x),PyFloat_FromDouble(angle_y));
        PyObject* myResult = PyObject_CallObject(myFunction, args);
        //Py_Finalize();
        return;
}

void look (void)
{
	void sig_handler(int sig);
	bool ctrl_c_pressed = false;

//Start servo set-up
        Py_Initialize();
        PyRun_SimpleString("import sys");
        PyRun_SimpleString("sys.path.append(\".\")");
        PyObject* myModuleString = PyUnicode_FromString("servo");
        PyObject* myModule = PyImport_Import(myModuleString);
	PyObject* myFunction = PyObject_GetAttrString(myModule,(char*)"moveservo");

//initiate viriables for direction control	
	const int lookup              = 6;
	const int lookleft            = 7;
	const int lookright           = 9;
	const int lookdown            = 8;
	const int center              = 12;
	const int continuous_control  = 1;
	const int burst_control       = 2;
	const long int second         = 100000;
	getinput input;
	int direction;
	int count_x;
	int count_y;

	struct sigaction sig_struct;
	sig_struct.sa_handler = sig_handler;
	sig_struct.sa_flags = 0;
	sigemptyset(&sig_struct.sa_mask);

	if (sigaction(SIGINT, &sig_struct, NULL) == -1) {
		cout << "Problem with sigaction" << endl;
		exit(1);
	}
	count_x = 90;
	count_y = 90;
    	while(direction = input.direction())
    	{
		
		//direction = getinput();
		if(count_x <= 0) count_x = 0;
		if(count_x >= 180) count_x = 180;
		if(count_y <= 0 )count_y = 0;
		if(count_y >= 180) count_y = 180;
		//cout<<direction<<"/n";
        	switch(direction){
			case lookup:{
				//cout<<"look up"<<endl;
				count_y=count_y-10;
				break;
			}
			case lookdown:{
				//cout<<"look down"<<endl;
				count_y=count_y+10;
				break;
			}			
			case lookleft:{
				//cout<<"look left"<<endl;
				count_x=count_x+10;
				break;
			}			
			case lookright:{
				//cout<<"look right"<<endl;
				count_x=count_x-10;
				break;
			}
			case center:{
				cout<<"center"<<endl;
				count_x = 90;
				count_y = 90;
				break;
			}
			
		}
		look(count_x,count_y,(PyObject*)myFunction);
		if(direction == 17) break;   // Esc: back to drive mode, as before
		if(direction !=10){
			continue;
		}
        

         	if(ctrl_c_pressed || direction == 10){
     			break;
        	}

	}
	cout << "Exiting....." << endl;
	Py_Finalize();
	return;	
}
