#include <iostream>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <unistd.h>
#include <termios.h>
#include <cmath>
#include "gpio_pin.h"
#include "motor.h"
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
	right_back->export_gpio();
	left_back->export_gpio();
	left_fwd->export_gpio();
	right_fwd->export_gpio();
	cout << " Set GPIO pin directions" << endl;
	right_back->setdir_gpio("out");
	left_back->setdir_gpio("out");
	left_fwd->setdir_gpio("out");
	right_fwd->setdir_gpio("out");
	cout << " Set pin mode for PWM speed control" << endl;
	pinMode(13, PWM_OUTPUT);
	pinMode(18, PWM_OUTPUT);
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
        PyRun_SimpleString("sys.path.append(\"/root/AutoBot18/motor\")");   // servo.py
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
void GOPI::set_pins(int r_back, int l_back, int l_fwd, int r_fwd)
{
	// pins turning off first, so a wheel never has both of its pins on together
	if (!r_back) right_back->setval_gpio(0);
	if (!l_back) left_back->setval_gpio(0);
	if (!l_fwd) left_fwd->setval_gpio(0);
	if (!r_fwd) right_fwd->setval_gpio(0);
	if (r_back) right_back->setval_gpio(1);
	if (l_back) left_back->setval_gpio(1);
	if (l_fwd) left_fwd->setval_gpio(1);
	if (r_fwd) right_fwd->setval_gpio(1);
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
	right_back->unexport_gpio();
	left_back->unexport_gpio();
	left_fwd->unexport_gpio();
	right_fwd->unexport_gpio();
	cout << "deallocating GPIO Objects" << endl;
	delete right_back;
	delete left_back;
	delete left_fwd;
	delete right_fwd;
	right_back = 0;
	left_back = 0;
	left_fwd = 0;
	right_fwd = 0;
	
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


// ---- wheel encoders: BCM 5 left, BCM 6 right (LEFT_ENCODER_PIN, RIGHT_ENCODER_PIN) ----
// Edges (rising and falling) are counted by interrupts: wiringPiISR's thread sleeps in the
// kernel until a pin changes, so nothing polls the pins. Each edge's time is kept for
// wheel_speed_now(). The interrupts are set up on first use.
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
// the original polling loop's units. While the wheel slows down, the wait since the last edge counts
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
	return 0.25 * 19949113.35 * (k / span) / 11;   // as the old polling loop: this constant / (us for 11 edges)
}
