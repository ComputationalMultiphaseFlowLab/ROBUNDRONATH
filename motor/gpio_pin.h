#ifndef GPIO_CLASS_H
#define GPIO_CLASS_H

//#include <string>
#include <iostream>
using namespace std;

// Motor direction pins (BCM), to the L298N. A wheel that turns the wrong way: swap its two numbers here.
// (2026-12-28: the right motor's wires were swapped at the L298N, so its pins are too; before: 26 ahead, 12 back)
const int LEFT_FWD_PIN = 19, LEFT_BACK_PIN = 16;
const int RIGHT_FWD_PIN = 12, RIGHT_BACK_PIN = 26;

/* GPIO Class
 * Purpose: Each object instantiated from this class will control a GPIO pin
 * The GPIO pin number must be passed to the overloaded class constructor
 */
class GPIOClass
{
public:
    GPIOClass();  // create a GPIO object that controls GPIO4 (default
    GPIOClass(string x); // create a GPIO object that controls GPIOx, where x is passed to this constructor
    ~GPIOClass(); // closes the value file
    int export_gpio(); // exports GPIO
    int unexport_gpio(); // unexport GPIO
    int setdir_gpio(string dir); // Set GPIO Direction
    int setval_gpio(string val); // Set GPIO Value (putput pins)
    int setval_gpio(int val); // same, without building a string
private:
    string gpionum; // GPIO number associated with the instance of an object
    // The value file stays open between writes: opening, writing and closing it every
    // time took about 86 us on ROBU, a write to the open file about 3 us.
    int value_fd = -1;
    int last_val = -1; // last value written by this object, -1 = unknown
    int open_value();
    void close_value();
};

#endif
