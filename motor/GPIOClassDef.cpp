#include <fstream>
//#include <string>
#include <iostream>
#include <sstream>
#include <fcntl.h>
#include <unistd.h>
#include "GPIOClass.h"
#include <wiringPi.h>

using namespace std;

GPIOClass::GPIOClass()
{
    this->gpionum = "4"; //GPIO4 is default
}

GPIOClass::GPIOClass(string gnum)
{
    this->gpionum = gnum;  //Instatiate GPIOClass object for GPIO pin number "gnum"
}

GPIOClass::~GPIOClass()
{
    close_value();
}

int GPIOClass::open_value()
{
    if (value_fd < 0) {
        string path = "/sys/class/gpio/gpio" + this->gpionum + "/value";
        value_fd = open(path.c_str(), O_RDWR);
        last_val = -1;
    }
    return value_fd;
}

void GPIOClass::close_value()
{
    if (value_fd >= 0) close(value_fd);
    value_fd = -1;
    last_val = -1;
}

int GPIOClass::export_gpio()
{
    string export_str = "/sys/class/gpio/export";
    ofstream exportgpio(export_str.c_str()); // Open "export" file. Convert C++ string to C string. Required for all Linux pathnames
    /*if (exportgpio << 0){
        cout << " OPERATION FAILED: Unable to export GPIO"<< this->gpionum <<" ."<< endl;
        return -1;
    }*/

    exportgpio << this->gpionum ; //write GPIO number to export
    exportgpio.close(); //close export file
    return 0;
}

int GPIOClass::unexport_gpio()
{
    close_value(); // the value file disappears with the pin
    string unexport_str = "/sys/class/gpio/unexport";
    ofstream unexportgpio(unexport_str.c_str()); //Open unexport file
    /*if (unexportgpio << 0){
        cout << " OPERATION FAILED: Unable to unexport GPIO"<< this->gpionum <<" ."<< endl;
        return -1;
    }*/

    unexportgpio << this->gpionum ; //write GPIO number to unexport
    unexportgpio.close(); //close unexport file
    return 0;
}

int GPIOClass::setdir_gpio(string dir)
{

    string setdir_str ="/sys/class/gpio/gpio" + this->gpionum + "/direction";
    ofstream setdirgpio(setdir_str.c_str()); // open direction file for gpio
        /*if (setdirgpio << 0){
            cout << " OPERATION FAILED: Unable to set direction of GPIO"<< this->gpionum <<" ."<< endl;
            return -1;
        }*/

        setdirgpio << dir; //write direction to direction file
        setdirgpio.close(); // close direction file
        last_val = -1; // setting the direction can change the value
        return 0;
}

int GPIOClass::setval_gpio(int val)
{
    val = val ? 1 : 0;
    if (val == last_val) return 0; // already there: no write needed
    if (open_value() < 0) return -1;
    if (pwrite(value_fd, val ? "1" : "0", 1, 0) != 1) {
        close_value(); // try a fresh open next time (pin re-exported, ...)
        return -1;
    }
    last_val = val;
    return 0;
}

int GPIOClass::setval_gpio(string val)
{
    return setval_gpio(val != "0" ? 1 : 0);
}
