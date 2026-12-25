#include <iostream>
#include <unistd.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <unistd.h>
#include <termios.h>
#include <sys/select.h>
#include "GPIOClass.h"
#include "GPIOFun.h"
#include <wiringPi.h>
using namespace std;

// After an Esc, read the rest of an arrow-key sequence, waiting at most 0.1 s so a
// lone Esc press is recognised (an arrow key's bytes always arrive together).
// Returns EOF if nothing follows.
static int next_key_char(bool tty, const struct termios &t)
{
	if (!tty) {   // socket (remote control): wait on the descriptor
		fd_set fds;
		FD_ZERO(&fds);
		FD_SET(STDIN_FILENO, &fds);
		struct timeval tv = {0, 100000};
		if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) <= 0) return EOF;
		return getchar();
	}
	struct termios w = t;          // terminal: read with a 0.1 s timeout
	w.c_cc[VMIN] = 0;
	w.c_cc[VTIME] = 1;
	tcsetattr(STDIN_FILENO, TCSANOW, &w);
	int c = getchar();
	tcsetattr(STDIN_FILENO, TCSANOW, &t);
	if (c == EOF) clearerr(stdin);   // timed out, not end of input
	return c;
}

// Key codes: w 1, a 2, d 3, s 4, e 5, i 6, j 7, k 8, l 9, q 10, c 11, m 12,
// left arrow 13, right arrow 14, up arrow 15, down arrow 16, Esc 17, anything else 0.
int getinput::direction()
{
	//char dir;
	struct termios old_tio, new_tio;
    unsigned char dir;
	int led;
    //cout << "Which Direction? " <<endl;
    /* get the terminal settings for stdin */
    bool tty = (tcgetattr(STDIN_FILENO,&old_tio) == 0);

    /* we want to keep the old setting to restore them a the end */
    new_tio=old_tio;

    /* disable canonical mode (buffered i/o) and local echo */
    new_tio.c_lflag &=(~ICANON & ~ECHO);

    /* set the new settings immediately */
    tcsetattr(STDIN_FILENO,TCSANOW,&new_tio);

 
    dir=getchar();
	if(dir == 'w'){
		led = 1;
	}
	else if(dir == 'a'){
		led = 2;
	}
	else if(dir == 'd'){
		led = 3;
	}
	else if(dir == 's'){
		led = 4;
	}
	else if(dir == 'q'){
		led = 10;
	}
	else if(dir == 'e'){
		led = 5;
	}
    else if(dir == 'i'){
		led = 6;
	}
    else if(dir == 'j'){
		led = 7;
	}
    else if(dir == 'k'){
		led = 8;
	}
	else if(dir == 'l'){
		led = 9;
	}
	else if(dir == 'c'){
		led = 11;
	}
	else if(dir=='m'){
		led = 12;
	}
	else if(dir == 0x1b){            // Esc alone, or an arrow key: Esc [ A/B/C/D
		led = 0;
		int c2 = next_key_char(tty, new_tio);
		if(c2 == EOF && !feof(stdin)) led = 17;   // nothing followed: the Esc key
		if(c2 == '['){
			int c3 = next_key_char(tty, new_tio);
			if(c3 == 'D') led = 13;        // left arrow
			else if(c3 == 'C') led = 14;   // right arrow
			else if(c3 == 'A') led = 15;   // up arrow
			else if(c3 == 'B') led = 16;   // down arrow
		}
		else if(c2 != EOF){
			ungetc(c2, stdin);           // Esc then another key: keep that key
			led = 17;
		}
	}
	else {
		led = 0;
	}
    /* restore the former settings */
    tcsetattr(STDIN_FILENO,TCSANOW,&old_tio);

    //return 0;
	return led;
}

int getinput::power()
{
	//char dir;
	struct termios old_tio, new_tio;
    unsigned char dir;
	int led;
	cout<<"Change speed"<<endl;
    /* get the terminal settings for stdin */
    tcgetattr(STDIN_FILENO,&old_tio);

    /* we want to keep the old setting to restore them a the end */
    new_tio=old_tio;

    /* disable canonical mode (buffered i/o) and local echo */
    new_tio.c_lflag &=(~ICANON & ~ECHO);

    /* set the new settings immediately */
    tcsetattr(STDIN_FILENO,TCSANOW,&new_tio);

 
    dir=getchar();
	if(dir == '1'){
		led = 380;
	}
	else if(dir == '2'){
		led = 420;
	}
	else if(dir == '3'){
		led = 460;
	}
	else if(dir == '4'){
		led = 500;
	}
	else if(dir == '5'){
		led = 700;
	}
	else if(dir == '6'){
		led = 1024;
	}
	else {
		led = 0;
	}
	std::cout<<"Speed="<<led<<endl;
    /* restore the former settings */
    tcsetattr(STDIN_FILENO,TCSANOW,&old_tio);

    //return 0;
	return led;
}
