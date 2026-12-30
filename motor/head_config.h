// head_config.h: the camera head's level position and its limits: the one place to change them.
//
// Used by all of ROBU's programs and by the remote on the Mac (controls, display, Follow Mickey, Find Mickey,
// obstacle avoidance, simulators). After a change build both sides: make REMOTE on the Mac, then
// tools/mirror_to_robu.sh, and make RCBOT3 on ROBU.
//
// The first block is in the servos' own degrees (0-180, 90 the middle of their travel): pan larger = ROBU's left,
// tilt larger = down. Everywhere else in the code 90 means straight ahead and level, whatever the servos' angles
// there; only servo_pan() and servo_tilt() (motor.cpp and RCBot3's CameraServos) turn that into the servos'.
#ifndef HEAD_CONFIG_H
#define HEAD_CONFIG_H

// ---- change these ----
static const int PAN_LEVEL     = 90;    // the pan servo's angle with the camera straight ahead
static const int TILT_LEVEL    = 110;    // the tilt servo's angle with the camera level
static const int PAN_LEFT_MAX  = 180;   // furthest left
static const int PAN_RIGHT_MIN = 0;     // furthest right
static const int TILT_UP_MIN   = 30;    // furthest up (83 degrees; following and searching: 73)
static const int TILT_DOWN_MAX = 145;   // furthest down (measured on ROBU 2026-12-25)
// what the camera still looks above (+) or below (-) level at TILT_LEVEL, degrees; 0 once that is truly level
// (measured 30 Dec 2026, a box on tile joints: 3.8 up come to from above, 2.3 from below: the middle; measure
// again, with floor_cam.txt, after TILT_LEVEL or the camera is changed)
static constexpr double HEAD_PITCH_DEG = 3;
// following and searching keep this far inside the limits (a servo pressed against its stop stalls)
static const int HEAD_MARGIN_DEG = 10;

// ---- worked out from them ----
static_assert(0 <= PAN_RIGHT_MIN && PAN_RIGHT_MIN < PAN_LEVEL && PAN_LEVEL < PAN_LEFT_MAX && PAN_LEFT_MAX <= 180,
              "pan: right limit < level < left limit, within 0-180");
static_assert(0 <= TILT_UP_MIN && TILT_UP_MIN < TILT_LEVEL && TILT_LEVEL < TILT_DOWN_MAX && TILT_DOWN_MAX <= 180,
              "tilt: up limit < level < down limit, within 0-180");
// the limits as the code's angles (90 ahead and level)
static const int LOOK_LEFT_MAX  = PAN_LEFT_MAX - PAN_LEVEL + 90;
static const int LOOK_RIGHT_MIN = PAN_RIGHT_MIN - PAN_LEVEL + 90;
static const int LOOK_UP_MIN    = TILT_UP_MIN - TILT_LEVEL + 90;
static const int LOOK_DOWN_MAX  = TILT_DOWN_MAX - TILT_LEVEL + 90;

template <class T> constexpr T head_clamp(T v, T lo, T hi) { return v < lo ? lo : v > hi ? hi : v; }
// one of the code's angles, held within the limits
template <class T> constexpr T look_pan(T pan)   { return head_clamp<T>(pan, LOOK_RIGHT_MIN, LOOK_LEFT_MAX); }
template <class T> constexpr T look_tilt(T tilt) { return head_clamp<T>(tilt, LOOK_UP_MIN, LOOK_DOWN_MAX); }
// the code's tilt that points the camera this many degrees below (-: above) the horizon
constexpr int aim_tilt(double down) { return look_tilt((int)(90 + down + HEAD_PITCH_DEG + 0.5)); }
// ... and the servo's angle for one of the code's angles
constexpr double servo_pan(double pan)   { return look_pan(pan) - 90 + PAN_LEVEL; }
constexpr double servo_tilt(double tilt) { return look_tilt(tilt) - 90 + TILT_LEVEL; }

#endif
