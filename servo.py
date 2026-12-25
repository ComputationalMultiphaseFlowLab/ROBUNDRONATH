# Camera pan/tilt servos on the Adafruit PCA9685 board: channel 14 pan, channel 15 tilt.
# Called from C++ through GOPI::look() / look() as moveservo(pan, tilt), angles 0-180.
#
# The ServoKit is created once and kept. Creating it re-initialises the PCA9685, which
# used to happen on every move: slow, and it made the servos twitch.
# Small changes are applied at once (callers that pan continuously send many small
# steps); larger jumps glide at MAX_DEG_PER_S so the camera does not snap.

import math
import time

MAX_DEG_PER_S = 400.0   # glide speed for large jumps
TICK_S = 0.01           # glide update period: 4 degrees per update

_kit = None
_pos = None             # last (pan, tilt) sent


def _get_kit():
    global _kit
    if _kit is None:
        from adafruit_servokit import ServoKit
        _kit = ServoKit(channels=16)
        _kit.servo[14].set_pulse_width_range(600, 2500)   # pan servo's full travel
    return _kit


def setservo(x, y):
    """Jump straight to pan x, tilt y."""
    global _pos
    kit = _get_kit()
    kit.servo[14].angle = x
    kit.servo[15].angle = y
    _pos = (x, y)


def moveservo(x, y):
    """Move to pan x, tilt y: at once for small changes, gliding for large ones."""
    if _pos is None:
        setservo(x, y)
        return
    px, py = _pos
    step = MAX_DEG_PER_S * TICK_S
    steps = math.ceil(max(abs(x - px), abs(y - py)) / step)
    if steps <= 1:
        setservo(x, y)
        return
    kit = _get_kit()
    for i in range(1, steps):
        kit.servo[14].angle = px + (x - px) * i / steps
        kit.servo[15].angle = py + (y - py) * i / steps
        time.sleep(TICK_S)
    setservo(x, y)
