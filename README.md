# ROBU

A Raspberry Pi robot (two driven wheels with encoders, a caster, a pan/tilt camera head and an
ultrasonic sensor), driven from a Mac.

## Layout

| Folder | What is in it |
|---|---|
| `main/` | The programs: `rc_remote3.cpp` (the remote, on the Mac), `RCBot3.cpp` (on ROBU), `getball.cpp`; the remote's obstacle avoider (`avoider.h`), Find Mickey (`mickey_seeker.h`), settings, input (gamepad, keys) and drawing (`remote_*.h`) |
| `motor/` | Motor driver and robot hardware: GPIO pins, motor PWM, wheel encoders, camera head servos (`servo.py`), the encoder straight lock (`wheel_lock.h`) |
| `sensors/` | Sensor drivers: the ultrasonic distance sensor (`sonar.h`; RCBot3 and straight_cal) |
| `vision/` | Computer vision: YOLOX object detection and its thread (`detection_worker.h`), Follow Mickey, floor vision, getball's ball finder; the models in `vision/models/` |
| `connectivity/` | Links: ROBU's camera streamer (`Client.cpp`), the remote's video receiver, sockets, stream settings (`config.h`); the remote's link to ROBU (`robu_link.h`: starting RCBot3 over ssh, the command socket, restart and shutdown) |
| `telemetry/` | What ROBU reports (`robu_status.h`) and recording what it does: the remote's ride recordings (`ride_log.h`) and wheel samples (`wheel_log.h`) in `~/ROBU_runs/rides/`, and `ride_recorder.py` (records RCBot3's packets on ROBU) |
| `tools/` | Calibration and tests: `straight_cal`, `wheel_lock_sim`, `wheel_learn.py`, `avoid_sim`, `floor_tune`, `burst_cal` |
| `docs/` | Documentation (LaTeX) |

Everything is built from this folder with the Makefile: object files go in `build/`, and the
programs (`*.exe`) land here,
beside their run-time files (`wheel_cal.txt` on ROBU; `floor_cam.txt` and `object.txt` on the
Mac). `make clean` removes `build/` and the programs, and keeps those files.

Run data stays on the Mac, outside the repo, in `~/ROBU_runs`: `rides/` (the remote's ride
recordings and wheel logs), `sims/` (the Find Mickey simulator's scenarios, models and runs),
`models/` (models under trial) and `analysis/` (scripts and results of each session's analysis).

## Programs

| Program | Runs on | Build | What it does |
|---|---|---|---|
| `rc_remote3` | Mac | `make REMOTE` | The remote: keyboard or gamepad driving, ROBU's video with object detection, Follow Mickey (LB), Find Mickey (LT / n: ROBU searches the room and drives up to the doll, avoiding obstacles), floor camera (RB), obstacle avoidance (RT / o), Find Mickey looks round (head scan, then one turn round) and then explores, remembering which directions it has looked at and preferring long room, never giving up; each mode shown on the panel (dark theme; X cycles it: the essentials, plus system info, hidden), ride and wheel recordings, the straight lock. Starts RCBot3 on ROBU over ssh. Gamepad Start: restart ROBU; Start twice: close ROBU's programs, shut it down and close the remote. |
| `RCBot3` | ROBU | `make RCBOT3` | Takes the remote's commands: motors (ramping, watchdog, encoder straight lock), camera head, telemetry. |
| `client` | ROBU | `make client` | Streams the camera to the remote (UDP, JPEG frames); RCBot3 starts it. |
| `GETBALL` | ROBU | `make GETBALL` | Finds a ball with the camera and drives to it. |

`make` builds the remote; `make ROBU` (on ROBU) builds RCBot3, client and GETBALL.
Tools: `make STRAIGHTCAL`, `WHEELSIM`, `AVOID_SIM`, `SEEK_SIM`, `FLOOR_TUNE`, `BURSTCAL`; `python3 tools/wheel_learn.py`, `python3 tools/seek_report.py`.
`SEEK_SIM` (Mac) runs Find Mickey's real code against a simulated ROBU in simulated flats, with ROBU's measured wheels, turns, sonar, Wi-Fi and Mickey-model hit rates. How the search works, the robotics literature on object search, and the simulation results are in `docs/robu.tex` (Section 2; `cd docs && make`).

## Video

Frames are grabbed on ROBU and each one is sent as a JPEG over UDP, with no video codec, so the
latency stays low. Stream size and quality are set in `connectivity/config.h`.

## Acknowledgement and Copyright

The video streaming started from https://www.cs.utexas.edu/~teammco/misc/udp_video/ (via
chenxiaoqino/udp-image-streaming). It is built on open-source libraries such as
[Practical C++ Sockets](http://cs.ecs.baylor.edu/~donahoo/practical/CSockets/practical/) and
[OpenCV](http://opencv.org/); please refer to their original licenses (GPL/BSD). That streaming
code was published under the MIT License.

## iPad app

The remote's controls, panel and video on an iPad, as a web app that `rc_remote3` serves over the local network (nothing goes to a remote server; the Mac does all the computing). Needs `brew install boost openssl@3` when building.

1. Once: `tools/ipad_cert.sh`, then follow the steps it prints (AirDrop the certificate to the iPad, trust it, add the page to the Home Screen).
2. Run `./rc_remote3.exe`. It prints the app's address and a pairing code, asked for once per iPad.

The Mac's keys and gamepad win over the iPad's drive stick. ROBU stops when the iPad goes silent for 0.3 s or the app is closed. `ROBU_IPAD=0` keeps the app off.
