// Find Mickey (gamepad LT, key n), run on the remote's computer (rc_remote3) like obstacle
// avoidance (avoider.h): ROBU looks for the Mickey doll, drives up to it until the doll fills the
// camera's view, and then keeps following it. ROBU (RCBot3) carries out each motion step (ROBU3B)
// with its encoders and ultrasonic sensor; the camera's view of the doll comes from Follow Mickey
// (follow_target.h), which also aims the head at the doll whenever this does not hold the head.
//
// The head and the body never move at the same time: the head looks (ROBU still), then the body
// moves (the head still). The head always tries first; the body turns only when the head cannot
// keep the doll in view (turned far aside, or the doll gone from the frame and not found near
// where it went). Turns are decided from the doll's last measured direction (not Follow Mickey's
// predicting filter, which runs on while ROBU turns), taken once ROBU and the head are still.
//   LOOK      stopped, the head scans SEEK_SCAN_N pans at the floor's tilt (the camera's view is
//             50 x 38 degrees: one tilt sees a doll on the floor from 25 cm to 4 m, four pans ~190
//             degrees), each held SEEK_DWELL_MS once the head is there: ~4 s
//             (Mickey picked up lately: higher, every second LOOK two rows, ~7 s; see PICKED UP)
//   SPIN      not found: the head ahead, then ROBU turns SEEK_SPIN_DEG (looking all the while, the
//             view sweeping), then LOOK again: all the way round in ~10 s
//   ROAM      still not found: explore. ROBU keeps a map of the floor (explore_map.h, from the encoders):
//             where it has been, what the sensor found free or blocked, and which floor the camera has
//             looked at from near enough to see the doll. After each LOOK it goes toward the nearest
//             floor not looked at lately, by a way round what is blocked: a straight drive of up to
//             2 m (the straight lock; stopped by the sensor, then DETOUR), or only a turn and a LOOK if
//             that floor is in view range. Stuck in one small place for a minute (furniture all
//             round), it goes back to where it last found open room. With no such floor left (or the
//             map unsure) it explores by directions as before: a map of which directions (by its encoder heading,
//             in SEEK_BIN_DEG bins) it has looked at and when, and how much room LOOK's sensor found
//             each way. After each LOOK: behind not looked at for SEEK_REAR_STALE_S, turn round and
//             LOOK there; else turn toward the direction looked at least lately, preferring long room
//             (a hall or a doorway reads far), and drive that way with obstacle avoidance at a calm
//             speed (SEEK_ROAM_POWER; the head still while ROBU moves, looking ahead all the while)
//             for a leg (longer with long room), then LOOK again. It never gives up: obstacle
//             avoidance stopping (the sensor not answering) only pauses the driving
//   HINT      (from LOOK or ROAM) a far box shaped like the doll, too unsure (it scores ~0.5 beyond
//             3.5 m) or too far (SEEK_MAX_DIST_CM) to believe, seen SEEK_HINT_N times one way: ROBU
//             turns that way and drives a metre or two closer, straight (the wheel calibration's
//             lock; ROBU stops by itself on a close reading, then DETOUR), then LOOKs. At most
//             SEEK_HINT_TRIES times toward one direction without getting closer, SEEK_HINT_MAX_TRIES
//             in all (something else that looks like it)
//   ALIGN     the doll off to one side: the head turns to straight ahead (ROBU still), then ROBU
//             spins toward the doll (head still), less the overshoot learned from earlier spins,
//             then waits for a fresh view
//   APPROACH  drive at it, the head held straight ahead at the doll's height, with the straight
//             lock (wheel calibration), steered by the wheel balance from where the doll is in the
//             picture (smoothed, with a dead band); slower the closer it is. The doll sliding down
//             (or up) the picture: stop, tilt the head to it, go on. Ends when the doll fills the
//             view. ROBU stops by itself on a close sonar reading. The doll lost at a side: ROBU
//             turns after it at once; lost straight ahead and far: ROBU drives on a little first
//   REACQUIRE the doll left the frame: stop; Follow Mickey's head searches near where it went; not
//             found in SEEK_REACQUIRE_MS: LOOK from that side (it went beyond the head's reach:
//             ROBU turns that way first), then SPIN
//   DETOUR    something in the way (the sensor reads well short of the doll's distance, or ROBU
//             stopped itself on a close reading): obstacle avoidance for a while, then LOOK
//   ARRIVED   the doll fills the view: ROBU stays and the head follows the doll; ROBU turns when
//             the head has to look more than SEEK_HEAD_TURN_DEG aside, and drives after the doll
//             when it stays smaller than SEEK_RESUME_FILL of the view
//   PURSUE    (SEEK_PURSUE: in place of ALIGN, APPROACH and ARRIVED) the doll in view, followed continuously:
//             Follow Mickey keeps the head on it (it is told ROBU's heading, so the head stays on the doll
//             while ROBU turns), and ROBU turns and drives toward where the head looks: a spin when the doll
//             is more than SEEK_PURSUE_TURN_DEG aside, else a drive steered by the wheel balance until it is
//             SEEK_PURSUE_HOLD_CM away (on again beyond SEEK_PURSUE_GO_CM). Picked up and carried (Follow
//             Mickey's CARRIER), ROBU follows the person instead, further off. Around it: the sonar (it looks
//             where the head does), the map's walls and a stalled wheel stop the drive (then DETOUR); with the
//             head well aside (the sonar not looking ahead) ROBU drives slowly. Lost: turn toward where it was
//             going, then REACQUIRE
//   BACKOFF   there, the doll lost from view while right in front (too close, or too dark, to be
//             recognised): ROBU backs off SEEK_BACKOFF_CM, once, and looks again; seen then, it is
//             there (and after it only once it is clearly further)
// The doll's direction and size are smoothed over SEEK_FILTER_S and every reaction has a dead band
// and a hold time, so a close doll's jittering box does not shake ROBU.
#ifndef MICKEY_SEEKER_H
#define MICKEY_SEEKER_H
#define SEEK_HAS_PURSUE 1   // PURSUE and stalled()
#include "avoider.h"
#include "../motor/head_config.h"
#include "explore_map.h"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <functional>
#include <string>

static const unsigned SEEK_SEEN_MS      = 350;   // the doll counts as in view if seen this recently
static const int      SEEK_CONFIRM      = 3;     // ... and found for sure with this many sightings in a second
static const double   SEEK_ALIGN_DEG    = 15;    // stopped, the doll further aside than this: turn to it ...
static const double   SEEK_ALIGN_FAR_DEG = 25;   // ... this, further than SEEK_MID_CM: the drive steers out the
                                                 // rest (a spin turns at least ~20 degrees: small ones overshoot)
static const double   SEEK_STRAY_DEG    = 30;    // driving, further than this: stop and line up again
static const double   SEEK_STEER_DEG    = 3;     // one wheel balance step (5 PWM) per this many degrees aside
static const int      SEEK_STEER_MAX    = 6;     // ... at most (30 PWM: about 15 degrees a second; the lock
static const int      SEEK_STEER_MAX_CLOSE = 4;  //     holds the ratio), this close to the doll
static const double   SEEK_STEER_BAND_DEG = 3;   // driving, the doll this close to ahead: no steering ...
static const double   SEEK_STEER_BAND_CLOSE_DEG = 6;   // ... this, close to the doll (its box jitters more)
static const unsigned SEEK_STEER_STEP_MS = 120;  // the steering changes one balance step at most this often
static const double   SEEK_RETILT_DEG   = 13;    // driving, the doll this far above or below the picture's middle
static const int      SEEK_RETILT_N     = 2;     // (this many sightings running; one box is noisy):
static const double   SEEK_RETILT_LEAD_DEG = 4;  // stop and tilt the head to it (this much lower: it keeps sinking)
static const double   SEEK_FAR_CM       = 150;   // the doll further than this: SEEK_FAST_POWER
static const double   SEEK_MID_CM       = 80;    // ... than this: SEEK_MID_POWER; closer: SEEK_SLOW_POWER
static const int      SEEK_FAST_POWER   = 470;
static const int      SEEK_MID_POWER    = 445;
static const int      SEEK_SLOW_POWER   = 425;   // the wheels start at 360-380; carpet stalls below ~420
static const double   SEEK_ARRIVE_FILL  = 0.9;   // the doll's box this share of the view's width or height: there
// VERIFY (follow_target.h): there only if the general COCO model agrees it is the doll; a doll there but not
// verified within this long, or one seen near and never verified (doubted), is set aside: its place on the
// map is remembered for the session, and unverified sightings within SEEK_REJECT_CM (plus a share of their
// distance, for the size-distance's error) of it are ignored. Two false arrivals on ride 20261227_102818
// (an air purifier's grille from 33 cm, a foot)
static const unsigned SEEK_VERIFY_WAIT_MS = 3000;   // (1.5 s set aside the real doll in the dark on ride 20261227_135715)
static const double   SEEK_REJECT_CM    = 60;
static const double   SEEK_REJECT_SHARE = 0.25;
static const int      SEEK_REJECT_KEEP  = 8;
static const double   SEEK_CLOSE_CM     = 45;    // lost from view this close ...
static const double   SEEK_CLOSE_FILL   = 0.6;   // ... or this big: it is right in front: there
static const double   SEEK_RESUME_FILL  = 0.65;  // there, the doll smaller than this share of the view ...
static const unsigned SEEK_RESUME_MS    = 400;   // ... this long: after it again
static const double   SEEK_HEAD_TURN_DEG = 25;   // there, the head looking further aside than this ...
static const unsigned SEEK_HEAD_TURN_MS = 300;   // ... this long: ROBU turns to it
static const double   SEEK_MOVING_DEG_S = 20;    // ... or, the doll moving outward faster than this (degrees/s),
static const double   SEEK_MOVING_TURN_DEG = 15; //     further aside than this
static const double   SEEK_LEAD_S       = 0.5;   // turns aim where the moving doll will be this much later ...
static const double   SEEK_LEAD_MAX_DEG = 30;    // ... at most this much further
static const double   SEEK_FILTER_S     = 0.3;   // the doll's direction and size smoothed over this (jitter)
static const double   SEEK_VEL_FILTER_S = 0.4;   // its sideways speed smoothed over this
// the turn check (turn_check.h) needs the wheels and the head still 300 ms, and the picture another 200 ms to
// reach the remote: a rest ROBU would otherwise end sooner lasts this long when the turn check would use the
// picture (still_wanted; rc_remote3 sets it only with ROBU_STILL_HOLD=1: in the simulator the waits cost more than
// they gained). On ride 20261227_102818 only 19% of spins and 7% of drives got a still picture checked
static const unsigned SEEK_STILL_HOLD_MS = 600;
static const unsigned SEEK_VIDEO_LAG_MS = 250;   // after ROBU and the head stop: a frame from then has been analysed
// ... but one already followed (PURSUE), its distance now over that, is followed on up to this (ride 20261228_084222:
// Mickey in plain view at 461-470 cm for 26 s, ROBU still: not believed, yet not lost either, so nothing was done)
static double         SEEK_KEEP_DIST_CM = 600;
static const double   SEEK_MAX_DIST_CM  = 450;   // a "doll" further than this (a few pixels high) is not believed
static const double   SEEK_MAX_HEIGHT_CM = 120;  // ... nor one higher than this over the floor (on the floor or
                                                 // in a hand; the wall's round figure looks like a teddy bear)
static const double   SEEK_STOP_CM      = 15;    // ROBU stops by itself on a reading under this (head ahead)
static const double   SEEK_BLOCK_CM     = 50;    // a reading under this ...
static const double   SEEK_BLOCK_MARGIN_CM = 25; // ... and this much short of the doll's distance: in the way
static const unsigned SEEK_LOST_MS      = 400;   // driving, the doll unseen this long: stop ...
static const unsigned SEEK_LOST_FAR_MS  = 600;   // ... this, further than SEEK_FAR_CM (a small box comes and goes;
                                                 // not longer: ROBU drives blind meanwhile)
static const double   SEEK_BLIND_FAR_CM = 300;   // ... further than this, lost straight ahead: drive on this far
static const double   SEEK_BLIND_CM     = 100;   //     (this long at most) before stopping to find it: a far box
static const unsigned SEEK_BLIND_MS     = 3000;  //     comes and goes, and closer it is surer
static const unsigned SEEK_ARRIVED_LOST_MS = 400;    // there, unseen this long: it left at a side (or moving
static const double   SEEK_EXIT_SIDE_DEG = 20;   //   out that way): ROBU turns after it at once; else REACQUIRE
static const unsigned SEEK_TURN_TO_LOST_MS = 1500;   // the head not finding it this long: ROBU turns ...
static const double   SEEK_LOST_SIDE_DEG = 80;   // ... if it went further aside than this (LOOK reaches ~95)
static const unsigned SEEK_REACQUIRE_MS = 1500;  // Follow Mickey's head searching near where the doll went
                                                 // this long, not finding it: LOOK, from that side
static const double   SEEK_OVERSHOOT_DEG = 6;    // a spin turns this much more than asked, to start with
static const double   SEEK_OVERSHOOT_MAX_DEG = 30;   // (learned from each turn, each way: small spins;
                                                 // on tile right turns needed more than 20)
                                                 // overshoot most, never reaching the speed RCBot3's
                                                 // coasting estimate is for)
static const double   SEEK_SPIN_DEG     = 180;   // not seen all round the head's reach: turn round, once,
static const double   SEEK_SPIN_ROOM_CM = 30;    // toward the side LOOK's sensor found more room (the front
                                                 // sweeps round); under this both sides: back off first
static const int      SEEK_SCAN_N       = 4;
static const int      SEEK_SCAN_PAN[SEEK_SCAN_N] = {look_pan(20), look_pan(67), look_pan(113), look_pan(160)};   // 47 apart: the view is 50 wide
static const int      SEEK_SCAN_TILT    = aim_tilt(10.5);   // the camera's axis 10.5 degrees down (head_config.h): the
                                                 // floor from 20 cm; a floor doll's middle is level with the camera
static const unsigned SEEK_DWELL_MS     = 700;   // each position looked at this long once the head is there
                                                 // (the video's delay, detection, three sightings)
// PICKED UP (ride 20261228_203652: 11 of 20 losses that led to a LOOK began with Mickey up or carried, and every LOOK saw
// the floor only): lost while off the floor (his middle over SEEK_UP_CM, or a person carrying him followed), the LOOKs of
// the next SEEK_UP_MS look higher: one row at SEEK_UP_MID_TILT, or first a row at SEEK_UP_TILT (22-60 degrees up: hands
// from 0.4 to 1.7 m away; SEEK_SCAN_TILT shows them from ~4.5 m on) from the side he left on, then the floor's row back
static int            SEEK_UP_LOOK      = 2;     // 0: as before; 1: every LOOK one row, at SEEK_UP_MID_TILT; 2: and every second LOOK both
                                                 // rows (seek_sim: both rows every LOOK, or in the first, tracked him less)
static int            SEEK_UP_MID_TILT  = aim_tilt(-15.5);    // one row, no slower: 3.5 degrees down to 34.5 up: hands from ~1 m, a floor doll from ~2 m
static const double   SEEK_UP_CM        = 40;
static const int      SEEK_UP_N         = 2;     // (this many sightings running, up or down again: one box is noisy)
static const unsigned SEEK_UP_MS        = 60000;
static int            SEEK_UP_TILT      = aim_tilt(-41.5);
static const unsigned SEEK_UP_ROW_MS    = 150;   // the head's move between the rows, on top of the dwell
static const unsigned SEEK_LOOK_MAX_MS  = 6000;  // a LOOK at most this long (the head not getting there)
static const int      SEEK_ROAM_POWER   = 450;   // roaming: obstacle avoidance's top power (it uses 490)
static const unsigned SEEK_ROAM_LOOK_MS = 15000;   // an exploring leg: this long, then a LOOK (~4 s) ...
static const unsigned SEEK_LONG_LEG_MS  = 20000;   // ... this, toward long room (SEEK_ROOM_LONG_CM)
static const unsigned SEEK_SHORT_LEG_MS = 10000;   // ... this, toward little room or unknown
static const int      SEEK_BIN_DEG      = 10;      // the map of looked-at directions: bins this wide
static const double   SEEK_VIEW_HALF_DEG = 25;     // the camera sees this far either side of its axis
static const double   SEEK_REAR_STALE_S = 30;      // behind not looked at this long: turn round first
static const double   SEEK_STALE_MAX_S  = 300;     // a direction's staleness counts up to this
static const double   SEEK_ROOM_LONG_CM = 200;     // this much room (or no echo) a way: worth exploring
static const double   SEEK_ROOM_MID_CM  = 120;
static const double   SEEK_ROOM_BLOCKED_CM = 50;   // less: not that way
static const unsigned SEEK_ROOM_KEEP_MS = 90000;   // a room reading counts this long (ROBU moves on)
static const unsigned SEEK_NO_DRIVE_MS  = 10000;   // obstacle avoidance stopped: LOOK from here this long, then try again
static const int      SEEK_HINT_N       = 3;     // hints (a far box shaped like the doll, too unsure or too far
static const unsigned SEEK_HINT_MS      = 2000;  // to believe): this many within this long, this close together
static const double   SEEK_HINT_DEG     = 6;     // (world direction): drive closer to look ...
static const double   SEEK_HINT_KEEP_CM = 250;   // ... to about this far from it, ...
static const double   SEEK_HINT_MIN_CM  = 100;   // ... at least this far and
static const double   SEEK_HINT_MAX_CM  = 250;   // at most this far, then LOOK
static const int      SEEK_HINT_TRIES   = 3;     // at most this many times toward one direction (not getting
static const int      SEEK_HINT_MAX_TRIES = 6;   // SEEK_HINT_CLOSER_CM closer each time; this many in all) ...
static const double   SEEK_HINT_CLOSER_CM = 50;
static const double   SEEK_HINT_SAME_DEG = 20;   // (this close) ...
static const unsigned SEEK_HINT_FORGET_MS = 60000;   // ... within this long: something else that looks like it
static const double   SEEK_HINT_STOP_CM = 35;    // driving closer: ROBU stops by itself on a reading under this
static const double   SEEK_MAP_STOP_CM  = 45;    // driving toward floor not seen yet: on this (more room for a spin)
static const unsigned SEEK_HINT_GO_MS   = 9000;  // ... and the drive ends after this long at most
static const double   SEEK_COAST_TURN_SHARE = 0.5;   // the wheels coasting unequally after a straight drive (left
                                                   // 30 edges, right 11): the encoders say a turn of up to 40
                                                   // degrees, the video about half that (5 drives, 2026-12-26)
static const double   SEEK_MAP_BUMP_CM  = 30;    // a wall on the floor map this close ahead stops a straight drive
// ... but on a leg toward floor not seen yet, only within the leg (plus this): the leg's way was planned clear,
// and a wall just past its end stopped every leg at once (ride 20261227_102818: 23 such stops, one pocket
// looping, the goal just past a thin wall on the map). A leg stopped so within SEEK_MAP_BUMP_SHORT_CM twice
// running sets its goal's floor aside (SEEK_MAP_ASIDE_CM round it) for SEEK_MAP_ASIDE_MS
static const double   SEEK_MAP_BUMP_PAST_CM = 10;
static const double   SEEK_MAP_BUMP_SHORT_CM = 25;
static const double   SEEK_MAP_ASIDE_CM = 60;
static const unsigned SEEK_MAP_ASIDE_MS = 60000;
// the floor camera (rc_remote3: as obstacle avoidance gets it, from a head held level and still): onto the floor map
// at most every SEEK_FLOOR_MAP_MS (SEEK_FLOOR_MAP), and a straight leg stops short of what it shows in ROBU's way
// (SEEK_CAM_STOP): room under SEEK_CAM_STOP_CM + SEEK_CAM_REACT_S x speed, in a corridor SEEK_CAM_HALF_CM either side.
// Ride 20261227_115203: the sonar missed the aquarium stand's legs and walls met at a slant, and ROBU drove into them.
// Two views running must agree (a flat edge on the floor shows in one), and on a leg only what is before its end counts.
// (Not const: seek_sim tries them off)
static bool           SEEK_FLOOR_MAP    = true;
static bool           SEEK_CAM_STOP     = true;
static const unsigned SEEK_FLOOR_MAP_MS = 300;
static const double   SEEK_CAM_STOP_CM  = 22;
static const double   SEEK_CAM_REACT_S  = 0.35;
static const double   SEEK_CAM_HALF_CM  = 16;
static const double   SEEK_CAM_LAG_S    = 0.3;   // the frame's age when analysed: ROBU has come closer since
static const unsigned SEEK_CAM_FRESH_MS = 400;
// a goal on the floor map is kept over legs (SEEK_GOAL_COMMIT) until ROBU is within SEEK_GOAL_NEAR_CM of it, it is seen,
// a leg toward it is stopped by the map's bumper, or after SEEK_GOAL_LEGS legs; else each leg's end gives its goal up.
// Off: in seek_sim it found less (69/240 door runs, 99 without): the encoders drift, and a far goal kept is chased on a
// map that has turned under it
static bool           SEEK_GOAL_COMMIT  = false;
// PURSUE (see above); false: ALIGN, APPROACH and ARRIVED as before (simulator SIM_PURSUE=0)
static bool           SEEK_PURSUE       = true;
// a LOOK at the end of an exploring leg leaves out the pans that would show fewer than this many cells not seen yet
// (0: always all four)
static int            SEEK_LOOK_NEW     = 3;   // (seek_sim, 1584 runs: found 1010, all four pans always 993: no more, a little sooner)
static bool           SEEK_LOOK_ASIDE   = true;   // a look-only goal still unseen after the look: set aside (simulator knob)
static const double   SEEK_PURSUE_TURN_DEG = 8;     // near and still, the doll further aside than this (in the picture) ...
static const unsigned SEEK_PURSUE_TURN_MS = 200;    // ... this long: ROBU spins toward it (the head stays on it)
static const double   SEEK_PURSUE_AHEAD_DEG = 8;    // ROBU drives only with the doll within this of the picture's middle
static const double   SEEK_PURSUE_GO_CM = 85, SEEK_PURSUE_HOLD_CM = 65;   // drive beyond GO, until HOLD (close: the doll large in the picture)
static const double   SEEK_PURSUE_CARRIER_GO_CM = 130, SEEK_PURSUE_CARRIER_HOLD_CM = 100;   // a person: further off
// HELD UP: the doll's distance is along the line of sight; ROBU drives on the floor (ride 20261229_230821 at 517 s: the doll at
// a hand's height still 113 cm off, ROBU 85 cm from the feet and driving on, to 9 cm; 20261230_115929: lost four times
// within 1 m, 48-73 degrees up). So: its distance along the floor, and off the floor (over SEEK_UP_CM) kept as far
// off as a person (CARRIER_GO, CARRIER_HOLD)
static bool           SEEK_FLOOR_DIST = true;
static const double   SEEK_UP_KEEP_CM = 10;      // held up till this much lower than SEEK_UP_CM
// close to the doll, the sonar level and ahead reading at least to where the way is checked: no wall there, whatever
// the map says (20261230_115929: "walls" 12 and 22 cm ahead, the sonar 54 and 45 cm, the doll in view at 70)
static bool           SEEK_SONAR_PAST = true;
static const double   SEEK_SONAR_PAST_CM = 5;    // ... this much short of it will do
static const double   SEEK_SONAR_PAST_NEAR_CM = 100;   // ... only with the doll in view and this near (further off: the map's walls count)
static const unsigned SEEK_PURSUE_BLIND_MS = 500;   // the doll unseen this long: no driving (turning still)
static unsigned       SEEK_PURSUE_MAP_RECENT_MS = 30000;   // following the doll: only map walls put there this recently
// Ride 20261230_154055, 31 losses, 197 s:
// DETOUR_QUICK: going round something Mickey was often in view (15 losses, 66 s) and ignored for 5 s: now, seen for sure and
// nothing in the way to it on the map, ROBU goes after it (once in SEEK_PURSUE_DETOUR_AGAIN_MS). (Remembering its place
// meanwhile and choosing the way round toward it: no better in the simulator, among table legs neither)
static bool           SEEK_DETOUR_QUICK = true;
static const double   SEEK_DETOUR_PAST_CM = 30;      // (FAR_ON) past what was in the way: driven this far ...
static const double   SEEK_DETOUR_CLEAR_CM = 40;     // ... and no wall on the map this far toward it
// UP_BACK: Mickey held high close by, about to leave the top of what the head can see (4 losses, 58 s): ROBU backs off, a
// step at a time, only over floor the map knows to be free (nothing looks behind), at most UP_BACK_N steps running
static bool           SEEK_UP_BACK = true;
static const double   SEEK_UP_BACK_DEG = 55;         // this far above level ...
static const double   SEEK_UP_BACK_CM = 80;          // ... and nearer than this along the floor
static const double   SEEK_UP_BACK_STEP_CM = 15;
static const int      SEEK_UP_BACK_N = 3;
static const unsigned SEEK_UP_BACK_MS = 300;         // so for this long
// FAR_ON: something like Mickey far off, and something in the way to it (3 losses, 57 s): round it, then on to that place,
// FAR_TRIES times at most
static bool           SEEK_FAR_ON = true;
static const int      SEEK_FAR_TRIES = 2;
// a wall on the map at a side and the sonar clear ahead: ROBU stops and the head looks at that side (ride
// 20261228_084853: the walls were Mickey itself, a person, echoes put down wrongly; each cost a DETOUR of 5-10 s and
// twice the person). Nothing within GLANCE_CLEAR_CM there: the wall is taken off the map and ROBU goes on
static bool           SEEK_PURSUE_GLANCE = true;
static double         SEEK_GLANCE_DEG = 55;      // that far aside (a wall alongside is still heard, not glanced off)
static double         SEEK_GLANCE_CLEAR_CM = 30;
static const int      SEEK_GLANCE_READS = 3;     // this many readings, the nearest counts
static const unsigned SEEK_GLANCE_MAX_MS = 1200; // no answer in this: round it
// ... and also in place of a DETOUR for what was close lately at a side (obs_lanes), Mickey or the person in view: a look
// first (ride 20261228_151530: 7 DETOURs for map walls, the sonar clear in 5)
static bool           SEEK_GLANCE_FIRST = true;
static const unsigned SEEK_GLANCE_SEEN_MS = 1500;
// looked at so many times from one spot and nothing there: on after Mickey, slowly (the sonar ahead still stops it),
// whatever the map says (ride 20261230_144156: right, left, right... for 44 s)
static int            SEEK_GLANCE_ROUNDS = 2;    // (0: look again, for ever; not const: seek_sim)
static const double   SEEK_GLANCE_SPOT_CM = 30;
static const unsigned SEEK_GLANCE_SPOT_MS = 20000;   // since the last look
// the body turning to the doll found with the head turned: the doll out of the picture meanwhile is not lost until this
// long after the turn
static bool           SEEK_TURN_GRACE = true;
static const unsigned SEEK_TURN_GRACE_MS = 900;
static bool           SEEK_PURSUE_SONAR_FREE = false;   // following the doll, the sonar clear: only map walls within SEEK_PURSUE_VEER_CM
static const double   SEEK_PURSUE_NEAR_CLEAR_CM = 20;   // the bumper stops this far short of the doll
static const double   SEEK_PURSUE_BUMP_CLEAR_CM = 40;   // the map's bumper ignores walls this near the doll
static const int      SEEK_PURSUE_VEER = 4;          // a wall on the map at one side just ahead: veer this many balance steps,
static const double   SEEK_PURSUE_VEER_CM = 18;      // unless it is this close (then DETOUR)
static const unsigned SEEK_PURSUE_DETOUR_MS = 1500;  // a DETOUR from PURSUE ends on the verified doll after this
static const unsigned SEEK_PURSUE_DETOUR_AGAIN_MS = 20000;   // ... unless one did within this (then SEEK_DETOUR_MIN_MS)
static const unsigned SEEK_STALL_MS = 3000;          // a stalled wheel acted on at most this often
// carried off, ROBU still: the head follows the person, ROBU turns only past CHASE_TURN (ride 20261228_000545: held
// straight ahead, the head let them out of the picture within half a second)
static bool           SEEK_PURSUE_HEAD_CHASE = true;
static double         SEEK_PURSUE_CHASE_TURN_DEG = 25;
static const unsigned SEEK_PURSUE_REACQUIRE_MS = 3000;
static const unsigned SEEK_PURSUE_MOTION_MS = 300;
static const unsigned SEEK_PURSUE_SETTLE_MS = 350;   // after a spin or a stop: still this long, and a sighting taken since
static const double   SEEK_PURSUE_AHEAD_SLACK_DEG = 6;   // driving: stop once the doll is AHEAD + this aside
static const double   SEEK_OBS_CM = 35;          // the sonar under this: a point to keep clear of (a while)
static const unsigned SEEK_OBS_MS = 20000;       // kept this long
static const int      SEEK_OBS_N = 24;           // the last this many
static const double   SEEK_OBS_AHEAD_CM = 45;    // following the doll: none this far ahead, across ROBU's width
static const double   SEEK_OBS_HALF_CM = 15;     //   (half its width, and some)
static const double   SEEK_OBS_MID_CM = 5;       //   (its middle lane)
static const unsigned SEEK_PURSUE_HEAD_MS = 150;
static const double   SEEK_PURSUE_STEER_BAND_DEG = 2;   // driving after the doll: steered toward the picture's middle past this
static const double   SEEK_PURSUE_STEER_DEG = 2;        // ... one balance step per this many degrees   // the head straight ahead this long before ROBU moves
static const unsigned SEEK_PURSUE_UNSEEN_MS = 700;   // still, the doll not in the picture this long: turn to where it is reckoned
static const unsigned SEEK_PURSUE_RECKON_MS = 30000; // gone round something: back toward where the doll was reckoned, if this recent   // driving and stopping alternate no faster than this   // lost while following: the head searches this long first
static const double   SEEK_SONAR_TILT_MAX = aim_tilt(11.5);      // the head tilted down further: the sonar hears the floor
// tilted up further than this it hears the person, table tops, things on shelves: no walls on the floor map from that (ride
// 20261228_091822: 22% of the readings put there; 3 of 4 false walls traced). Driving with the head up, a level
// look for SEEK_LEVEL_MS every SEEK_LEVEL_EVERY_MS (0: never; seek_sim: no better following, no fewer bumps)
static double         SEEK_SONAR_TILT_MIN = aim_tilt(-10.5);
static unsigned       SEEK_LEVEL_EVERY_MS = 0;
static const unsigned SEEK_LEVEL_MS = 300;
static int            SEEK_LOOKS_HERE = 3;           // looks at unseen floor from one place: then somewhere else (0: no limit)
static const int      SEEK_GOAL_LEGS    = 4;
static const double   SEEK_GOAL_NEAR_CM = 100;
static const double   SEEK_MOVED_DEG    = 8;     // there, the doll's direction moving this much ...
static const unsigned SEEK_MOVED_MS     = 800;   // ... within this long before it left the view (or its size
static const double   SEEK_MOVED_FILL   = 1.6;   // changing this many times): carried away, not too close
static const unsigned SEEK_ESCAPE_MS    = 60000; // exploring this long all within ...
static const double   SEEK_ESCAPE_BOX_CM = 100;  // ... a square this wide: boxed in; back to where LOOK found
static const double   SEEK_ESCAPE_FROM_CM = 150; // this much room, at least this far away
static const unsigned SEEK_DRIVE_VIEW_MS = 300;  // driving with the head ahead: the floor ahead looked at this often
static const unsigned SEEK_ROAM_MIN_MS  = 1000;  // roaming at least this long before a sighting counts
static const unsigned SEEK_DETOUR_MIN_MS = 5000; // going round something at least this long ...
static const unsigned SEEK_DETOUR_MAX_MS = 12000;// ... and at most this long
static const unsigned SEEK_VIDEO_MS     = 1500;  // no view of the doll (found or not) this long: wait, stopped
static const int      SEEK_TILT_MAX     = LOOK_DOWN_MAX;   // (motor/head_config.h)
static const double   SEEK_BACKOFF_CM   = 12;    // there and the doll lost from view (too close to be recognised):
static const int      SEEK_BACKOFF_POWER = 430;  // back off this far, slowly, once, and look again
static const double   SEEK_BACKED_FILL  = 0.35;  // backed off: in view this big (or this near) counts as there,
static const double   SEEK_BACKED_CM    = 60;    // and after it again only once smaller than this

// what the camera shows of the doll, from the main loop's Follow Mickey (remote's clock)
struct DollView {
    unsigned at = 0;          // when (0: never)
    bool seen = false;        // seen within SEEK_SEEN_MS
    int count = 0;            // sightings in the last second
    double dist = -1;         // cm from its size, -1 unknown
    double fill = 0;          // its box's share of the view (the larger of width and height)
    bool cut = false;         // the view cuts its box on two opposite sides: it overfills the view
    double head_pan = 90, head_tilt = 90;   // where Follow Mickey aims the head
    unsigned passes = 0;      // Follow Mickey's whole searches so far
    unsigned meas_t = 0;      // the last sighting as measured: its frame's time, the doll's direction
    double meas_pan = 90, meas_tilt = 90;   // (servo degrees; pan larger = ROBU's left, tilt larger = down)
    unsigned hint_t = 0;      // the last far box shaped like the doll but too unsure to follow: its frame's
    double hint_pan = 90, hint_dist = -1;   // time, direction (servo pan) and distance (FollowTarget::last_hint)
    bool verified = false;    // the track is the doll by the general model too (FollowTarget::verified)
    bool doubted = false;     // seen near, never verified (FollowTarget::doubted)
    bool rejected = false;    // the track was set aside (FollowTarget::rejected)
    bool track_ok = false;    // Follow Mickey's prediction of the doll's direction now (FollowTarget::track_pan),
    double track_pan = 90;    // ROBU's turns taken out (servo pan)
    bool carrier = false;     // a person carrying the doll followed (FollowTarget::carrier): their direction, distance
    double carrier_pan = 90, carrier_dist = -1;
};

class MickeySeeker {
public:
    // ROBU's present step (ROBU3B), as Avoider's, plus the head's tilt and the straight lock
    int dir = 0, speed = 0, balance = 0, pan = 90, tilt = 90, goal = 1, coast_ms = 0;
    double limit_edges = 0, stop_cm = 0;
    bool lock = false;
    bool loose_stop = false;   // ROBU's sonar stop with the head roughly ahead, moving or not
    unsigned search_req = 0;   // changed: Follow Mickey should start a fresh search from the head
    unsigned reject_req = 0;   // changed: Follow Mickey should set its track aside (FollowTarget::reject)
    int rejects() const { return reject_n_ < SEEK_REJECT_KEEP ? reject_n_ : SEEK_REJECT_KEEP; }   // places set aside
    std::function<void(const char*)> log;
    // the turn check would match a still picture from this pose (heading, x, y, head pan): rests hold for it
    std::function<bool(double, double, double, double)> still_wanted;

    explicit MickeySeeker(Avoider& av) : av_(av) {}
    bool on() const { return st_ != OFF; }
    // for the panel: 0 off, then the phases below
    int code() const {
        if (st_ == PURSUE) return pursue_near_ ? (int)ARRIVED : pursue_carrier_ ? 12 : (int)APPROACH;
        return st_ == OFF ? 0 : waiting_ ? 11 : st_ == HINTGO ? (int)ROAM : (int)st_;
    }
    static const char* text(int c) {
        static const char* T[13] = {"off", "stopping / head turning", "looking around", "turning round to look",
                                    "turning to Mickey", "driving to Mickey",
                                    "Mickey out of view: finding it", "with Mickey", "roaming",
                                    "going round an obstacle", "backing off to see Mickey", "waiting for video",
                                    "following the person carrying Mickey"};
        return c >= 0 && c < 13 ? T[c] : "";
    }
    // RCBot3's stalled wheels (ROBU3T: bit 1 left, 2 right; powered, no encoder edges for its STALL_MS)
    void stalled(int bits, unsigned now) {
        if (!bits || dir != 1 || now - stall_at_ < SEEK_STALL_MS) return;
        if (st_ != PURSUE && st_ != APPROACH && st_ != HINTGO) return;   // (obstacle avoidance: its own way)
        stall_at_ = now;
        say("the wheels stalled: something in the way; backing off, then going round it\n");
        map_.sonar(x_, y_, heading_, 14);   // on the map just ahead
        obstacle_at(heading_, 14, now);
        stall_detour_ = true;
        backed_off_ = true;
        rest(N_BACKOFF, now, st_ != PURSUE);   // (PURSUE: the head stays Follow Mickey's)
    }
    // the head is this one's to aim (pan, tilt); else Follow Mickey's
    bool owns_head() const { return head_mine_; }
    // the lowest Follow Mickey may tilt the head (larger = down): driving after a doll on the floor, no lower than
    // SEEK_SONAR_TILT_MAX, so the sensor on the head looks ahead and not at the floor (the doll a little below the
    // middle of the picture then)
    double follow_tilt_max(double tilt_max) const {
        bool far = last_dist_ < 0 || last_dist_ > SEEK_PURSUE_GO_CM;
        return st_ == PURSUE && far && !pursue_carrier_ ? std::min(tilt_max, SEEK_SONAR_TILT_MAX) : tilt_max;
    }
    double heading() const { return heading_; }   // ROBU's encoder heading (degrees, left +; for the ride log)
    double pos_x() const { return x_; }           // ROBU's place on the map (cm, from the encoders)
    double pos_y() const { return y_; }
    // how long the wheels have been still (ms; for the turn check's still pictures)
    unsigned wheels_still_ms(unsigned now) const { return now - last_edge_; }
    // the turn check (turn_check.h): the camera says ROBU's heading is off by -d degrees
    void correct_heading(double d) { heading_ += d; }
    // the floor camera's distances from a head held level and still: per strip, ang (degrees from the camera's axis,
    // left +) and rng (cm along the floor to the nearest thing on it, -1 none seen)
    void camera_floor(unsigned now, double head_pan, const double* ang, const double* rng, int n) {
        if (st_ == OFF || n <= 0) return;
        bool turning = (motion_ == 2 || motion_ == 3 || motion_ == 4) && now - last_edge_ < 150;
        if (turning) return;
        if (SEEK_FLOOR_MAP && now - floor_map_at_ >= SEEK_FLOOR_MAP_MS) {
            floor_map_at_ = now;
            map_.camera(x_, y_, heading_ + head_pan - 90, ang, rng, n);
        }
        if (fabs(head_pan - 90) >= 2) return;
        double room = 1e9;   // ahead, in ROBU's way
        for (int i = 0; i < n; i++) {
            if (rng[i] <= 0) continue;
            double off = ang[i] * M_PI / 180;
            if (rng[i] * fabs(sin(off)) >= SEEK_CAM_HALF_CM) continue;
            room = std::min(room, rng[i] * cos(off));
        }
        cam_near_n_ = room < 1e8 && fabs(room - cam_room_) < 15 ? cam_near_n_ + 1 : (room < 1e8 ? 1 : 0);   // views running that agree
        cam_room_ = room;
        cam_room_t_ = now ? now : 1;
    }
    const ExploreMap& floor_map() const { return map_; }
    // the map as a picture (px x px, BGR): what has been looked at, ROBU, the goal, the doll
    void draw_map(cv::Mat& img, int px, unsigned now) const {
        map_.render(img, px, x_, y_, heading_, now, plan_.ok ? &plan_ : nullptr, doll_known_, doll_x_, doll_y_);
    }
    // ROBU not turning or driving (Follow Mickey's stuck-camera check is only right then)
    bool body_still() const { return st_ == LOOK || st_ == ARRIVED || st_ == REACQUIRE; }   // (PURSUE: a doll moving close up fools it)
    void view(const DollView& in) {
        DollView v = in;
        // hints, taken while the heading is steady (a turn would smear their direction)
        bool steady = st_ == LOOK || st_ == REACQUIRE || st_ == APPROACH || st_ == HINTGO || (st_ == ROAM && av_.dir <= 1);
        if (v.seen && !v.verified && (v.rejected || rejected_at(heading_ + v.meas_pan - 90, v.dist > 0 ? v.dist : 20)))
            v.seen = v.track_ok = false;   // set aside (VERIFY): not the doll
        if (steady && v.hint_t && v.hint_t != v_.hint_t && !rejected_at(heading_ + v.hint_pan - 90, v.hint_dist))
            add_hint(heading_ + v.hint_pan - 90, v.hint_dist, v.at);
        if (v.dist > (st_ == PURSUE ? SEEK_KEEP_DIST_CM : SEEK_MAX_DIST_CM)) {   // too small to be believed: perhaps the doll, far
            if (steady && v.seen && v.meas_t && v.meas_t != v_.meas_t) add_hint(heading_ + v.meas_pan - 90, v.dist, v.at);
            v.seen = v.track_ok = false;   // (lost, then: found again or gone closer to as a hint)
        }
        bool new_sighting = v.meas_t != v_.meas_t && v.seen;
        v_ = v;
        if (new_sighting && v.meas_t) {
            sights_[sight_n_++ % SEEK_SIGHTS] = {v.meas_t, v.meas_pan, v.meas_tilt, v.fill};
            if (v.dist > 0 && st_ != SPIN && st_ != ALIGN) {   // where it is on the map
                double a = (heading_ + v.meas_pan - 90) * M_PI / 180;
                doll_x_ = x_ + v.dist * cos(a);
                doll_y_ = y_ + v.dist * sin(a);
                doll_known_ = true;
                if (v.verified)   // the doll there after all: no longer set aside
                    for (int i = 0; i < rejects(); i++)
                        if (hypot(doll_x_ - rejects_[i].x, doll_y_ - rejects_[i].y) < SEEK_REJECT_CM + SEEK_REJECT_SHARE * v.dist)
                            rejects_[i].x = rejects_[i].y = 1e9;
            }
        }
        note_up(v, new_sighting);
        if (v.seen) {
            last_seen_ = v.at;
            seen_mm_ = odo_mm_;
            last_fill_ = v.fill;
            if (v.dist > 0) last_dist_ = v.dist;
            else if (v.cut) last_dist_ = 0;   // overfilling: right there
        }
        // smoothed, from the measured sightings: the body is steered from these (not while a turn to
        // the doll is under way: its direction is corrected by the turn once ROBU is still)
        if (new_sighting && v.meas_t && !spin_check_) {
            double b = v.meas_pan - 90;
            last_b_ = b;
            if (!filt_ok_ || v.meas_t - filt_at_ > 500) { bf_ = b; ff_ = v.fill; bvel_ = 0; filt_ok_ = true; }
            else {
                double dt = (v.meas_t - filt_at_) / 1000.0;
                double a = 1 - exp(-dt / SEEK_FILTER_S), av = 1 - exp(-dt / SEEK_VEL_FILTER_S);
                double prev = bf_;
                bf_ += a * (b - bf_);
                ff_ += a * (v.fill - ff_);
                if (dt > 0) bvel_ += av * ((bf_ - prev) / dt - bvel_);   // degrees a second (left +)
            }
            filt_at_ = v.meas_t;
        }
    }
    void start(unsigned now, unsigned rms) {
        rms_ = rms;
        say("on (LT again: off)\n");
        rotated_ = false;
        backed_off_ = false;
        spin_backed_ = false;
        explore_turn_ = false;
        hint_leg_ = map_leg_ = map_look_ = false;
        hint_n_ = 0;
        map_.clear();
        x_ = y_ = 0;
        glance_rounds_ = 0;
        far_ = false;
        up_back_n_ = 0;
        up_back_t_ = 0;
        pursue_xy_t_ = 0;
        plan_ = ExploreMap::Plan();
        crumbs_.clear();
        escaped_at_ = 0;
        doll_known_ = false;
        reject_n_ = 0;
        verify_wait_ = rejected_t_ = 0;
        bump_n_ = 0;
        leg_bumped_ = false;
        sight_n_ = 0;
        for (auto& c : chased_) c.n = c.all = 0;
        no_drive_until_ = 0;
        std::fill(seen_at_, seen_at_ + SEEK_BINS, 0u);
        std::fill(room_at_, room_at_ + SEEK_BINS, 0u);
        waiting_ = false;
        last_seen_ = 0;
        last_dist_ = -1;
        last_fill_ = 0;
        filt_ok_ = false;
        spin_check_ = false;
        up_at_ = 0;
        up_n_ = down_n_ = 0;
        begin_look(now);
    }
    void stop(const char* why) {
        if (st_ == OFF) return;
        if (av_.on()) av_.stop("Find Mickey off");
        av_.max_power = AUTO_MAX_POWER;   // as obstacle avoidance (RT) wants it
        av_.head_still_moving = false;
        av_.locked = false;
        say("off: %s\n", why);
        st_ = OFF;
        dir = 0;
        lock = false;
        loose_stop = false;
        head_mine_ = false;
    }
    // ROBU ended step g by itself: why 1 its edge limit, 2 something close ahead
    void robu_done(int g, int why, unsigned now, unsigned rms) {
        if (g != goal) return;
        switch (st_) {
        case ROAM: case DETOUR: av_.robu_done(av_.goal, why, rms); break;
        case ALIGN: if (explore_turn_) explored(now); else aligned(now); break;
        case SPIN: rest(N_LOOK, now, true); break;
        case BACKOFF:
            if (stall_detour_) { stall_detour_ = false; rest(N_DETOUR, now); detour_pursuit_ = true; }
            else rest(N_DECIDE, now, true);
            break;
        case PURSUE:
            if (why == 1) {   // a spin (or a drive) done: on from here, once still and seen afresh
                if (pursue_spin_) {   // how far it really went: the overshoot learned (as rested() does)
                    double turned = heading_ - spin_from_;
                    int side = turn_deg_ > 0;
                    if (turned * turn_deg_ > 0) {
                        double ex = fabs(turned) - spin_asked_;
                        over_[side] = 0.75 * over_[side] + 0.25 * ex;
                        over_[side] = over_[side] < 0 ? 0 : over_[side] > SEEK_OVERSHOOT_MAX_DEG ? SEEK_OVERSHOOT_MAX_DEG : over_[side];
                    }
                }
                if (pursue_spin_) spin_end_ = now ? now : 1;
                pursue_spin_ = false;
                settle_t_ = now;
                dir = 0;
                goal++;
            } else if (close(now) || pursue_carrier_) {   // the doll (or the person) itself: hold
                dir = 0;
                goal++;
                drive_on_ = false;
                settle_t_ = now;
            } else {
                say("something close ahead (Mickey %.0f cm away): going round it\n", pursue_d_);
                detour_pursuit_ = true;
                rest(N_DETOUR, now);
            }
            break;
        case HINTGO:
            if (why == 1) rest(N_LOOK, now);
            else { say("something close ahead: going round it\n"); rest(N_DETOUR, now); }
            break;
        case APPROACH:
            if (why == 1) rest(N_DECIDE, now, true);
            else if (close(now)) arrive(now, "stopped by its sensor");
            else {
                say("something close ahead (the doll is %.0f cm away): going round it\n", last_dist_);
                rest(N_DETOUR, now);
            }
            break;
        default: break;
        }
    }
    // each telemetry: rms ROBU's clock; fresh a new sonar reading cm (pinged at ping_t); el, er the
    // encoders; head the head's pan; motor_dir the direction the motors run in
    void step(unsigned now, unsigned rms, bool fresh, double cm, unsigned ping_t, long el, long er,
              double head, int motor_dir) {
        rms_ = rms;
        double head_before = hp_;
        hp_ = head;
        map_.tick(now);
        {
            double to = 1e9, far = 0;
            if (st_ != DETOUR || !detour_to(now, to, far)) to = 1e9;
            av_.want_deg = to;
        }
        av_.step(rms, fresh, cm, ping_t, el, er, head, motor_dir);   // also keeps its odometry going
        odometry(now, el, er, motor_dir);
        if (st_ == OFF) return;
        // the map: each reading with the head still and ROBU not turning; the floor ahead while driving
        bool turning = (motion_ == 2 || motion_ == 3) && now - last_edge_ < 150;
        bool on_target = st_ == PURSUE && pursue_d_ > 0 && fabs(cm - pursue_d_) < 30 + 0.2 * pursue_d_;   // the doll or its carrier
        // the sensor is on the head: tilted down, it hears the floor (ride 20261227_160612: at tilt 99-101 its median
        // reading was 40 cm): no walls, nothing in the way, from those readings
        bool level = head_tilt() <= SEEK_SONAR_TILT_MAX;
        sonar_ok_ = fresh && level;
        bool up = head_tilt() < SEEK_SONAR_TILT_MIN;   // (what it hears then may stand on a table)
        if (fresh && cm > 0 && level && !up && !turning && fabs(head - head_before) < 2 && !on_target) map_.sonar(x_, y_, heading_ + head - 90, cm);
        if (fresh && cm > 0 && level && fabs(head - 90) < 5) { ahead_cm_ = cm; ahead_t_ = up ? 0 : now ? now : 1; }
        if (fresh && level && fabs(head - 90) < 15) ahead_clear_t_ = cm > SEEK_MAP_BUMP_CM + 25 ? (now ? now : 1) : 0;
        if (fresh && cm > 0 && cm < SEEK_OBS_CM && level && !up && !on_target && fabs(head - head_before) < 2)
            obstacle_at(heading_ + head - 90, cm, now);
        if ((st_ == ROAM || st_ == DETOUR || st_ == HINTGO) && motion_ == 1 && now - last_edge_ < 150 &&
            fabs(head - 90) < 5 && now - drive_view_at_ >= SEEK_DRIVE_VIEW_MS) {
            drive_view_at_ = now;
            map_.view(x_, y_, heading_, SEEK_VIEW_HALF_DEG, view_range(ahead_cm_, MAP_VIEW_DRIVE_CM), now);
        }
        // no word from the camera: hold still until it comes back, then look again
        if (!v_.at || now - v_.at > SEEK_VIDEO_MS) {
            if (!waiting_) {
                say("no video: waiting (the camera: Y / c)\n");
                bool roaming = st_ == ROAM || st_ == DETOUR || (st_ == REST && next_ == N_ROAM);
                if (av_.on()) av_.stop("Find Mickey: no video");
                waiting_ = true;
                rest(roaming ? N_ROAM : N_LOOK, now);   // roaming: on with it once the video is back
            }
            dir = 0;
            since_ = now;   // the rest lasts until the video is back
            return;
        }
        waiting_ = false;
        unsigned in_state = now - since_;
        if (!head_mine_) { pan = (int)lround(v_.head_pan); tilt = (int)lround(v_.head_tilt); }
        if (v_.seen && v_.doubted && st_ != REST && now - rejected_t_ > 2000) {   // seen near, never verified
            reject(now, "seen close, never recognised by the general model");
            return;
        }
        switch (st_) {
        case OFF: break;
        case REST: {   // ROBU stopping, the head held; then the head to where it should be
            dir = 0;
            bool wheels = (in_state >= 60 && now - last_edge_ >= 100) || in_state >= 800;
            if (!wheels) { pan = sent_pan_; tilt = sent_tilt_; break; }   // never the head while ROBU moves
            if (!rest_keep_) head_mine_ = false;   // Follow Mickey's head again
            else { pan = want_pan_; tilt = want_tilt_; }
            if (!head_mine_ || fabs(hp_ - pan) <= 2) { if (!head_at_) head_at_ = now ? now : 1; }
            else head_at_ = 0;
            // and the video has seen it, where what comes next looks at the picture (a spin or a drive
            // already decided does not wait for it)
            unsigned lag = next_ == N_ALIGN || next_ == N_APPROACH || next_ == N_SPIN || next_ == N_DETOUR ||
                           next_ == N_LOOK || next_ == N_ROAM ? 0 : SEEK_VIDEO_LAG_MS;   // (LOOK's dwell waits)
            if (head_at_ && lag < SEEK_STILL_HOLD_MS && still_wanted && still_wanted(heading_, x_, y_, pan)) {
                lag = SEEK_STILL_HOLD_MS;   // a still picture for the turn check
                wheels = wheels && now - last_edge_ >= SEEK_STILL_HOLD_MS;
            }
            bool head_ok = head_at_ && now - head_at_ >= lag;
            if ((wheels && head_ok) || in_state >= 2500) rested(now);
            break;
        }
        case LOOK: {   // the head scanning, ROBU still
            dir = 0;
            if (confirmed(now)) { decide(now); break; }
            if (hint(now)) break;
            bool up = scan_up_[scan_i_], row = scan_i_ > 0 && up != scan_up_[scan_i_ - 1];   // the raised row; the row just changed
            pan = SEEK_SCAN_PAN[scan_order_[scan_i_]];
            tilt = up ? SEEK_UP_TILT : floor_tilt_;
            if (!up && !(row && now - scan_at_ < SEEK_UP_ROW_MS + 100) && fresh && cm > 0 && fabs(head - pan) <= 3) {   // the room each side, for turning round,
                double& side = pan > 90 ? room_left_ : room_right_;
                side = std::min(side, cm);
                look_room_max_ = std::max(look_room_max_, cm);
                pan_cm_ = pan_cm_ < 0 ? cm : std::min(pan_cm_, cm);   // this pan's reading (the camera sees no further)
                int b = bin_of(heading_ + head - 90);   // and each way, for exploring
                room_cm_[b] = room_at_[b] >= since_ && room_at_[b] ? std::min(room_cm_[b], cm) : cm;
                room_at_[b] = now ? now : 1;
            }
            if (fabs(hp_ - pan) > 3) scan_at_ = now;   // its dwell counts once the head is there
            else if (now - scan_at_ >= SEEK_DWELL_MS + (row ? SEEK_UP_ROW_MS : 0)) {
                if (!up) {   // looked at that way: not there (the raised row does not show the floor)
                    mark_seen(heading_ + pan - 90, now);
                    map_.view(x_, y_, heading_ + pan - 90, SEEK_VIEW_HALF_DEG, view_range(pan_cm_, MAP_VIEW_CM), now);
                }
                pan_cm_ = -1;
                if (++scan_i_ >= scan_n_) { after_look(now); break; }
                scan_at_ = now;
                pan = SEEK_SCAN_PAN[scan_order_[scan_i_]];
                tilt = scan_up_[scan_i_] ? SEEK_UP_TILT : floor_tilt_;
            }
            if (in_state >= SEEK_LOOK_MAX_MS * (scan_up_[0] ? 2 : 1)) after_look(now);
            break;
        }
        case SPIN:   // the head held still, looking ahead as the view sweeps round
            dir = spin_left_ ? 2 : 3;
            speed = AUTO_TURN_POWER;
            if (confirmed(now)) rest(N_DECIDE, now, true);
            else if (in_state >= 3000) rest(N_LOOK, now, true);
            break;
        case BACKOFF:   // the head held still
            dir = 4;
            speed = SEEK_BACKOFF_POWER;
            if (confirmed(now) || in_state >= 2500) rest(N_DECIDE, now, true);
            break;
        case ALIGN:   // the head held still
            dir = turn_deg_ > 0 ? 2 : 3;
            speed = AUTO_TURN_POWER;
            if (explore_turn_ && confirmed(now)) { explore_turn_ = hint_leg_ = map_leg_ = map_look_ = false; rest(N_DECIDE, now, true); }
            else if (in_state >= 3000) { if (explore_turn_) explored(now); else aligned(now); }
            break;
        case APPROACH: approach(now, fresh, cm, head); break;
        case PURSUE: pursue(now, fresh, cm, head); break;
        case REACQUIRE:
            dir = 0;
            if (confirmed(now) || (SEEK_PURSUE && v_.carrier)) { decide(now); break; }
            if (hint(now)) break;
            if (head_mine_ && in_state >= 500) {   // after a turn: the doll not straight ahead after all
                head_mine_ = false;
                search_req++;   // Follow Mickey searches from here, not from where it thought the doll went
            } else if (!head_mine_ && !lost_turned_ && in_state >= SEEK_TURN_TO_LOST_MS && last_seen_ &&
                       fabs(last_b_) > SEEK_LOST_SIDE_DEG) {
                lost_turned_ = true;   // the head did not find it: ROBU turns where it went (once)
                double b = last_b_ < -90 ? -90 : last_b_ > 90 ? 90 : last_b_;
                say("Mickey went off %.0f degrees %s: turning that way\n", fabs(b), b > 0 ? "left" : "right");
                align(now, b, 90);
            } else if (in_state >= reacquire_ms_) {   // not near where it went: LOOK, then turning round
                say("not found near where it was: looking around\n");
                rotated_ = false;
                begin_look(now);
            }
            break;
        case ARRIVED:   // ROBU still, the head following the doll
            dir = 0;
            if (!v_.seen) {
                leave_since_ = turn_since_ = 0;
                if (now - last_seen_ > SEEK_ARRIVED_LOST_MS) {
                    double p = predicted();
                    if (moved_off()) {   // it was carried away (its direction or size changing as it left)
                        say("Mickey was moved: finding it where it went\n");
                        rotated_ = false;
                        reacquire(now);
                    } else if (!backed_off_ && close(now)) {   // too close to be recognised: back off and look
                        backed_off_ = true;
                        say("Mickey too close to see: backing off %.0f cm\n", SEEK_BACKOFF_CM);
                        rest(N_BACKOFF, now, true);
                    } else if (fabs(p) > SEEK_EXIT_SIDE_DEG) {   // it left at a side: after it at once
                        p = p < -90 ? -90 : p > 90 ? 90 : p;
                        say("Mickey went off %.0f degrees %s: turning after it\n", fabs(p), p > 0 ? "left" : "right");
                        lost_turned_ = true;
                        align(now, p, v_.meas_tilt);
                    } else {
                        say("Mickey out of view: finding it\n");
                        reacquire(now);
                    }
                }
                break;
            }
            if (!filt_ok_) break;   // no sighting since ROBU last moved: its smoothed values are old
            if (!v_.cut && (backed_off_ ? ff_ < SEEK_BACKED_FILL && (v_.dist < 0 || v_.dist >= SEEK_BACKED_CM)
                                        : ff_ < SEEK_RESUME_FILL)) {
                if (!leave_since_) leave_since_ = now ? now : 1;
                if (now - leave_since_ >= SEEK_RESUME_MS) {
                    say("Mickey moved away (%.0f%% of the view%s): after it\n", 100 * ff_,
                        v_.dist > 0 ? (", " + std::to_string((int)v_.dist) + " cm").c_str() : "");
                    decide(now);
                    break;
                }
            } else {
                leave_since_ = 0;
            }
            {   // the head having to look far aside, or the doll moving out fast: ROBU turns, to where it is going
                bool outward = bf_ * bvel_ > 0 && fabs(bvel_) > SEEK_MOVING_DEG_S && fabs(bf_) > SEEK_MOVING_TURN_DEG;
                if (fabs(bf_) > SEEK_HEAD_TURN_DEG || outward) {
                    if (!turn_since_) turn_since_ = now ? now : 1;
                    if (now - turn_since_ >= SEEK_HEAD_TURN_MS) {
                        double p = predicted();
                        p = p < -90 ? -90 : p > 90 ? 90 : p;
                        say("Mickey %.0f degrees %s%s: turning to it\n", fabs(p), p > 0 ? "left" : "right",
                            outward ? " (moving)" : "");
                        align(now, p, v_.meas_tilt);
                    }
                } else {
                    turn_since_ = 0;
                }
            }
            break;
        case HINTGO:   // the head held ahead
            dir = 1;
            speed = SEEK_FAST_POWER;
            pan = 90;
            tilt = 90;
            lock = true;
            loose_stop = true;
            stop_cm = map_drive_ ? SEEK_MAP_STOP_CM : SEEK_HINT_STOP_CM;
            if (fabs(head - 90) < 5) mark_seen(heading_, now);
            if (in_state >= SEEK_ROAM_MIN_MS && confirmed(now)) { say("Mickey seen\n"); rest(N_DECIDE, now); }
            else if (SEEK_CAM_STOP && cam_room_t_ && now - cam_room_t_ < SEEK_CAM_FRESH_MS && (int)(cam_room_t_ - since_) > 200 &&
                     cam_near_n_ >= 2 && cam_room_ - cam_speed() * SEEK_CAM_LAG_S < SEEK_CAM_STOP_CM + SEEK_CAM_REACT_S * cam_speed() &&
                     cam_room_ < hint_go_cm_ - (odo_mm_ - leg_mm_) / 10 + SEEK_CAM_STOP_CM) {   // (a wall past the leg's end: no)
                say("the floor camera: something %.0f cm ahead: stopping\n", cam_room_);
                obstacle_at(heading_, cam_room_, now);
                cam_room_t_ = 0;
                if (map_drive_) rest(N_LOOK, now);   // (on the map now: the next leg goes round it)
                else if (far_ && far_n_ >= SEEK_FAR_TRIES) rest(N_LOOK, now);
                else rest(N_DETOUR, now);
            }
            else if (map_.wall_ahead(x_, y_, heading_, map_drive_ ? std::min(SEEK_MAP_BUMP_CM, std::max(12.0, hint_go_cm_ -
                                     (odo_mm_ - leg_mm_) / 10 + SEEK_MAP_BUMP_PAST_CM)) : SEEK_MAP_BUMP_CM)) {
                bool short_leg = (odo_mm_ - leg_mm_) / 10 < SEEK_MAP_BUMP_SHORT_CM;
                if (!map_drive_ && far_ && SEEK_FAR_ON && far_n_ < SEEK_FAR_TRIES) {
                    say("a wall on the floor map just ahead: going round it, then on to what may be Mickey\n");
                    rest(N_DETOUR, now);
                    break;
                }
                say("a wall on the floor map just ahead: stopping, looking from here\n");
                if (map_drive_) {
                    leg_bumped_ = true;
                    bump_n_ = short_leg ? bump_n_ + 1 : 0;
                    if (bump_n_ >= 2 && plan_.ok) {
                        say("the map's walls keep stopping the way to that floor: setting it aside for %u s\n", SEEK_MAP_ASIDE_MS / 1000);
                        map_.set_aside(plan_.gx, plan_.gy, SEEK_MAP_ASIDE_CM, now, SEEK_MAP_ASIDE_MS);
                        map_.set_aside(plan_.wx, plan_.wy, SEEK_MAP_ASIDE_CM, now, SEEK_MAP_ASIDE_MS);
                        bump_n_ = 0;
                    }
                }
                rest(N_LOOK, now);
            }
            else if (in_state >= SEEK_HINT_GO_MS) rest(N_LOOK, now);
            break;
        case ROAM: case DETOUR: {
            if (!av_.on()) {   // (its sensor not answering) never give up: look from here, drive again later
                say("obstacle avoidance stopped: looking from here, driving again in %u s\n", SEEK_NO_DRIVE_MS / 1000);
                no_drive_until_ = now + SEEK_NO_DRIVE_MS;
                rest(N_LOOK, now);
                break;
            }
            if (av_.dir == 1 && fabs(head - 90) < 5) mark_seen(heading_, now);   // driving, looking ahead
            dir = av_.dir;
            speed = av_.speed;
            balance = av_.balance;
            pan = av_.pan;
            tilt = 90;   // the sensor level
            limit_edges = av_.limit_edges;
            coast_ms = av_.coast_ms;
            stop_cm = av_.stop_cm;
            lock = av_.dir == 1 || av_.dir == 4;   // straight on the wheel calibration; its balance steers
            if (av_.goal != av_goal_) { av_goal_ = av_.goal; goal++; }   // each of its steps one of ours
            unsigned min_ms = st_ == ROAM ? SEEK_ROAM_MIN_MS : SEEK_DETOUR_MIN_MS;
            if (st_ == DETOUR && detour_pursuit_ && v_.verified &&
                (now - pursue_detour_end_ > SEEK_PURSUE_DETOUR_AGAIN_MS))
                min_ms = SEEK_PURSUE_DETOUR_MS;   // the doll it was after (not again soon: round it properly then)
            if (SEEK_DETOUR_QUICK && st_ == DETOUR && in_state >= SEEK_PURSUE_DETOUR_MS && in_state < min_ms && confirmed(now) && way_clear(now))
                min_ms = SEEK_PURSUE_DETOUR_MS;
            if (in_state >= min_ms && confirmed(now)) {
                av_.stop("Mickey seen");
                if (st_ == DETOUR && (detour_pursuit_ || SEEK_DETOUR_QUICK)) { pursue_detour_end2_ = pursue_detour_end_; pursue_detour_end_ = now; }
                say("Mickey seen%s\n", st_ == DETOUR ? " again" : "");
                rest(N_DECIDE, now);
            } else if (st_ == ROAM && in_state >= min_ms && hint(now)) {
                // (hint() stopped and turned ROBU)
            } else if (st_ == ROAM && in_state >= leg_ms_) {
                av_.stop("looking around for Mickey");
                rest(N_LOOK, now);
            } else if (st_ == DETOUR && (in_state >= SEEK_DETOUR_MAX_MS || past_it(now, in_state))) {
                av_.stop("past the obstacle, looking for Mickey");
                if (in_state < SEEK_DETOUR_MAX_MS) { pursue_detour_end2_ = pursue_detour_end_; pursue_detour_end_ = now; }
                if (far_ && SEEK_FAR_ON) {
                    if (!go_far(now)) rest(N_LOOK, now);
                } else if (detour_pursuit_ && pursue_xy_t_ && now - pursue_xy_t_ < SEEK_PURSUE_RECKON_MS) {
                    // round it: toward where the doll was (on the map, from here), then the head looks there
                    double p = wrap180(atan2(pursue_y_ - y_, pursue_x_ - x_) * 180 / M_PI - heading_);
                    pursue_world_ = heading_ + p;
                    say("past the obstacle: Mickey reckoned %.0f degrees %s\n", fabs(p), p > 0 ? "left" : "right");
                    if (fabs(p) > SEEK_EXIT_SIDE_DEG) align(now, p < -120 ? -120 : p > 120 ? 120 : p, v_.head_tilt);
                    else reacquire(now, SEEK_PURSUE_REACQUIRE_MS);
                } else rest(N_LOOK, now);
            }
            break;
        }
        }
        sent_pan_ = pan;
        sent_tilt_ = tilt;
    }

private:
    enum State { OFF, REST, LOOK, SPIN, ALIGN, APPROACH, REACQUIRE, ARRIVED, ROAM, DETOUR, BACKOFF, HINTGO, PURSUE };
    enum Next { N_DECIDE, N_LOOK, N_DETOUR, N_ARRIVED, N_ALIGN, N_APPROACH, N_SPIN, N_ROAM, N_BACKOFF, N_HINTGO };
    Avoider& av_;
    State st_ = OFF;
    Next next_ = N_DECIDE;
    unsigned since_ = 0, rms_ = 0, head_at_ = 0;
    bool head_mine_ = false, waiting_ = false, rest_keep_ = false;
    int sent_pan_ = 90, sent_tilt_ = 90, want_pan_ = 90, want_tilt_ = 90;   // the head: as last sent; after a stop
    double hp_ = 90;   // the head's pan from the telemetry
    DollView v_;
    unsigned last_seen_ = 0;
    double last_dist_ = -1, last_fill_ = 0;
    // odometry (as Avoider's)
    long prev_el_ = -1, prev_er_ = -1;
    int motion_ = 1;
    double heading_ = 0;
    unsigned last_edge_ = 0;
    // phases
    bool rotated_ = false, after_align_ = false, lost_turned_ = false, backed_off_ = false;
    int scan_n_ = SEEK_SCAN_N;            // this LOOK's pans
    double look_odo_mm_ = -1e9, look_heading_ = 0;   // the odometer and the heading at the last LOOK
    bool map_look_done_ = false;         // turned to floor not seen yet: this LOOK is for it
    int scan_i_ = 0, scan_order_[2 * SEEK_SCAN_N] = {0, 1, 2, 3}, av_goal_ = 0, block_n_ = 0;
    bool scan_up_[2 * SEEK_SCAN_N] = {};   // this LOOK's pans of the raised row (PICKED UP)
    unsigned up_at_ = 0;                  // last off the floor (0: not, or down again since) ...
    double up_world_ = 0;                 // ... and which way
    unsigned up_looked_ = 0;              // the up_at_ the last raised LOOK was for
    int up_looks_ = 0;                    // ... and how many there were for it
    int floor_tilt_ = SEEK_SCAN_TILT;     // this LOOK's lower (or only) row
    int up_n_ = 0, down_n_ = 0;
    double room_left_ = 1e9, room_right_ = 1e9;   // LOOK's least sensor readings each side
    static const int SEEK_BINS = 360 / SEEK_BIN_DEG;
    unsigned seen_at_[SEEK_BINS] = {}, room_at_[SEEK_BINS] = {};   // each direction: looked at when (0 never),
    double room_cm_[SEEK_BINS] = {};                               // and the room LOOK's sensor found that way
    unsigned leg_ms_ = SEEK_ROAM_LOOK_MS, no_drive_until_ = 0;
    double odo_mm_ = 0, seen_mm_ = 0;   // driven forward so far (mm); as of the last sighting
    // VERIFY: places set aside this session (map cm), how many so far; waiting for the general model since; last set aside
    struct Reject { double x, y, dist; };
    Reject rejects_[SEEK_REJECT_KEEP] = {};
    int reject_n_ = 0;
    unsigned verify_wait_ = 0, rejected_t_ = 0;
    double leg_mm_ = 0;                   // odo_mm_ as the present straight leg began
    unsigned floor_map_at_ = 0, cam_room_t_ = 0;   // the floor camera: onto the map last; its room ahead (cm), when
    double cam_room_ = 1e9;
    int cam_near_n_ = 0;
    int goal_legs_ = 0;                   // legs toward the present map goal
    int bump_n_ = 0;                      // map legs stopped short by the map's bumper, running
    bool leg_bumped_ = false;             // ... the last one was
    // the floor map and ROBU's place on it (cm, from the encoders); the present goal; the doll's last place
    ExploreMap map_;
    double x_ = 0, y_ = 0;
    ExploreMap::Plan plan_;
    bool map_leg_ = false, map_look_ = false, map_drive_ = false, doll_known_ = false;
    double doll_x_ = 0, doll_y_ = 0, look_room_max_ = 0, pan_cm_ = -1, ahead_cm_ = -1;
    unsigned drive_view_at_ = 0, escaped_at_ = 0;
    struct Crumb { unsigned t; double x, y, room; };   // where each LOOK was, and the most room it found
    std::deque<Crumb> crumbs_;
    struct Sight { unsigned t; double pan, tilt, fill; };   // the last measured sightings
    static constexpr int SEEK_SIGHTS = 16;
    Sight sights_[SEEK_SIGHTS] = {};
    int sight_n_ = 0;
    // hints: the last few (world direction, distance, when); directions driven toward lately
    struct Hint { double world, dist; unsigned t; };
    static constexpr int SEEK_HINT_KEEP = 12;
    Hint hints_[SEEK_HINT_KEEP] = {};
    int hint_n_ = 0;
    struct Chased { double world, dist; int n, all; unsigned t; };
    Chased chased_[4] = {};
    bool hint_leg_ = false, blind_ = false;
    double hint_go_cm_ = 0;
    bool explore_turn_ = false;
    bool spin_left_ = true, spin_backed_ = false;
    unsigned scan_at_ = 0, leave_since_ = 0, turn_since_ = 0;
    double turn_deg_ = 0, approach_tilt_ = 90;
    // the doll's measured direction (degrees from ahead, left +): the last one and smoothed; size smoothed
    double last_b_ = 0, bf_ = 0, ff_ = 0, bvel_ = 0;   // and its sideways speed (ROBU still)
    bool filt_ok_ = false;
    unsigned filt_at_ = 0, steer_at_ = 0, retilt_t_ = 0;
    int retilt_n_ = 0;
    // spins: how much more each way turns than asked (right, left; learned), and the present one
    double over_[2] = {SEEK_OVERSHOOT_DEG, SEEK_OVERSHOOT_DEG}, spin_from_ = 0, spin_asked_ = 0;
    bool spin_check_ = false;
    // PURSUE: spinning toward the doll; driving on (stand-off hysteresis); near and verified (with Mickey);
    // following its carrier; its distance; its last direction in the room (encoder heading) and when
    bool pursue_spin_ = false, drive_on_ = false, pursue_near_ = false, pursue_carrier_ = false;
    bool pursue_up_ = false;     // the doll is off the floor (HELD UP)
    bool stall_detour_ = false, detour_pursuit_ = false, pursue_had_carrier_ = false;
    double pursue_d_ = -1, pursue_world_ = 0, pursue_x_ = 0, pursue_y_ = 0;
    unsigned pursue_xy_t_ = 0;
    bool sonar_ok_ = false;
    unsigned reacquire_ms_ = SEEK_REACQUIRE_MS, motion_at_ = 0, settle_t_ = 0, pend_at_ = 0;
    int pending_ = 0;            // PURSUE: a move waiting for the head to be straight ahead: 1 drive, 2 spin
    int glance_ = 0, glance_n_ = 0;   // looking at a wall on the map: the lanes still to look at (lanes_blocked), readings
    unsigned glance_at_ = 0;
    double glance_cm_ = 0, glance_reach_ = 0;
    double detour_mm_ = 0;                   // the odometer where the DETOUR began
    bool far_ = false;                       // going to something like Mickey far off: its place in pursue_x_, pursue_y_
    int far_n_ = 0;                          // ... gone round something on the way so many times
    int up_back_n_ = 0;                      // steps backed off from Mickey held high, running
    unsigned up_back_t_ = 0;
    // the DETOUR's way on is to what may be Mickey, far off: degrees from ahead, left +
    bool detour_to(unsigned now, double& deg, double& cm) const {
        if (!far_ || !SEEK_FAR_ON || !pursue_xy_t_ || now - pursue_xy_t_ >= SEEK_PURSUE_RECKON_MS) return false;
        deg = wrap180(atan2(pursue_y_ - y_, pursue_x_ - x_) * 180 / M_PI - heading_);
        cm = hypot(pursue_x_ - x_, pursue_y_ - y_);
        return true;
    }
    // the floor behind ROBU, cm: known free on the map, across its width
    bool free_behind(double cm) const {
        double a = (heading_ + 180) * M_PI / 180;
        if (map_.wall_ahead(x_, y_, heading_ + 180, cm + 12)) return false;
        for (double r = MAP_CELL_CM / 2; r <= cm + 10; r += MAP_CELL_CM / 2) {
            int i, j;
            if (!map_.cell(x_ + r * cos(a), y_ + r * sin(a), i, j) || !map_.known_free(i, j)) return false;
        }
        return true;
    }
    int glance_rounds_ = 0;                  // looks from one spot that found nothing; the spot, the last one's time
    double glance_x_ = 0, glance_y_ = 0;
    unsigned glance_t_ = 0;
    bool glance_past_ = false;               // driving on past them (said)
    bool glanced_here(unsigned now) const {
        return glance_rounds_ > 0 && now - glance_t_ < SEEK_GLANCE_SPOT_MS && hypot(x_ - glance_x_, y_ - glance_y_) < SEEK_GLANCE_SPOT_CM;
    }
    double pending_tilt_ = 90;   // this telemetry's reading is fresh and from a head about level (not the floor)
    double head_tilt() const { return head_mine_ ? sent_tilt_ : v_.head_tilt; }
    unsigned pursue_t_ = 0, stall_at_ = 0, pursue_detour_end_ = 0, pursue_detour_end2_ = 0, ahead_clear_t_ = 0, ahead_t_ = 0;   // (ahead_t_: ahead_cm_ read, the head level)

    void say(const char* fmt, ...) const {
        char text[600];
        int n = snprintf(text, sizeof(text), "Find Mickey: ");
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(text + n, sizeof(text) - n, fmt, ap);
        va_end(ap);
        fputs(text, stdout);
        fflush(stdout);
        if (log) log(text);
    }
    static int clamp_tilt(double t) { return (int)lround(head_clamp<double>(t, LOOK_UP_MIN + HEAD_MARGIN_DEG, SEEK_TILT_MAX)); }
    void enter(State s, unsigned now, bool head_mine) {   // each phase a new motion step for ROBU
        st_ = s;
        since_ = now;
        goal++;
        limit_edges = 0;
        coast_ms = 0;
        stop_cm = 0;
        lock = false;
        loose_stop = false;
        balance = 0;
        head_mine_ = head_mine;
    }
    // stop, and once the wheels are still, the head to pan / tilt if keep_head (else Follow
    // Mickey's); done when both are still and the video has seen it
    void rest(Next n, unsigned now, bool keep_head = false) {
        next_ = n;
        dir = 0;
        head_at_ = 0;
        rest_keep_ = keep_head;
        want_pan_ = pan;          // where the head goes once ROBU is still ...
        want_tilt_ = tilt;
        pan = sent_pan_;          // ... held where it is till then
        tilt = sent_tilt_;
        enter(REST, now, true);
    }
    void odometry(unsigned now, long el, long er, int motor_dir) {
        if (prev_el_ < 0 || el < prev_el_ || er < prev_er_) { prev_el_ = el; prev_er_ = er; last_edge_ = now; }
        long dl = el - prev_el_, dr = er - prev_er_;
        prev_el_ = el;
        prev_er_ = er;
        if (motor_dir) motion_ = motor_dir;
        int sl = (motion_ == 2 || motion_ == 4) ? -1 : 1, sr = (motion_ == 3 || motion_ == 4) ? -1 : 1;
        double dh = AUTO_DEG_PER_EDGE / 2 * (sr * dr - sl * dl);
        if (sl == sr && !motor_dir) dh *= SEEK_COAST_TURN_SHARE;   // coasting after a straight drive
        if (sl > 0 && sr > 0) odo_mm_ += AUTO_MM_PER_EDGE * (dl + dr) / 2.0;
        double mid = heading_ + dh / 2;   // (along the arc: its middle heading)
        heading_ += dh;
        if (sl == sr && (dl || dr)) {   // ahead or back: the place on the map
            double ds = sl * AUTO_MM_PER_EDGE * (dl + dr) / 2.0 / 10, a = mid * M_PI / 180;
            x_ += ds * cos(a);
            y_ += ds * sin(a);
            if (st_ != OFF && map_.slide(x_, y_, &plan_)) say("near the map's edge: the map moved along\n");
            if (st_ != OFF) map_.visit(x_, y_);
        }
        if (dl || dr) last_edge_ = now;
    }
    bool confirmed(unsigned now) const {
        return v_.seen && v_.count >= SEEK_CONFIRM && now - v_.at < 500;
    }
    // the doll fills the view
    bool there() const { return v_.seen && (v_.cut || v_.fill >= SEEK_ARRIVE_FILL); }
    // it was right in front when last seen
    bool close(unsigned now) const {
        return last_seen_ && now - last_seen_ < 2500 &&
               ((last_dist_ >= 0 && last_dist_ < SEEK_CLOSE_CM) || last_fill_ >= SEEK_CLOSE_FILL);
    }
    // the doll's direction now (left +): the last measured sighting if it is recent (ROBU and the head
    // have been still since: REST waited for that), else the smoothed one
    double bearing(unsigned now) const {
        return v_.meas_t && now - v_.meas_t < 600 ? v_.meas_pan - 90 : bf_;
    }
    // where the doll will be (left +) by the time ROBU has turned: its last direction plus its motion
    double predicted() const {
        double lead = bvel_ * SEEK_LEAD_S;
        lead = lead < -SEEK_LEAD_MAX_DEG ? -SEEK_LEAD_MAX_DEG : lead > SEEK_LEAD_MAX_DEG ? SEEK_LEAD_MAX_DEG : lead;
        return last_b_ + lead;
    }
    void rested(unsigned now) {
        filt_ok_ = false;   // ROBU (or the head) has moved: directions start afresh from new sightings
        if (spin_check_) {  // a turn to the doll, now stopped: how far it really went
            spin_check_ = false;
            double turned = heading_ - spin_from_;   // left +
            int side = turn_deg_ > 0;
            if (turned * turn_deg_ > 0) {
                double ex = fabs(turned) - spin_asked_;
                over_[side] = 0.75 * over_[side] + 0.25 * ex;   // slowly: spins on tile vary a lot
                over_[side] = over_[side] < 0 ? 0 : over_[side] > SEEK_OVERSHOOT_MAX_DEG ? SEEK_OVERSHOOT_MAX_DEG : over_[side];
            }
            last_b_ -= turned;   // where it went, seen from the new heading
            say("turned %.0f degrees %s (wanted %.0f, asked %.0f; now expecting %.0f more)\n", fabs(turned),
                turned > 0 ? "left" : "right", fabs(turn_deg_), spin_asked_, over_[side]);
        }
        switch (next_) {
        case N_DECIDE: decide(now); break;
        case N_LOOK: begin_look(now); break;
        case N_DETOUR: detour(now); break;
        case N_ARRIVED: enter(ARRIVED, now, false); leave_since_ = turn_since_ = 0; break;
        case N_ALIGN: spin_to(now); break;
        case N_ROAM: roam(now); break;
        case N_HINTGO:   // straight that way, the head ahead and level (the sensor sees what is in the way)
            enter(HINTGO, now, true);
            lock = true;
            loose_stop = true;
            map_drive_ = map_leg_;
            hint_leg_ = map_leg_ = false;
            stop_cm = map_drive_ ? SEEK_MAP_STOP_CM : SEEK_HINT_STOP_CM;
            limit_edges = hint_go_cm_ * 10 / AUTO_MM_PER_EDGE;
            leg_mm_ = odo_mm_;
            break;
        case N_BACKOFF:
            enter(BACKOFF, now, true);   // the head stays where it is
            limit_edges = SEEK_BACKOFF_CM * 10 / AUTO_MM_PER_EDGE;
            break;
        case N_APPROACH: drive(now); break;
        case N_SPIN:
            enter(SPIN, now, true);   // the head stays ahead
            limit_edges = SEEK_SPIN_DEG / AUTO_DEG_PER_EDGE;
            coast_ms = (int)lround(AUTO_TURN_COAST_S * 1000);
            break;
        }
    }
    // stopped: what next, from what the camera shows
    void decide(unsigned now) {
        bool after_align = after_align_;
        after_align_ = false;
        if (SEEK_PURSUE && v_.carrier) { begin_pursue(now); return; }
        if (!confirmed(now)) {
            if (spin_backed_) { start_spin(now); return; }   // backed off for room: now turn round
            if (after_align) { reacquire(now); head_mine_ = true; return; }   // the head held ahead a moment more
            if (last_seen_ && now - last_seen_ < 2000) { reacquire(now); return; }
            begin_look(now);
            return;
        }
        lost_turned_ = false;
        spin_backed_ = false;   // seen: no turning round
        if (backed_off_) {   // backed off from a doll too close to see: in view again, near, is there
            if ((v_.fill >= SEEK_BACKED_FILL || (v_.dist > 0 && v_.dist < SEEK_BACKED_CM)) && v_.verified) {
                arrive(now, "in view again after backing off");
                return;
            }
            backed_off_ = false;   // it has gone further: after it as usual
        }
        if (SEEK_PURSUE) { begin_pursue(now); return; }
        if (there() && v_.verified) { arrive(now, "it fills the view"); return; }   // unverified: approach() waits
        double b = bearing(now);
        if (fabs(b) > (last_dist_ > SEEK_MID_CM ? SEEK_ALIGN_FAR_DEG : SEEK_ALIGN_DEG)) {
            say("Mickey %.0f degrees %s%s: turning to it\n", fabs(b), b > 0 ? "left" : "right",
                v_.dist > 0 ? (", " + std::to_string((int)v_.dist) + " cm").c_str() : "");
            align(now, b, v_.meas_tilt);
            return;
        }
        // the head straight ahead at the doll's height first (ROBU still), then drive
        approach_tilt_ = clamp_tilt(v_.meas_tilt);
        pan = 90;
        tilt = (int)approach_tilt_;
        rest(N_APPROACH, now, true);
    }
    // turn by b degrees (left +): the head straight ahead first (at head_tilt; ROBU still), then the spin
    void align(unsigned now, double b, double head_tilt) {
        turn_deg_ = b;
        pan = 90;
        tilt = clamp_tilt(head_tilt);
        rest(N_ALIGN, now, true);
    }
    void spin_to(unsigned now) {
        enter(ALIGN, now, true);   // the head stays at pan, tilt
        // less what this way's spins have been overshooting (at least one edge's worth)
        spin_asked_ = std::max(AUTO_DEG_PER_EDGE, fabs(turn_deg_) - over_[turn_deg_ > 0]);
        spin_from_ = heading_;
        spin_check_ = true;   // measured once ROBU is still again (rested)
        limit_edges = spin_asked_ / AUTO_DEG_PER_EDGE;
        coast_ms = (int)lround(AUTO_TURN_COAST_S * 1000);
    }
    // turned to the doll: it should be straight ahead now; a fresh view decides (the head held ahead)
    void aligned(unsigned now) {
        rest(N_DECIDE, now, true);
        after_align_ = true;
    }
    void drive(unsigned now) {
        say("driving to Mickey%s\n", v_.dist > 0 ? (" (" + std::to_string((int)v_.dist) + " cm)").c_str() : "");
        enter(APPROACH, now, true);   // the head held: pan 90, tilt approach_tilt_
        block_n_ = 0;
        verify_wait_ = 0;
        blind_ = false;
        retilt_n_ = 0;
        steer_at_ = now - SEEK_STEER_STEP_MS;
        // ROBU ends the drive by itself a little short of the doll (a new step is sent then)
        limit_edges = last_dist_ > 0 ? std::max(10.0, (last_dist_ - 20) * 10 / AUTO_MM_PER_EDGE) : 60;
        stop_cm = SEEK_STOP_CM;
    }
    void reacquire(unsigned now, unsigned ms = SEEK_REACQUIRE_MS) {
        reacquire_ms_ = ms;
        enter(REACQUIRE, now, false);   // Follow Mickey's head searches near where it went
    }
    void approach(unsigned now, bool fresh, double cm, double head) {
        lock = true;   // straight from the wheel calibration; the balance steers
        loose_stop = true;
        stop_cm = SEEK_STOP_CM;
        pan = 90;
        tilt = (int)approach_tilt_;
        if (there()) {   // the general model must agree (VERIFY): ROBU waits for it, a while
            dir = 0;
            if (v_.verified) arrive(now, "it fills the view");
            else if (!verify_wait_) { verify_wait_ = now ? now : 1; say("close: is it Mickey? (the general model has not agreed yet)\n"); }
            else if (now - verify_wait_ >= SEEK_VERIFY_WAIT_MS) reject(now, "not recognised close up");
            return;
        }
        verify_wait_ = 0;
        if (!v_.seen) {
            double p = predicted();
            bool blind = last_dist_ > SEEK_BLIND_FAR_CM && fabs(p) <= SEEK_EXIT_SIDE_DEG &&
                         odo_mm_ - seen_mm_ < SEEK_BLIND_CM * 10 && now - last_seen_ < SEEK_BLIND_MS;
            if (blind && now - last_seen_ > SEEK_LOST_FAR_MS && !blind_) {
                blind_ = true;   // far and straight ahead: on toward it a little, it should show again
                say("Mickey out of view far ahead (%.0f cm): driving on up to %.0f cm to see it closer\n",
                    last_dist_, SEEK_BLIND_CM);
            }
            if (!blind && now - last_seen_ > (last_dist_ > SEEK_FAR_CM ? SEEK_LOST_FAR_MS : SEEK_LOST_MS)) {
                dir = 0;
                if (close(now) && v_.verified) arrive(now, "it was right in front when it left the view");
                else if (fabs(p) > SEEK_EXIT_SIDE_DEG) {   // it left at a side: after it at once
                    p = p < -90 ? -90 : p > 90 ? 90 : p;
                    say("Mickey went off %.0f degrees %s: turning after it\n", fabs(p), p > 0 ? "left" : "right");
                    lost_turned_ = true;
                    align(now, p, v_.meas_tilt);
                } else { say("Mickey out of view: stopping to find it\n"); rest(N_DECIDE, now, true); }
                return;
            }
        } else {
            if (blind_) { blind_ = false; say("Mickey in view again\n"); }
            double b = bf_;
            if (fabs(b) > SEEK_STRAY_DEG) { say("Mickey %.0f degrees aside: lining up again\n", fabs(b)); rest(N_DECIDE, now, true); return; }
            // up or down the picture: stop and tilt the head to it (the head never moves while ROBU does)
            double dv = v_.meas_tilt - approach_tilt_;
            if (v_.meas_t != retilt_t_) {   // each new sighting: still that far off?
                retilt_t_ = v_.meas_t;
                retilt_n_ = fabs(dv) > SEEK_RETILT_DEG ? retilt_n_ + 1 : 0;
            }
            if (now - v_.meas_t < 400 && retilt_n_ >= SEEK_RETILT_N) {
                double t = clamp_tilt(v_.meas_tilt + (dv > 0 ? SEEK_RETILT_LEAD_DEG : 0));
                if (fabs(t - approach_tilt_) >= 3) {
                    approach_tilt_ = t;
                    tilt = (int)t;
                    rest(N_APPROACH, now, true);
                    return;
                }
            }
            // steer toward it: nothing inside the dead band (wider close up, where the box jitters),
            // and one balance step at a time, so ROBU curves smoothly rather than wagging
            double band = close(now) || (last_dist_ >= 0 && last_dist_ < SEEK_MID_CM) ? SEEK_STEER_BAND_CLOSE_DEG : SEEK_STEER_BAND_DEG;
            double e = fabs(b) <= band ? 0 : b - (b > 0 ? band : -band);
            int want = -(int)lround(e / SEEK_STEER_DEG);   // + : the left wheel faster: toward the right
            int mx = band == SEEK_STEER_BAND_CLOSE_DEG ? SEEK_STEER_MAX_CLOSE : SEEK_STEER_MAX;
            want = want < -mx ? -mx : want > mx ? mx : want;
            if (want != balance && now - steer_at_ >= SEEK_STEER_STEP_MS) {
                balance += want > balance ? 1 : -1;
                steer_at_ = now;
            }
        }
        double d = last_dist_;
        speed = d < 0 ? SEEK_SLOW_POWER : d > SEEK_FAR_CM ? SEEK_FAST_POWER : d > SEEK_MID_CM ? SEEK_MID_POWER : SEEK_SLOW_POWER;
        dir = 1;
        // the sensor looks where the head does, ahead at the doll: a reading well short of the
        // doll's distance is something in between (twice running; not when the doll itself is close)
        if (fresh && !close(now) && fabs(head - 90) < 15 && cm > 0 && cm < AUTO_FAR_CM) {
            double expect = last_dist_ > 0 ? last_dist_ : 1e9;
            if (cm < SEEK_BLOCK_CM && cm < expect - SEEK_BLOCK_MARGIN_CM) block_n_++;
            else block_n_ = 0;
            if (block_n_ >= 2) {
                say("something %.0f cm ahead, Mickey %.0f cm: going round it\n", cm, last_dist_);
                rest(N_DETOUR, now);
            }
        }
    }
    void arrive(unsigned now, const char* why) {
        say("at Mickey (%s; %.0f%% of the view)\n", why, 100 * last_fill_);
        if (SEEK_PURSUE) begin_pursue(now);
        else rest(N_ARRIVED, now);
    }
    void begin_pursue(unsigned now) {
        say("following Mickey%s\n", v_.carrier && !v_.track_ok ? ": the person carrying it" :
            last_dist_ > 0 ? (" (" + std::to_string((int)last_dist_) + " cm)").c_str() : "");
        enter(PURSUE, now, false);   // the head: Follow Mickey's
        far_ = false;
        up_back_t_ = 0;
        pursue_spin_ = drive_on_ = pursue_near_ = pursue_up_ = false;
        glance_ = 0;
        spin_end_ = level_at_ = 0;
        pending_ = 0;
        pursue_carrier_ = pursue_had_carrier_ = v_.carrier && !v_.seen;
        pursue_t_ = now;
        block_n_ = 0;
        verify_wait_ = 0;
        turn_since_ = 0;
        lost_turned_ = false;
        detour_pursuit_ = false;
        steer_at_ = now - SEEK_STEER_STEP_MS;
        settle_t_ = now - SEEK_PURSUE_SETTLE_MS;   // (stopped already: the next sighting decides)
    }
    // a new motion step when the motion changes (RCBot3 takes a changed balance within one step)
    void motion(int d, unsigned now) {
        if (d == dir) return;
        dir = d;
        goal++;
        limit_edges = 0;
        coast_ms = 0;
        if (d != 1) balance = 0;
        if (d == 1) steer_at_ = now - SEEK_STEER_STEP_MS;
    }
    // PURSUE, stopped for a wall on the map the sonar does not hear ahead: the head looks at each side it is on
    void glance(unsigned now, bool fresh, double cm, double head) {
        motion(0, now);
        int l = glance_ & 1 ? 0 : 2;   // the lane: right, left
        head_mine_ = true;
        pan = look_pan((int)lround(90 + (l - 1) * SEEK_GLANCE_DEG));
        tilt = 90;
        if (now - glance_at_ >= SEEK_GLANCE_MAX_MS) glance_cm_ = 0;   // no answer
        else if (fabs(head - pan) > 3 || now - last_edge_ < 100) { glance_n_ = 0; return; }
        else {
            if (!fresh || cm <= 0) return;
            if (!glance_n_++) glance_cm_ = 1e9;   // (the first: pinged while the head was still turning, perhaps)
            else glance_cm_ = std::min(glance_cm_, cm);
            if (glance_n_ <= SEEK_GLANCE_READS) return;
        }
        glance_n_ = 0;
        glance_at_ = now;
        if (glance_cm_ < SEEK_GLANCE_CLEAR_CM) {
            say("a wall on the %s, looked at (%.0f cm): going round it\n", l ? "left" : "right", glance_cm_);
            glance_ = glance_rounds_ = 0;
            detour_pursuit_ = true;
            rest(N_DETOUR, now);
            return;
        }
        say("no wall on the %s after all (%.0f cm there): on after Mickey\n", l ? "left" : "right", glance_cm_);
        map_.clear_lane(l, x_, y_, heading_, glance_reach_);
        if (SEEK_GLANCE_FIRST) obs_clear(l);
        glance_ &= ~(1 << l);
        if (!glance_) {   // a fresh view of Mickey, then on
            head_straight(v_.head_tilt);
            settle_t_ = now;
            if (!glanced_here(now)) { glance_rounds_ = 0; glance_x_ = x_; glance_y_ = y_; }
            glance_rounds_++;
            glance_t_ = now;
            glance_past_ = false;
        }
    }
    unsigned spin_end_ = 0, level_at_ = 0;   // PURSUE's last spin over; the last level look while driving begun
    void begin_spin(unsigned now) {   // PURSUE: ROBU spins turn_deg_ on the spot
        int side = turn_deg_ > 0;
        motion(turn_deg_ > 0 ? 2 : 3, now);
        speed = AUTO_TURN_POWER;
        spin_asked_ = std::max(AUTO_DEG_PER_EDGE, fabs(turn_deg_) - over_[side]);
        limit_edges = spin_asked_ / AUTO_DEG_PER_EDGE;
        coast_ms = (int)lround(AUTO_TURN_COAST_S * 1000);
        spin_from_ = heading_;
        pursue_spin_ = true;
    }
    void spin_when_straight(unsigned now) {   // ... once the head has been straight ahead SEEK_PURSUE_HEAD_MS
        head_straight(pending_tilt_);
        if (fabs(hp_ - 90) > 2) { pend_at_ = 0; return; }
        if (!pend_at_) pend_at_ = now ? now : 1;
        if (now - pend_at_ < SEEK_PURSUE_HEAD_MS) return;
        pending_ = 0;
        begin_spin(now);
    }
    // PURSUE: each telemetry. Follow Mickey aims the head; the body turns and drives toward it
    void pursue(unsigned now, bool fresh, double cm, double head) {
        loose_stop = true;
        stop_cm = SEEK_STOP_CM;
        if (glance_) { glance(now, fresh, cm, head); return; }
        bool carrier = v_.carrier && !v_.seen, track = !carrier && v_.track_ok;   // (carried off: after the person)
        pursue_carrier_ = carrier;
        if (carrier) pursue_had_carrier_ = true;   // (lost now: carried off, not too close to see)
        else if (v_.seen) pursue_had_carrier_ = false;
        if (SEEK_TURN_GRACE && !track && !carrier && pursue_t_ &&
            (pending_ == 2 || pursue_spin_ || (spin_end_ && now - spin_end_ < SEEK_TURN_GRACE_MS))) {
            // turning to it, it is out of the picture by ROBU's own doing: the turn first, then a look there
            if (pending_ == 2 && dir == 0) spin_when_straight(now);
            else head_straight(v_.head_tilt);
            return;
        }
        if (!track && !carrier) {   // lost: toward where it was going, then the head searches (REACQUIRE)
            pursue_near_ = false;
            pursue_d_ = -1;
            motion(0, now);
            pursue_spin_ = false;
            pending_ = 0;
            double p = wrap180(pursue_world_ - heading_);
            if (!backed_off_ && !pursue_had_carrier_ && !moved_off() && close(now) && last_seen_ && now - last_seen_ < 2500) {
                backed_off_ = true;   // too close to be recognised: back off and look
                say("Mickey too close to see (%.0f cm, %.0f%% of the view, %.1f s ago): backing off %.0f cm\n",
                    last_dist_, 100 * last_fill_, (now - last_seen_) / 1000.0, SEEK_BACKOFF_CM);
                rest(N_BACKOFF, now);
            } else if (fabs(p) > SEEK_EXIT_SIDE_DEG && now - pursue_t_ < 3000) {
                p = p < -120 ? -120 : p > 120 ? 120 : p;
                say("Mickey went off %.0f degrees %s: turning after it\n", fabs(p), p > 0 ? "left" : "right");
                lost_turned_ = true;
                align(now, p, v_.meas_tilt);
            } else {
                say("Mickey out of view: finding it\n");
                rotated_ = false;
                reacquire(now, SEEK_PURSUE_REACQUIRE_MS);   // (it was moving: the head searches where it was going)
            }
            return;
        }
        double b = (track ? v_.track_pan : v_.carrier_pan) - 90;   // from ROBU's ahead, left +
        double d = track ? last_dist_ : v_.carrier_dist;
        if (!track) pursue_up_ = false;   // (the person: their own distances)
        else if (SEEK_FLOOR_DIST && d > 0 && v_.meas_t) {
            double e = std::max(-80.0, std::min(80.0, 90 - v_.meas_tilt + FollowTarget::CAMERA_PITCH_DEG)) * M_PI / 180;   // above level
            pursue_up_ = FollowTarget::CAMERA_HEIGHT_CM + d * sin(e) > SEEK_UP_CM - (pursue_up_ ? SEEK_UP_KEEP_CM : 0);
            if (e > 0) d *= cos(e);
        }
        pursue_world_ = heading_ + b;
        pursue_t_ = now;
        if (d > 0) {   // where on the floor map it is reckoned to be (a way round something: back toward it)
            double a = pursue_world_ * M_PI / 180;
            pursue_x_ = x_ + d * cos(a);
            pursue_y_ = y_ + d * sin(a);
            pursue_xy_t_ = now ? now : 1;
        }
        pursue_d_ = d;
        bool seen_now = track && now - last_seen_ < SEEK_PURSUE_BLIND_MS;
        bool off = carrier || pursue_up_;   // further off
        double go = off ? SEEK_PURSUE_CARRIER_GO_CM : SEEK_PURSUE_GO_CM;
        double hold = off ? SEEK_PURSUE_CARRIER_HOLD_CM : SEEK_PURSUE_HOLD_CM;
        pursue_near_ = track && v_.verified && d >= 0 && d < go;
        if (track && v_.seen) backed_off_ = backed_off_ && d >= 0 && d < SEEK_BACKED_CM;
        // close and not yet the doll by the general model: wait for it, a while (VERIFY)
        if (track && there() && !v_.verified) {
            motion(0, now);
            pursue_spin_ = false;
            if (!verify_wait_) { verify_wait_ = now ? now : 1; say("close: is it Mickey? (the general model has not agreed yet)\n"); }
            else if (now - verify_wait_ >= SEEK_VERIFY_WAIT_MS) reject(now, "not recognised close up");
            return;
        }
        verify_wait_ = 0;
        // ROBU moves only with the head straight ahead (ride 20261227_171644: the body turning and driving while the
        // head followed the doll aside never converged on it). Still, the head is Follow Mickey's and follows the
        // doll; a move decided (from a sighting taken still: the doll's direction from ROBU's front), the head goes
        // straight ahead first, then ROBU spins the whole angle (less the learned overshoot) or drives, steered
        // from where the doll is in the picture; stopped again, the head is Follow Mickey's once more
        // (the tilt is Follow Mickey's still: up to a doll held high, the carrier's hands and feet; capped for the sonar)
        double t_drive = v_.head_tilt;
        if (pursue_spin_) { head_straight(t_drive); return; }   // (robu_done ends it)
        if (dir == 4) {   // backing off from Mickey held high (robu_done ends it)
            head_straight(t_drive);
            speed = SEEK_BACKOFF_POWER;
            lock = true;
            if (now - motion_at_ >= 1500) stop_drive(now);
            return;
        }
        bool fresh_meas = track && v_.meas_t && now - v_.meas_t < 400;
        bool go_on = d < 0 ? seen_now : drive_on_ ? d > hold : d > go;
        if (!seen_now && !carrier) go_on = false;
        if (dir == 1) { pursue_drive(now, fresh, cm, head, fresh_meas ? v_.meas_pan - 90 : b, d, hold, go_on, t_drive); return; }
        if (pending_) {   // the head straight ahead first (ROBU still), then the move
            head_straight(pending_tilt_);
            if (fabs(hp_ - 90) > 2) { pend_at_ = 0; return; }
            if (!pend_at_) pend_at_ = now ? now : 1;
            if (now - pend_at_ < SEEK_PURSUE_HEAD_MS) return;
            int what = pending_;
            pending_ = 0;
            if (what == 2) begin_spin(now);
            else {             // drive
                motion(1, now);
                motion_at_ = now;
                drive_on_ = true;
                lock = true;
                speed = SEEK_SLOW_POWER;
            }
            return;
        }
        bool chase = SEEK_PURSUE_HEAD_CHASE && carrier;
        if (chase) head_mine_ = false;   // (Follow Mickey's: after the person)
        else head_straight(t_drive);   // still too: the doll found with the head turned, ROBU turns to it, not the head
        bool seen_since = v_.meas_t && (int)(v_.meas_t - settle_t_) > 0;
        bool settled = now - settle_t_ >= SEEK_PURSUE_SETTLE_MS &&
                       (carrier || seen_since || now - settle_t_ >= SEEK_PURSUE_UNSEEN_MS);
        if (!settled) return;   // a fresh view first (not in the picture after all: where it is reckoned to be)
        double bm = fresh_meas ? v_.meas_pan - 90 : b;   // as measured, ROBU still
        bool holding = !go_on;
        double turn_at = chase && holding ? SEEK_PURSUE_CHASE_TURN_DEG : holding ? SEEK_PURSUE_TURN_DEG : SEEK_PURSUE_AHEAD_DEG;   // (near and still: the head follows)
        if (fabs(bm) > turn_at) {
            if (!turn_since_) turn_since_ = now ? now : 1;
            if (now - turn_since_ >= SEEK_PURSUE_TURN_MS) {
                turn_since_ = 0;
                turn_deg_ = bm < -120 ? -120 : bm > 120 ? 120 : bm;
                pending_ = 2;
                pending_tilt_ = t_drive;
                pend_at_ = 0;
            }
            return;
        }
        turn_since_ = 0;
        if (go_on) up_back_n_ = 0;
        bool high = SEEK_UP_BACK && track && seen_now && fresh_meas && d > 0 && d < SEEK_UP_BACK_CM &&
                    90 - v_.meas_tilt + FollowTarget::CAMERA_PITCH_DEG > SEEK_UP_BACK_DEG;
        if (!high) up_back_t_ = 0;
        else if (!up_back_t_) up_back_t_ = now ? now : 1;
        else if (now - up_back_t_ >= SEEK_UP_BACK_MS && up_back_n_ < SEEK_UP_BACK_N && fabs(hp_ - 90) <= 2 &&
                 free_behind(SEEK_UP_BACK_STEP_CM)) {
            say("Mickey held high, %.0f cm away: backing off %.0f cm\n", d, SEEK_UP_BACK_STEP_CM);
            up_back_n_++;
            up_back_t_ = 0;
            motion(4, now);
            motion_at_ = now;
            speed = SEEK_BACKOFF_POWER;
            lock = true;
            limit_edges = SEEK_UP_BACK_STEP_CM * 10 / AUTO_MM_PER_EDGE;
            return;
        }
        if (go_on && now - motion_at_ >= SEEK_PURSUE_MOTION_MS) {
            pending_ = 1;
            pending_tilt_ = t_drive;
            pend_at_ = 0;
        }
    }
    // what was close lately (the sonar under SEEK_OBS_CM, a stall, the floor camera's stop), on ROBU's map: the floor
    // map takes a few readings to call a cell blocked, and drifts; this keeps the last few points SEEK_OBS_MS, so
    // following the doll does not drive back into what ROBU has just stopped for or gone round
    struct Obs { double x, y; unsigned t; };
    Obs obs_[SEEK_OBS_N] = {};
    int obs_i_ = 0;
    // obs_lanes' points in words (for the ride's record)
    std::string obs_why(double cm, unsigned now) const {
        double a = heading_ * M_PI / 180, c = cos(a), sn = sin(a);
        std::string out;
        for (const Obs& o : obs_) {
            if (!o.t || now - o.t > SEEK_OBS_MS || out.size() > 150) continue;
            double dx = o.x - x_, dy = o.y - y_, f = dx * c + dy * sn, l = -dx * sn + dy * c;
            if (f < 0 || f > cm || fabs(l) > SEEK_OBS_HALF_CM) continue;
            char t[64];
            snprintf(t, sizeof(t), "%s%.0f cm ahead %.0f %s, %.1f s ago", out.empty() ? "" : "; ", f, fabs(l), l < 0 ? "right" : "left", (now - o.t) / 1000.0);
            out += t;
        }
        return out;
    }
    // looked at, nothing there: the points in that lane (0 right, 2 left) forgotten
    void obs_clear(int lane) {
        double a = heading_ * M_PI / 180, c = cos(a), s = sin(a);
        for (Obs& o : obs_) {
            double dx = o.x - x_, dy = o.y - y_, f = dx * c + dy * s, l = -dx * s + dy * c;
            if (o.t && f >= 0 && f <= SEEK_OBS_AHEAD_CM && fabs(l) <= SEEK_OBS_HALF_CM && (lane ? l > SEEK_OBS_MID_CM : l < -SEEK_OBS_MID_CM)) o.t = 0;
        }
    }
    void obstacle_at(double world_deg, double cm, unsigned now) {
        double a = world_deg * M_PI / 180;
        obs_[obs_i_] = {x_ + cm * cos(a), y_ + cm * sin(a), now ? now : 1};
        obs_i_ = (obs_i_ + 1) % SEEK_OBS_N;
    }
    // as lanes_blocked: 1 the right side of ROBU's width, 2 its middle, 4 its left, within cm ahead
    int obs_lanes(double cm, unsigned now) const {
        double a = heading_ * M_PI / 180, c = cos(a), sn = sin(a);
        int m = 0;
        for (const Obs& o : obs_) {
            if (!o.t || now - o.t > SEEK_OBS_MS) continue;
            double dx = o.x - x_, dy = o.y - y_, f = dx * c + dy * sn, l = -dx * sn + dy * c;
            if (f < 0 || f > cm || fabs(l) > SEEK_OBS_HALF_CM) continue;
            m |= l < -SEEK_OBS_MID_CM ? 1 : l > SEEK_OBS_MID_CM ? 4 : 2;
        }
        return m;
    }
    void head_straight(double t) {
        head_mine_ = true;
        pan = 90;
        tilt = (int)lround(t);
    }
    void stop_drive(unsigned now) {
        motion(0, now);
        drive_on_ = false;
        settle_t_ = now;
        motion_at_ = now;
    }
    // PURSUE driving, the head straight ahead: b the doll's direction in the picture (left +), d its distance
    void pursue_drive(unsigned now, bool fresh, double cm, double head, double b, double d, double hold, bool go_on,
                      double t_drive) {
        if (SEEK_LEVEL_EVERY_MS && t_drive < SEEK_SONAR_TILT_MIN) {   // the head up: level now and then
            if (!level_at_ || now - level_at_ >= SEEK_LEVEL_EVERY_MS + SEEK_LEVEL_MS) level_at_ = now ? now : 1;
            if (now - level_at_ < SEEK_LEVEL_MS) t_drive = 88;
        }
        head_straight(t_drive);
        if (fabs(b) > SEEK_PURSUE_AHEAD_DEG + SEEK_PURSUE_AHEAD_SLACK_DEG && now - motion_at_ >= SEEK_PURSUE_MOTION_MS) {
            stop_drive(now);   // drifted aside: stop, look, turn
            return;
        }
        // what is in the way: the floor map's bumper across ROBU's width, and what was really close lately (the
        // sonar, a stall, the floor camera's stop: obs_lanes); the middle not where the sonar reads clear well past
        // it. Something at one side, not yet close: a veer away from it, slowly; close, the middle, or both sides:
        // round it (DETOUR; the simulator: veering past what is close at the side ran into it)
        bool sonar_clear = ahead_clear_t_ && now - ahead_clear_t_ < 600;
        // (short of the doll: it and what is next to it are on the map too; close to it, the bumper shorter)
        double reach = d < 0 ? SEEK_MAP_BUMP_CM : std::min(SEEK_MAP_BUMP_CM, d - SEEK_PURSUE_NEAR_CLEAR_CM);
        bool check = go_on && reach >= 15;
        if (SEEK_SONAR_PAST && now - last_seen_ < SEEK_PURSUE_BLIND_MS && d > 0 && d < SEEK_SONAR_PAST_NEAR_CM && ahead_t_ &&
            now - ahead_t_ < 600 && ahead_cm_ >= reach - SEEK_SONAR_PAST_CM) sonar_clear = true;
        // (only walls put on the map lately: ride 20261227_182745, twenty DETOURs for old walls on open floor)
        int lanes = check ? map_.lanes_blocked(x_, y_, heading_, reach, SEEK_PURSUE_MAP_RECENT_MS) : 0;
        int near_lanes = lanes ? map_.lanes_blocked(x_, y_, heading_, std::min(reach, SEEK_PURSUE_VEER_CM), SEEK_PURSUE_MAP_RECENT_MS) : 0;
        // (the sonar has just read clear well past them: only the walls close at a side)
        if (SEEK_PURSUE_SONAR_FREE && sonar_clear) lanes = near_lanes;
        int real_near = check ? obs_lanes(std::min(reach, SEEK_PURSUE_VEER_CM + 10), now) : 0;   // (close at the side, and real)
        if (check) lanes |= obs_lanes(std::min(SEEK_OBS_AHEAD_CM, d < 0 ? 1e9 : d - SEEK_PURSUE_NEAR_CLEAR_CM), now);
        if (sonar_clear) { lanes &= ~2; near_lanes &= ~2; real_near &= ~2; }
        bool side_near = near_lanes || (real_near & (lanes == 1 || lanes == 4 ? lanes : 0));   // (close: round it)
        int veer = 0;
        bool slow = false;
        if (lanes == 1 && !side_near) veer = -SEEK_PURSUE_VEER;        // the right side: to the left (the right wheel faster)
        else if (lanes == 4 && !side_near) veer = SEEK_PURSUE_VEER;    // the left side: to the right
        else if (lanes) {
            // (Mickey, or the person: tracked and seen just now)
            bool in_view = pursue_carrier_ ? v_.carrier : last_seen_ && now - last_seen_ < SEEK_GLANCE_SEEN_MS;
            bool past = SEEK_GLANCE_ROUNDS && in_view && sonar_clear && glance_rounds_ >= SEEK_GLANCE_ROUNDS && glanced_here(now);
            if (past) {
                if (!glance_past_) say("looked %d times from here, nothing there: on after Mickey, slowly\n", glance_rounds_);
                glance_past_ = slow = true;
            } else if (SEEK_PURSUE_GLANCE && sonar_clear && (lanes & 5) &&
                ((SEEK_GLANCE_FIRST && in_view) ||
                 (!real_near && !obs_lanes(std::min(SEEK_OBS_AHEAD_CM, d < 0 ? 1e9 : d - SEEK_PURSUE_NEAR_CLEAR_CM), now)))) {
                stop_drive(now);
                glance_ = lanes & 5;
                glance_reach_ = reach;
                glance_at_ = now;
                glance_n_ = 0;
                return;
            } else {
            say("a wall on the floor map just ahead (Mickey %.0f cm): going round it\n", d);
            // why, for the ride's record: needless ones on open floor (ride 20261228_082455: four, the sonar clear)
            std::string why = check ? map_.lanes_why(x_, y_, heading_, reach, SEEK_PURSUE_MAP_RECENT_MS) : "";
            std::string near = obs_why(std::min(SEEK_OBS_AHEAD_CM, d < 0 ? 1e9 : d - SEEK_PURSUE_NEAR_CLEAR_CM), now);
            say("why: lanes %d close %d real %d | map: %s | close lately: %s | sonar %.0f cm%s, head tilt %.0f%s\n", lanes, near_lanes,
                real_near, why.empty() ? "nothing" : why.c_str(), near.empty() ? "nothing" : near.c_str(), ahead_cm_,
                sonar_clear ? " (clear)" : "", head_tilt(), pursue_carrier_ ? ", after the person" : "");
            detour_pursuit_ = true;
            rest(N_DETOUR, now);
            return;
            }
        }
        // no stop-start faster than SEEK_PURSUE_MOTION_MS (each new step ramps the motors up from the lowest power)
        if (!go_on && now - motion_at_ >= SEEK_PURSUE_MOTION_MS) { stop_drive(now); return; }
        lock = true;
        double e = d < 0 ? 100 : d - hold;
        speed = e > 150 ? SEEK_FAST_POWER : e > 50 ? SEEK_MID_POWER : SEEK_SLOW_POWER;
        // the doll kept in the middle of the picture (2026-12-27: held 15 degrees aside for half a minute)
        double band = SEEK_PURSUE_STEER_BAND_DEG;
        double eb = fabs(b) <= band ? 0 : b - (b > 0 ? band : -band);
        int want = -(int)lround(eb / SEEK_PURSUE_STEER_DEG);   // + : the left wheel faster: toward the right
        want = want < -SEEK_STEER_MAX ? -SEEK_STEER_MAX : want > SEEK_STEER_MAX ? SEEK_STEER_MAX : want;
        if (veer) { want = veer; speed = SEEK_SLOW_POWER; }
        if (slow) speed = SEEK_SLOW_POWER;
        if (want != balance && now - steer_at_ >= SEEK_STEER_STEP_MS) {
            balance += want > balance ? 1 : -1;
            steer_at_ = now;
        }
        // the sonar looks ahead: well short of the doll (or the person) is something in between
        if (sonar_ok_ && fabs(head - 90) < 5 && cm > 0 && cm < AUTO_FAR_CM && !close(now)) {
            double expect = d > 0 ? d : 1e9;
            if (cm < SEEK_BLOCK_CM && cm < expect - SEEK_BLOCK_MARGIN_CM) block_n_++;
            else block_n_ = 0;
            if (block_n_ >= 2) {
                say("something %.0f cm ahead, Mickey %.0f cm: going round it\n", cm, d);
                detour_pursuit_ = true;
                rest(N_DETOUR, now);
            }
        }
    }
    // VERIFY: what was taken for the doll is not: its place set aside, Follow Mickey told, LOOK again
    void reject(unsigned now, const char* why) {
        double d = last_dist_ > 0 ? last_dist_ : 20, w = heading_ + last_b_, a = w * M_PI / 180;
        Reject& r = rejects_[reject_n_++ % SEEK_REJECT_KEEP];
        r.x = x_ + d * cos(a);
        r.y = y_ + d * sin(a);
        r.dist = d;
        say("not Mickey after all (%s): setting aside the thing %.0f cm away, %.0f degrees %s\n", why, d,
            fabs(last_b_), last_b_ > 0 ? "left" : "right");
        reject_req++;
        rejected_t_ = now ? now : 1;
        verify_wait_ = 0;
        doll_known_ = false;
        last_seen_ = 0;
        filt_ok_ = false;
        backed_off_ = false;
        dir = 0;
        rest(N_LOOK, now, true);
    }
    // a place (world direction, degrees; distance, cm) near one set aside
    bool rejected_at(double world, double dist) const {
        if (dist <= 0) return false;
        double a = world * M_PI / 180, px = x_ + dist * cos(a), py = y_ + dist * sin(a);
        for (int i = 0; i < rejects(); i++) {
            const Reject& r = rejects_[i];
            if (hypot(px - r.x, py - r.y) < SEEK_REJECT_CM + SEEK_REJECT_SHARE * std::max(dist, r.dist)) return true;
        }
        return false;
    }
    // the head scans the pans from one end across to the other: from the side the doll was last
    // seen going (lately and well aside), else from the end nearer where the head is
    // PICKED UP: is the doll off the floor? From its direction and distance as measured, or a person carrying it followed
    void note_up(const DollView& v, bool new_sighting) {
        if (v.carrier && !v.seen) {
            up_at_ = v.at ? v.at : 1;
            up_world_ = heading_ + v.carrier_pan - 90;
            down_n_ = 0;
            return;
        }
        if (!new_sighting || !v.verified) return;
        double e = 90 - v.meas_tilt + FollowTarget::CAMERA_PITCH_DEG;   // above level
        bool up = v.dist > 0 ? FollowTarget::CAMERA_HEIGHT_CM + v.dist * tan(std::max(-80.0, std::min(80.0, e)) * M_PI / 180) > SEEK_UP_CM
                             : e > 45;
        up_n_ = up ? up_n_ + 1 : 0;
        down_n_ = up ? 0 : down_n_ + 1;
        if (up_n_ >= SEEK_UP_N) { up_at_ = v.at ? v.at : 1; up_world_ = heading_ + v.meas_pan - 90; }
        else if (down_n_ >= SEEK_UP_N) up_at_ = 0;   // set down again
    }
    void begin_look(unsigned now) {
        far_ = false;
        enter(LOOK, now, true);
        detour_pursuit_ = false;
        bool from_low = last_seen_ && now - last_seen_ < 6000 && fabs(last_b_) > 10
                            ? last_b_ < 0   // right of ahead: pan 20 first
                            : fabs(hp_ - SEEK_SCAN_PAN[0]) < fabs(hp_ - SEEK_SCAN_PAN[SEEK_SCAN_N - 1]);
        bool raised = SEEK_UP_LOOK && up_at_ && now - up_at_ < SEEK_UP_MS;
        if (raised) from_low = wrap180(up_world_ - heading_) >= 0;   // (the raised row first, from the side it left on: the floor's row back)
        for (int i = 0; i < SEEK_SCAN_N; i++) scan_order_[i] = from_low ? i : SEEK_SCAN_N - 1 - i;
        scan_i_ = 0;
        scan_at_ = now;
        scan_n_ = SEEK_SCAN_N;
        bool drove = map_leg_ && fabs(odo_mm_ - look_odo_mm_) >= 200;
        // (from the same place, the same way as the last LOOK: all four, else it looks the same way again and again:
        // ride 20261227_224933, seven times)
        bool moved = fabs(odo_mm_ - look_odo_mm_) >= 100 || fabs(wrap180(heading_ - look_heading_)) > SEEK_ALIGN_DEG;
        if (SEEK_LOOK_NEW > 0 && moved && rotated_ && (map_leg_ || map_look_done_) && !(last_seen_ && now - last_seen_ < 6000)) {
            int n = 0, best = scan_order_[0], best_g = -1;
            for (int i = 0; i < SEEK_SCAN_N; i++) {
                int k = scan_order_[i], g = map_.view_gain(x_, y_, heading_ + SEEK_SCAN_PAN[k] - 90, SEEK_VIEW_HALF_DEG, MAP_GAIN_CM, now);
                if (g > best_g) { best_g = g; best = k; }
                if (g >= SEEK_LOOK_NEW) scan_order_[n++] = k;
            }
            if (!n && (!drove || raised)) scan_order_[n++] = best;   // (from a leg not driven: one look at least)
            scan_n_ = n;
        }
        std::fill(scan_up_, scan_up_ + 2 * SEEK_SCAN_N, false);
        bool two = false;
        if (raised) {
            up_looks_ = up_looked_ == up_at_ ? up_looks_ + 1 : 1;
            up_looked_ = up_at_;
            two = SEEK_UP_LOOK >= 2 && up_looks_ % 2 == 0;
        }
        floor_tilt_ = raised && !two ? SEEK_UP_MID_TILT : SEEK_SCAN_TILT;
        if (two) {   // the floor's row last: the head is down again before ROBU moves
            for (int i = scan_n_ - 1; i >= 0; i--) scan_order_[i + SEEK_SCAN_N] = scan_order_[i];
            for (int i = 0; i < SEEK_SCAN_N; i++) { scan_order_[i] = from_low ? SEEK_SCAN_N - 1 - i : i; scan_up_[i] = true; }
            scan_n_ += SEEK_SCAN_N;
        }
        if (raised) say("Mickey was picked up: looking higher too%s\n", two ? " (two rows)" : "");
        map_look_done_ = false;
        look_odo_mm_ = odo_mm_;
        look_heading_ = heading_;
        room_left_ = room_right_ = 1e9;
        look_room_max_ = 0;
        pan_cm_ = -1;
        if (!scan_n_) { look_room_max_ = -1; after_look(now); return; }   // nothing new to see from here: on
        pan = SEEK_SCAN_PAN[scan_order_[0]];
        tilt = scan_up_[0] ? SEEK_UP_TILT : floor_tilt_;
    }
    void after_look(unsigned now) {
        crumbs_.push_back({now ? now : 1, x_, y_, std::max(0.0, look_room_max_)});
        while (crumbs_.size() > 300) crumbs_.pop_front();
        if (!rotated_) {
            rotated_ = true;
            say("not in view: turning round to look\n");
            start_spin(now);
        } else {
            explore(now);
        }
    }
    // the map of looked-at directions (world headings: ROBU's encoder heading, left +)
    static int bin_of(double world) {
        double a = fmod(world, 360.0);
        if (a < 0) a += 360;
        return (int)(a / SEEK_BIN_DEG) % SEEK_BINS;
    }
    static double wrap180(double a) {
        a = fmod(a, 360.0);
        if (a > 180) a -= 360;
        if (a <= -180) a += 360;
        return a;
    }
    void mark_seen(double world, unsigned now) {   // the camera's view, centred there
        for (double a = world - SEEK_VIEW_HALF_DEG; a <= world + SEEK_VIEW_HALF_DEG; a += SEEK_BIN_DEG)
            seen_at_[bin_of(a)] = now ? now : 1;
    }
    // how long since all of world +- half was looked at (seconds; never: SEEK_STALE_MAX_S)
    double stale_s(double world, double half, unsigned now) const {
        double worst = 0;
        for (double a = world - half; a <= world + half; a += SEEK_BIN_DEG) {
            unsigned t = seen_at_[bin_of(a)];
            worst = std::max(worst, t ? (now - t) / 1000.0 : SEEK_STALE_MAX_S);
        }
        return std::min(worst, SEEK_STALE_MAX_S);
    }
    // the least room the sensor found around world lately (cm), -1 unknown
    double room_toward(double world, unsigned now) const {
        double r = -1;
        for (int d = -1; d <= 1; d++) {
            int b = bin_of(world + d * SEEK_BIN_DEG);
            if (room_at_[b] && now - room_at_[b] < SEEK_ROOM_KEEP_MS) r = r < 0 ? room_cm_[b] : std::min(r, room_cm_[b]);
        }
        return r;
    }
    // not found in any direction from here: where to look next
    void explore(unsigned now) {
        if (now < no_drive_until_) { begin_look(now); return; }   // not driving for now: look again
        if (map_explore(now)) return;
        if (stale_s(heading_ + 180, 60, now) > SEEK_REAR_STALE_S) {   // the scans see only the front
            say("not in front: turning round to look behind\n");
            start_spin(now);
            return;
        }
        // the direction looked at least lately, preferring long room, not blocked, small turns
        double best = heading_, best_score = -1e9, best_room = -1, best_stale = 0;
        for (int i = 0; i < SEEK_BINS; i++) {
            double world = i * SEEK_BIN_DEG + SEEK_BIN_DEG / 2.0, turn = wrap180(world - heading_);
            double st = stale_s(world, 20, now), r = room_toward(world, now);
            double score = st - fabs(turn) / 6 +
                           (r < 0 ? 0 : r >= SEEK_ROOM_LONG_CM ? 90 : r >= SEEK_ROOM_MID_CM ? 45 : r < SEEK_ROOM_BLOCKED_CM ? -200 : 0);
            if (score > best_score) { best_score = score; best = world; best_room = r; best_stale = st; }
        }
        double turn = wrap180(best - heading_);
        hint_leg_ = map_leg_ = map_look_ = false;
        plan_.ok = false;
        leg_ms_ = best_room >= SEEK_ROOM_LONG_CM ? SEEK_LONG_LEG_MS : best_room >= SEEK_ROOM_MID_CM ? SEEK_ROAM_LOOK_MS : SEEK_SHORT_LEG_MS;
        std::string room = best_room < 0 ? "room unknown" : best_room >= 499 ? "open" : std::to_string((int)best_room) + " cm of room";
        std::string when = best_stale >= SEEK_STALE_MAX_S ? "not looked at yet"
                                                          : "looked at " + std::to_string((int)best_stale) + " s ago";
        say("exploring %.0f degrees %s (%s, %s): %u s leg\n", fabs(turn), turn > 0 ? "left" : "right",
            when.c_str(), room.c_str(), leg_ms_ / 1000);
        if (fabs(turn) > SEEK_ALIGN_DEG) {
            explore_turn_ = true;   // turn that way (the head ahead first), then drive
            align(now, turn, SEEK_SCAN_TILT);
        } else {
            roam(now);
        }
    }
    void explored(unsigned now) {   // turned the way to explore (or toward a hint): drive it, or look
        explore_turn_ = false;
        if (map_look_) { map_look_ = false; map_look_done_ = true; pan = SEEK_SCAN_PAN[0]; tilt = SEEK_SCAN_TILT; rest(N_LOOK, now, true); }   // (rested: the turn measured)
        else if (map_leg_) map_go(now);
        else if (hint_leg_) { pan = 90; tilt = 90; rest(N_HINTGO, now, true); }
        else rest(N_ROAM, now, true);
    }
    // a leg toward floor not seen yet: straight (the lock), the head ahead and level; it stops on the sonar
    // (SEEK_MAP_STOP_CM) or on a wall the map knows just ahead (walls met at a slant give the sonar no echo)
    void map_go(unsigned now) {
        pan = 90;
        tilt = 90;
        rest(N_HINTGO, now, true);
    }
    int looks_here_ = 0;   // looks at unseen floor from looks_x_, looks_y_
    double looks_x_ = 1e9, looks_y_ = 1e9;
    // the map's way on: the nearest floor not looked at lately (or, boxed in, back to open room).
    // False if the map has nowhere to go
    bool map_explore(unsigned now) {
        if (!leg_bumped_) bump_n_ = 0;   // twice running only
        leg_bumped_ = false;
        ExploreMap::Plan p;
        if (plan_.ok) {   // the last goal: reached or looked at by now; if still not seen, not again soon
            int gi, gj;
            bool have = map_.cell(plan_.gx, plan_.gy, gi, gj);
            double gd = hypot(plan_.gx - x_, plan_.gy - y_);
            if (SEEK_GOAL_COMMIT && have && !plan_.look_only && !leg_bumped_ && gd >= SEEK_GOAL_NEAR_CM &&
                goal_legs_ + 1 < SEEK_GOAL_LEGS && !map_.is_seen(gi, gj, now) && !escaped_at_recent(now)) {
                p = map_.plan(x_, y_, now, plan_.gx, plan_.gy);   // on toward it
                if (p.ok) {
                    p.unseen = map_.unseen_around(gi, gj, now);
                    p.look_only = gd < MAP_VIEW_CM * 0.8 && map_.clear_line(x_, y_, plan_.gx, plan_.gy);
                    goal_legs_++;
                }
            }
            if (!p.ok) {
                if (have) map_.mark_tried(gi, gj, now);
                // looked at from in range and still not seen (the view stopped short): not that floor again soon,
                // else the planner sends ROBU to look at it again and again
                if (SEEK_LOOK_ASIDE && have && plan_.look_only && !map_.is_seen(gi, gj, now)) {
                    say("that floor stays unseen from here: setting it aside for %u s\n", SEEK_MAP_ASIDE_MS / 1000);
                    map_.set_aside(plan_.gx, plan_.gy, SEEK_MAP_ASIDE_CM, now, SEEK_MAP_ASIDE_MS);
                }
                goal_legs_ = 0;
            }
        }
        Crumb back;
        if (!p.ok && boxed_in(now, back)) {
            p = map_.plan(x_, y_, now, back.x, back.y);
            if (p.ok) {
                escaped_at_ = now;
                say("boxed in here for %u s: back to open floor (%.0f cm of room) %.0f cm away\n", SEEK_ESCAPE_MS / 1000,
                    std::min(back.room, 999.0), hypot(back.x - x_, back.y - y_));
            }
        }
        if (!p.ok) p = map_.plan(x_, y_, now, -1e9, 0, heading_);
        // a leg the map's bumper would stop at once (the planner lets ROBU start beside something): its goal aside, another
        for (int k = 0; k < 3 && p.ok && !p.look_only; k++) {
            double go = hypot(p.wx - x_, p.wy - y_), way = atan2(p.wy - y_, p.wx - x_) * 180 / M_PI;
            if (fabs(wrap180(way - heading_)) <= SEEK_ALIGN_DEG) way = heading_;   // (no turn that small: driven as it heads)
            if (go < 25 || !map_.wall_ahead(x_, y_, way, std::min(SEEK_MAP_BUMP_CM, go + SEEK_MAP_BUMP_PAST_CM))) break;
            map_.set_aside(p.gx, p.gy, SEEK_MAP_ASIDE_CM, now, SEEK_MAP_ASIDE_MS);
            map_.set_aside(p.wx, p.wy, SEEK_MAP_ASIDE_CM, now, SEEK_MAP_ASIDE_MS);
            p = map_.plan(x_, y_, now, -1e9, 0, heading_);
        }
        // looked at unseen floor from this place SEEK_LOOKS_HERE times already: only a goal to drive to now (ride
        // 20261228_151530 at 521 s: six looks the same way, 19 s)
        if (SEEK_LOOKS_HERE > 0) {
            if (hypot(x_ - looks_x_, y_ - looks_y_) > 15) { looks_here_ = 0; looks_x_ = x_; looks_y_ = y_; }
            for (int k = 0; k < 6 && p.ok && p.look_only && looks_here_ >= SEEK_LOOKS_HERE; k++) {
                if (!k) say("looked from here %d times: somewhere else\n", looks_here_);
                map_.set_aside(p.gx, p.gy, SEEK_MAP_ASIDE_CM, now, SEEK_MAP_ASIDE_MS);
                p = map_.plan(x_, y_, now, -1e9, 0, heading_);
            }
            if (p.ok && p.look_only && looks_here_ >= SEEK_LOOKS_HERE) p.ok = false;
        }
        if (!p.ok) { plan_.ok = false; return false; }
        plan_ = p;
        bool look = p.look_only && !escaped_at_recent(now);
        if (look) looks_here_++;
        double tx = look ? p.gx : p.wx, ty = look ? p.gy : p.wy;
        double turn = wrap180(atan2(ty - y_, tx - x_) * 180 / M_PI - heading_), go = hypot(tx - x_, ty - y_);
        hint_leg_ = false;
        rotated_ = true;
        if (look || go < 25) {   // in view range: turn to it and look
            say("looking at floor not seen yet: %.0f cm away, %.0f degrees %s\n", hypot(p.gx - x_, p.gy - y_), fabs(turn),
                turn > 0 ? "left" : "right");
            map_leg_ = false;
            if (fabs(turn) > SEEK_ALIGN_DEG) { map_look_ = true; explore_turn_ = true; align(now, turn, SEEK_SCAN_TILT); }
            else { map_look_done_ = true; begin_look(now); }
            return true;
        }
        hint_go_cm_ = go;
        map_leg_ = true;
        map_look_ = false;
        say("exploring: floor not seen yet %.0f cm away (%d cells): driving %.0f cm, %.0f degrees %s\n", p.path_cm,
            p.unseen, go, fabs(turn), turn > 0 ? "left" : "right");
        if (fabs(turn) > SEEK_ALIGN_DEG) { explore_turn_ = true; align(now, turn, 90); }
        else { explore_turn_ = false; map_go(now); }
        return true;
    }
    // how far the camera's look counts on the map: to the sensor's reading that way (a wall it did not
    // mark still stops the view), no echo (a wall at a slant, or open): MAP_NO_ECHO_VIEW_CM
    static double view_range(double cm, double most) {
        if (cm <= 0 || cm >= 450) return std::min(most, MAP_NO_ECHO_VIEW_CM);
        return std::min(most, cm + MAP_CELL_CM / 2);
    }
    double cam_speed() const { return av_.edge_rate() * AUTO_MM_PER_EDGE / 10; }   // cm/s ahead
    bool escaped_at_recent(unsigned now) const { return escaped_at_ && now - escaped_at_ < 2000; }
    // every LOOK of the last SEEK_ESCAPE_MS (and ROBU now) within a SEEK_ESCAPE_BOX_CM square: boxed in.
    // back: the latest LOOK place before then, SEEK_ESCAPE_FROM_CM or more away, with long room
    bool boxed_in(unsigned now, Crumb& back) const {
        if (crumbs_.empty() || now - crumbs_.front().t < SEEK_ESCAPE_MS) return false;
        if (escaped_at_ && now - escaped_at_ < SEEK_ESCAPE_MS) return false;
        double x0 = x_, x1 = x_, y0 = y_, y1 = y_;
        for (const Crumb& c : crumbs_)
            if (now - c.t < SEEK_ESCAPE_MS) { x0 = std::min(x0, c.x); x1 = std::max(x1, c.x); y0 = std::min(y0, c.y); y1 = std::max(y1, c.y); }
        if (x1 - x0 > SEEK_ESCAPE_BOX_CM || y1 - y0 > SEEK_ESCAPE_BOX_CM) return false;
        const Crumb* best = nullptr;
        for (auto it = crumbs_.rbegin(); it != crumbs_.rend(); ++it) {
            double d = hypot(it->x - x_, it->y - y_);
            if (d < SEEK_ESCAPE_FROM_CM) continue;
            if (it->room >= SEEK_ROOM_LONG_CM) { best = &*it; break; }
            if (!best || d > hypot(best->x - x_, best->y - y_)) best = &*it;
        }
        if (!best) return false;
        back = *best;
        return true;
    }
    // the doll carried away: its direction or size changing over the last moments it was seen
    bool moved_off() const {
        if (sight_n_ < 3) return false;
        const Sight& last = sights_[(sight_n_ - 1) % SEEK_SIGHTS];
        double p0 = 1e9, p1 = -1e9, t0 = 1e9, t1 = -1e9, f0 = 1e9, f1 = 0;
        int n = 0;
        for (int i = 0; i < std::min(sight_n_, SEEK_SIGHTS); i++) {
            const Sight& s = sights_[i];
            if (last.t - s.t > SEEK_MOVED_MS) continue;
            n++;
            p0 = std::min(p0, s.pan); p1 = std::max(p1, s.pan);
            t0 = std::min(t0, s.tilt); t1 = std::max(t1, s.tilt);
            f0 = std::min(f0, s.fill); f1 = std::max(f1, s.fill);
        }
        return n >= 3 && (p1 - p0 > SEEK_MOVED_DEG || t1 - t0 > SEEK_MOVED_DEG || (f0 > 0 && f1 / f0 > SEEK_MOVED_FILL));
    }
    void start_spin(unsigned now) {   // the head ahead first (ROBU still), then the spin (head still)
        spin_left_ = room_left_ >= room_right_;
        if (std::max(room_left_, room_right_) < SEEK_SPIN_ROOM_CM && !spin_backed_) {   // tight: back off first
            spin_backed_ = true;
            say("little room to turn round (%.0f cm left, %.0f right): backing off first\n", room_left_, room_right_);
            pan = 90;
            tilt = SEEK_SCAN_TILT;
            rest(N_BACKOFF, now, true);
            return;
        }
        spin_backed_ = false;
        if (room_left_ < 1e8 || room_right_ < 1e8)
            say("turning round %s (room %.0f cm left, %.0f right)\n", spin_left_ ? "left" : "right",
                std::min(room_left_, 999.0), std::min(room_right_, 999.0));
        pan = 90;
        tilt = SEEK_SCAN_TILT;
        rest(N_SPIN, now, true);
    }
    void roam(unsigned now) {
        avoid(ROAM, now);
    }
    void add_hint(double world, double dist, unsigned now) {
        hints_[hint_n_++ % SEEK_HINT_KEEP] = {world, dist, now ? now : 1};
    }
    // SEEK_HINT_N hints lately, one way, not chased too often already: turn that way and drive closer
    // (an exploring leg ended by distance), then LOOK. True if it did
    bool hint(unsigned now) {
        if (now < no_drive_until_ || hint_n_ == 0) return false;
        const Hint& h = hints_[(hint_n_ - 1) % SEEK_HINT_KEEP];
        if (now - h.t > 500) return false;
        int n = 0;
        double sx = 0, sy = 0, sd = 0;
        for (int i = 0; i < std::min(hint_n_, SEEK_HINT_KEEP); i++) {
            const Hint& k = hints_[i];
            if (now - k.t > SEEK_HINT_MS || fabs(wrap180(k.world - h.world)) > SEEK_HINT_DEG) continue;
            n++;
            sx += cos(k.world * M_PI / 180);
            sy += sin(k.world * M_PI / 180);
            sd += k.dist;
        }
        if (n < SEEK_HINT_N) return false;
        double world = atan2(sy, sx) * 180 / M_PI, dist = sd / n;
        Chased* c = nullptr;   // driven toward that way lately?
        for (auto& k : chased_)
            if (k.n && now - k.t < SEEK_HINT_FORGET_MS && fabs(wrap180(k.world - world)) <= SEEK_HINT_SAME_DEG) c = &k;
        if (c && dist < c->dist - SEEK_HINT_CLOSER_CM) c->n = 0;   // closer than last time: getting there
        if (c && (c->n >= SEEK_HINT_TRIES || c->all >= SEEK_HINT_MAX_TRIES)) return false;   // something else
        if (!c) {
            c = &chased_[0];   // the oldest slot
            for (auto& k : chased_) if (!k.n || now - k.t >= SEEK_HINT_FORGET_MS || k.t < c->t) c = &k;
            c->n = c->all = 0;
        }
        c->world = world;
        c->dist = dist;
        c->n++;
        c->all++;
        c->t = now ? now : 1;
        hint_n_ = 0;   // fresh ones next time
        double turn = wrap180(world - heading_);
        hint_go_cm_ = std::max(SEEK_HINT_MIN_CM, std::min(SEEK_HINT_MAX_CM, dist - SEEK_HINT_KEEP_CM));
        say("something like Mickey %.0f degrees %s, about %.0f cm away (too far to be sure): going %.0f cm closer to look\n",
            fabs(turn), turn > 0 ? "left" : "right", dist, hint_go_cm_);
        if (av_.on()) av_.stop("going closer to something like Mickey");
        hint_leg_ = true;
        far_ = true;
        far_n_ = 0;
        pursue_x_ = x_ + dist * cos(world * M_PI / 180);
        pursue_y_ = y_ + dist * sin(world * M_PI / 180);
        pursue_xy_t_ = now ? now : 1;
        map_leg_ = map_look_ = false;
        plan_.ok = false;
        rotated_ = true;   // not found there: no turning round, explore on
        if (fabs(turn) > SEEK_ALIGN_DEG) {
            explore_turn_ = true;
            align(now, turn, 90);
        } else {
            explore_turn_ = false;
            pan = 90;
            tilt = 90;
            rest(N_HINTGO, now, true);
        }
        return true;
    }
    void detour(unsigned now) {
        detour_mm_ = odo_mm_;
        avoid(DETOUR, now);
    }
    // on a DETOUR, Mickey in view: nothing in the way to it nearby on the map (once in a while)
    bool way_clear(unsigned now) const {
        if (now - pursue_detour_end_ <= SEEK_PURSUE_DETOUR_AGAIN_MS && pursue_detour_end_) return false;
        double w = heading_ + v_.meas_pan - 90;
        return !map_.wall_ahead(x_, y_, w, SEEK_DETOUR_CLEAR_CM);
    }
    // on a DETOUR to what may be Mickey: far enough past what was in the way, nothing on the map toward it (once in a while)
    bool past_it(unsigned now, unsigned in_state) const {
        double deg, cm;
        return in_state >= SEEK_PURSUE_DETOUR_MS && av_.dir <= 1 &&
               (odo_mm_ - detour_mm_) / 10 >= SEEK_DETOUR_PAST_CM && now - pursue_detour_end_ > SEEK_PURSUE_DETOUR_AGAIN_MS &&
               detour_to(now, deg, cm) && !map_.wall_ahead(x_, y_, heading_ + deg, std::min(SEEK_DETOUR_CLEAR_CM, std::max(12.0, cm - 20)));
    }
    // gone round something: on to what may be Mickey, far off
    bool go_far(unsigned now) {
        double turn, cm;
        if (++far_n_ > SEEK_FAR_TRIES || !detour_to(now, turn, cm) || cm < 1.5 * SEEK_HINT_MIN_CM) return false;
        hint_go_cm_ = std::max(SEEK_HINT_MIN_CM, std::min(SEEK_HINT_MAX_CM, cm - SEEK_HINT_KEEP_CM));
        say("past the obstacle: on to what may be Mickey, %.0f degrees %s, %.0f cm away\n", fabs(turn), turn > 0 ? "left" : "right", cm);
        hint_leg_ = true;
        map_leg_ = map_look_ = false;
        if (fabs(turn) > SEEK_ALIGN_DEG) {
            explore_turn_ = true;
            align(now, turn, 90);
        } else {
            explore_turn_ = false;
            pan = 90;
            tilt = 90;
            rest(N_HINTGO, now, true);
        }
        return true;
    }
    void avoid(State s, unsigned now) {
        enter(s, now, true);
        av_.max_power = SEEK_ROAM_POWER;
        av_.head_still_moving = true;   // its head never moves while ROBU does
        av_.locked = true;              // the straight lock keeps it straight: no trim of its own
        if (!av_.on()) av_.start(rms_, s == ROAM);   // on ROBU's clock, as its steps; roaming: straight on
                                                  // the way chosen (going round something: scan first)
        av_goal_ = av_.goal;
        dir = 0;
    }
};

#endif
