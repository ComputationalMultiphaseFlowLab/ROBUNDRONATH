#!/usr/bin/env python3
"""seek_report.py: Find Mickey's edge cases, from rc_remote3's ride logs (~/ROBU_runs/rides/<run>/).

For each run with Find Mickey on it lists how long finding took, and every edge case it can tell
from the logs (events.csv: the seeker's and the avoider's messages; drive.csv: the wheels and the
sonar; system.csv: the Pi's power), then sums them up over all the runs given.

    tools/seek_report.py                       every run in ~/ROBU_runs/rides/ with Find Mickey in it
    tools/seek_report.py ~/ROBU_runs/rides/2026...     these runs
    tools/seek_report.py -v ...                and each run's timeline of edge cases

Edge cases (the tags it prints):
  FIND        how long from on (or from losing the doll) to the next sighting, and to arriving
  FAR         a sighting further than 300 cm (unsure; was it the doll?)
  FALSE?      a sighting lost again within 2.5 s without ROBU reaching it (a likely false one)
  TURN        a turn to the doll: how far it went against what was wanted
  TURN_LOST   the doll not found after a turn to it (a bad turn, or it moved)
  DRIVE_LOST  the doll lost from view while ROBU drove to it
  RETILT      a drive stopped to tilt the head (each "driving to Mickey" while already driving)
  BACKOFF     too close to see: backed off; in view again (ok) or not (fail)
  MOVED       the doll moved away after ROBU got there
  ROAM        roaming: how long, and how it ended
  OBSTACLE    the sensor or the floor camera stopped ROBU close to something (under 20 cm)
  DETOUR      something in the way of a drive
  TIGHT       little room to turn round (backed off first)
  EXPLORE     not found anywhere from here: the way chosen to explore next, and why
  REAR        turned round to look behind (not looked at lately)
  STALL       a wheel powered but not turning (stuck, or against something)
  VIDEO       the video stopped
  POWER       the Pi's supply went low (under-voltage) during the run
"""
import csv
import glob
import os
import re
import sys
from collections import defaultdict

ROOT = os.path.join(os.environ.get("ROBU_RUNS") or os.path.expanduser("~/ROBU_runs"), "rides")

SIGHT = re.compile(r"Find Mickey: (Mickey (\d+) degrees (left|right)(?:, (\d+) cm)?(?: \(moving\))?: turning to it"
                   r"|driving to Mickey(?: \((\d+) cm\))?|Mickey seen)")
TURNED = re.compile(r"turned (\d+) degrees (left|right) \(wanted (\d+), asked (\d+)")
LOSS = re.compile(r"Find Mickey: (Mickey out of view|not found near where it was|Mickey too close to see"
                  r"|Mickey went off|no video)")
ARRIVE = re.compile(r"Find Mickey: at Mickey \((.*?);")


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.reader(f))


def analyse(run, verbose):
    ev = [(int(r[0]), r[1]) for r in read_csv(os.path.join(run, "events.csv"))[1:] if r and r[0].isdigit()]
    if not any("Find Mickey: on" in e for _, e in ev):
        return None
    t_on = next(t for t, e in ev if "Find Mickey: on" in e)
    t_off = next((t for t, e in ev if "Find Mickey: off" in e and t > t_on), ev[-1][0])
    out = defaultdict(list)   # tag -> [(t, text)]
    stats = defaultdict(list)

    def note(tag, t, text):
        out[tag].append((t, text))

    # finding: from on, and from each loss, to the next sighting and the next arrival
    lost_at = t_on
    lost_why = "start"
    driving = False
    last_sight = None    # (t, dist)
    for i, (t, e) in enumerate(ev):
        if t < t_on or t > t_off:
            continue
        m = SIGHT.search(e)
        if m:
            dist = m.group(4) or m.group(5)
            dist = int(dist) if dist else None
            if lost_at is not None:
                dt = (t - lost_at) / 1000
                stats["find_s" if lost_why == "start" else "refind_s"].append(dt)
                note("FIND", t, f"seen {dt:.1f} s after {lost_why}" + (f" ({dist} cm)" if dist else ""))
                lost_at = None
            if dist and dist > 300:
                note("FAR", t, f"sighting at {dist} cm")
            if "driving to Mickey" in e:
                if driving:
                    note("RETILT", t, "drive stopped and restarted (head re-tilted, or a short drive)")
                driving = True
            last_sight = (t, dist)
        if "turned" in e and "wanted" in e:
            mt = TURNED.search(e)
            if mt:
                got, want, asked = int(mt.group(1)), int(mt.group(3)), int(mt.group(4))
                side = mt.group(2)
                stats["turn_err_" + side].append(got - want)
                note("TURN", t, f"{side} {got} for {want} wanted (asked {asked}): {got - want:+d}")
                nxt = next(((t2, e2) for t2, e2 in ev[i + 1:] if t2 - t < 3500 and
                            ("not found near" in e2 or "driving to" in e2 or "at Mickey" in e2 or "turning to it" in e2)),
                           None)
                if nxt and "not found near" in nxt[1]:
                    note("TURN_LOST", t, f"not found after turning {got} {side} (for {want})")
        if "at Mickey" in e:
            driving = False
            ma = ARRIVE.search(e)
            if lost_at is not None and lost_why != "start":   # in view again (after backing off): found
                stats["refind_s"].append((t - lost_at) / 1000)
            lost_at = None
            stats["arrive"].append(t)
            note("FIND", t, "arrived: " + (ma.group(1) if ma else e))
        if "out of view: stopping" in e:
            note("DRIVE_LOST", t, "lost while driving")
            driving = False
        if "lining up again" in e:
            driving = False
        m = LOSS.search(e)
        if m and lost_at is None:
            lost_at, lost_why = t, m.group(1).lower()
        if "too close to see" in e:   # backed off: seen again (any way) before it counts as lost?
            nxt = next(((t2, e2) for t2, e2 in ev[i + 1:] if t2 - t < 8000 and
                        ("at Mickey" in e2 or SIGHT.search(e2) or "not found near" in e2 or "went off" in e2)), None)
            ok = bool(nxt) and ("at Mickey" in nxt[1] or bool(SIGHT.search(nxt[1])))
            stats["backoff_ok" if ok else "backoff_fail"].append(t)
            note("BACKOFF", t, "backed off: " + ("in view again" if ok else "NOT found again"))
        if "moved away" in e:
            note("MOVED", t, e.split("Find Mickey: ")[-1])
        if "roaming the room" in e or "Find Mickey: exploring" in e:   # older logs / exploring legs
            end = next(((t2, e2) for t2, e2 in ev[i + 1:] if "avoider: Obstacle avoidance off" in e2 or
                        "Find Mickey: off" in e2), (t_off, "test end"))
            stats["roam_s"].append((end[0] - t) / 1000)
            note("ROAM", t, f"{(end[0] - t) / 1000:.1f} s, ended: {end[1].split(': ')[-1]}")
        mo = re.search(r"obstacle (\d+) cm ahead: stopping", e)
        if mo and int(mo.group(1)) < 20:
            note("OBSTACLE", t, f"stopped {mo.group(1)} cm from something (floor camera)")
        if "Find Mickey: exploring" in e:
            note("EXPLORE", t, e.split("Find Mickey: ")[-1])
        if "turning round to look behind" in e:
            note("REAR", t, "turned round to look behind")
        if "obstacle avoidance stopped: looking from here" in e:
            note("OBSTACLE", t, "obstacle avoidance stopped (sensor): looking from here, driving again later")
        if "little room to turn round" in e:
            note("TIGHT", t, e.split("Find Mickey: ")[-1])
        if "going round it" in e or "something close ahead" in e:
            note("DETOUR", t, e.split("Find Mickey: ")[-1])
        if "no video" in e:
            back = next((t2 for t2, e2 in ev[i + 1:] if "Find Mickey" in e2 and "no video" not in e2), t_off)
            note("VIDEO", t, f"video stopped (next step {(back - t) / 1000:.1f} s later)")

    # likely false sightings: seen, then lost within 2.5 s, never arriving in between
    for tag_t, text in list(out["FIND"]):
        if not text.startswith("seen"):
            continue
        nxt = next(((t2, e2) for t2, e2 in ev if tag_t < t2 < tag_t + 2500 and
                    ("at Mickey" in e2 or LOSS.search(e2))), None)
        if nxt and "at Mickey" not in nxt[1]:
            note("FALSE?", tag_t, f"lost {(nxt[0] - tag_t) / 1000:.1f} s after the sighting ({text.split('(')[-1].rstrip(')') if '(' in text else 'no distance'})")

    # wheels: stalls (powered, not turning) and the sonar's closest reading while driving
    drive = read_csv(os.path.join(run, "drive.csv"))
    if drive:
        h = {k: i for i, k in enumerate(drive[0])}
        stall_t = None
        closest = None
        for r in drive[1:]:
            if len(r) < len(h) or r[h["type"]] != "tele":
                continue
            t = int(r[0])
            if t < t_on or t > t_off:
                continue
            st = r[h["stalled"]]
            if st not in ("", "0"):
                if stall_t is None or t - stall_t > 2000:
                    note("STALL", t, {"1": "left", "2": "right", "3": "both"}.get(st, st) + " wheel stalled")
                stall_t = t
            try:
                cm = float(r[h["reading_cm"]])
                moving = int(r[h["pwm_left"]] or 0) > 0 or int(r[h["pwm_right"]] or 0) > 0
            except ValueError:
                continue
            if moving and 0 < cm < 400 and (closest is None or cm < closest[1]):
                closest = (t, cm)
        if closest:
            stats["closest_cm"].append(closest[1])
            if closest[1] < 20:
                note("OBSTACLE", closest[0], f"sonar {closest[1]:.0f} cm while moving (closest in the run)")

    # power
    for r in read_csv(os.path.join(run, "system.csv"))[1:]:
        try:
            t, thr = int(r[0]), int(r[3], 16)
        except (ValueError, IndexError):
            continue
        if t_on <= t <= t_off and thr & 0x1:
            note("POWER", t, f"under-voltage now (throttled {r[3]})")
            break

    name = os.path.basename(run.rstrip("/"))
    print(f"\n== {name}  Find Mickey {(t_off - t_on) / 1000:.0f} s")
    order = ["FIND", "FAR", "FALSE?", "TURN", "TURN_LOST", "DRIVE_LOST", "RETILT", "BACKOFF", "MOVED", "ROAM",
             "OBSTACLE", "DETOUR", "TIGHT", "EXPLORE", "REAR", "STALL", "VIDEO", "POWER"]
    counts = {k: len(out[k]) for k in order if out[k]}
    print("   " + "  ".join(f"{k} {v}" for k, v in counts.items()))
    if stats["find_s"]:
        print(f"   first sighting {stats['find_s'][0]:.1f} s; arrived first at "
              f"{(stats['arrive'][0] - t_on) / 1000:.1f} s" if stats["arrive"] else
              f"   first sighting {stats['find_s'][0]:.1f} s; never arrived")
    if stats["refind_s"]:
        rf = stats["refind_s"]
        print(f"   re-found {len(rf)} times: median {sorted(rf)[len(rf) // 2]:.1f} s, worst {max(rf):.1f} s")
    if verbose:
        rows = sorted((t, k, x) for k in order for t, x in out[k])
        for t, k, x in rows:
            print(f"   {(t - t_on) / 1000:6.1f}  {k:10s} {x}")
    return out, stats


def main():
    args = [a for a in sys.argv[1:] if a != "-v"]
    verbose = "-v" in sys.argv
    runs = args or sorted(d for d in glob.glob(os.path.join(ROOT, "2*")) if os.path.isdir(d))
    total = defaultdict(int)
    allstats = defaultdict(list)
    n = 0
    for run in runs:
        r = analyse(run, verbose)
        if not r:
            continue
        n += 1
        out, stats = r
        for k, v in out.items():
            total[k] += len(v)
        for k, v in stats.items():
            allstats[k] += v
    print(f"\n== all {n} runs")
    print("   " + "  ".join(f"{k} {v}" for k, v in sorted(total.items(), key=lambda kv: -kv[1])))
    for side in ("left", "right"):
        e = allstats["turn_err_" + side]
        if e:
            print(f"   turns {side}: {len(e)}, error (got - wanted) median {sorted(e)[len(e) // 2]:+d}, "
                  f"range {min(e):+d} to {max(e):+d}")
    for k in ("find_s", "refind_s"):
        v = allstats[k]
        if v:
            print(f"   {k}: {len(v)}, median {sorted(v)[len(v) // 2]:.1f} s, worst {max(v):.1f} s")
    ok, fail = len(allstats["backoff_ok"]), len(allstats["backoff_fail"])
    if ok + fail:
        print(f"   back-offs: {ok} in view again, {fail} not")


if __name__ == "__main__":
    main()
