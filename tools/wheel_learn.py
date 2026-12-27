#!/usr/bin/env python3
"""wheel_learn.py: learn how ROBU's wheels follow their power, from the wheel logs rc_remote3
keeps on this computer (~/ROBU_runs/rides/wheels_*.csv, wheel_log.h), to make ROBU drive straight.

For each wheel and direction (ahead, back):
  * speed against PWM in steady driving (past the start, power steady): a table, and a straight
    line fit  speed = gain * (pwm - dead)  (dead: the PWM where it would stop)
  * the PWM ratio (right / left) that gives both wheels the same speed, at the powers of
    wheel_lock.h's table (350-500 every 25, 1024): what straight_cal measures, from ordinary driving
Also, per direction, with and without the straight lock:
  * the start: how far apart the wheels get in the first 0.6 s (the front caster's kick)
  * the coasting after a stop, per wheel
  * the heading change of each straight drive (from the encoders: 2.2 degrees an edge)

  python3 tools/wheel_learn.py [wheels_*.csv ...]        (default: every ~/ROBU_runs/rides/wheels_*.csv)
  python3 wheel_learn.py --cal ...                 also print the ratios as wheel_cal.txt lines

Encoder edges: 40 a wheel turn, 5.1 mm each. Speeds are in edges a second (x 5.1 = mm/s).
"""
import csv, glob, os, sys
import numpy as np

DEG_PER_EDGE = 2.2
POWERS = [350, 375, 400, 425, 450, 475, 500, 1024]   # as wheel_lock.h
START_MS = 600        # a drive's start: the first this many ms
SETTLE_MS = 400       # steady samples: at least this long after the start ...
WINDOW_MS = 150       # ... speed over this window, the PWM steady in it
PWM_STEADY = 12       # "steady": each wheel's PWM within this of its present value
BIN = 25              # PWM table bins


def load(paths):
    """Samples as arrays, split into runs (RCBot3 restarted: its clock went back)."""
    runs = []
    for p in paths:
        with open(p) as f:
            rows = [r for r in csv.DictReader(f)]
        cols = ["robu_ms", "dir", "base", "pwm_left", "pwm_right", "edges_left", "edges_right", "balance", "lock", "auto"]
        a = np.array([[float(r[c]) for c in cols] for r in rows]) if rows else np.zeros((0, len(cols)))
        if not len(a):
            continue
        cuts = [0] + [i for i in range(1, len(a)) if a[i, 0] < a[i - 1, 0]] + [len(a)]
        for s, e in zip(cuts[:-1], cuts[1:]):
            if e - s > 5:
                runs.append((os.path.basename(p), a[s:e]))
    return runs


def drives(a):
    """(start, end) index ranges of straight drives (dir 1 or 4 without a break)."""
    out, i, n = [], 0, len(a)
    while i < n:
        d = a[i, 1]
        if d in (1, 4):
            j = i
            while j + 1 < n and a[j + 1, 1] == d and a[j + 1, 0] - a[j, 0] < 200:
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def steady_points(runs):
    """(dir, wheel, pwm, speed) in steady driving, without obstacle avoidance."""
    pts = []
    for _, a in runs:
        t = a[:, 0]
        for s, e in drives(a):
            d = int(a[s, 1])
            for i in range(s, e + 1):
                if t[i] - t[s] < SETTLE_MS or a[i, 9]:
                    continue
                j = i
                while j > s and t[i] - t[j] < WINDOW_MS:
                    j -= 1
                if t[i] - t[j] < WINDOW_MS * 0.8:
                    continue
                for w, (pc, ec) in enumerate([(3, 5), (4, 6)]):
                    seg = a[j:i + 1, pc]
                    if np.max(np.abs(seg - a[i, pc])) > PWM_STEADY:
                        continue
                    v = (a[i, ec] - a[j, ec]) / ((t[i] - t[j]) / 1000.0)
                    pts.append((d, w, a[i, pc], v))
    return np.array(pts) if pts else np.zeros((0, 4))


def curve(pts, d, w):
    """Binned median speed against PWM (bins with enough samples), and a line fit."""
    sel = pts[(pts[:, 0] == d) & (pts[:, 1] == w)]
    if not len(sel):
        return [], None
    bins = {}
    for _, _, p, v in sel:
        bins.setdefault(int(p // BIN), []).append((p, v))
    # each bin at the median PWM of its samples (not the bin's middle)
    table = [(float(np.median([p for p, _ in pv])), float(np.median([v for _, v in pv])), len(pv))
             for _, pv in sorted(bins.items()) if len(pv) >= 5]
    fit = None
    moving = [(b, v) for b, v, _ in table if v > 5]
    if len(moving) >= 2:
        x = np.array([b for b, _ in moving]); y = np.array([v for _, v in moving])
        g, c = np.polyfit(x, y, 1)
        if g > 0:
            fit = (g, -c / g)   # gain (edges/s per PWM), dead PWM
    return table, fit


def pwm_for(table, v):
    """The PWM giving speed v (interpolated in the table, made monotonic), or None."""
    if len(table) < 2:
        return None
    p = np.array([b for b, _, _ in table], float)
    s = np.maximum.accumulate(np.array([x for _, x, _ in table], float))
    if v < s[0] or v > s[-1]:
        return None
    return float(np.interp(v, s, p))


def speed_at(table, p):
    if len(table) < 2:
        return None
    b = np.array([x for x, _, _ in table], float)
    if p < b[0] or p > b[-1]:
        return None
    return float(np.interp(p, b, np.maximum.accumulate(np.array([x for _, x, _ in table], float))))


def main():
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    paths = args or sorted(glob.glob(os.path.join(os.environ.get("ROBU_RUNS") or os.path.expanduser("~/ROBU_runs"), "rides", "wheels_*.csv")))
    if not paths:
        print("No wheel logs (~/ROBU_runs/rides/wheels_*.csv): drive ROBU with rc_remote3 first.")
        return
    runs = load(paths)
    n = sum(len(a) for _, a in runs)
    secs = sum((a[-1, 0] - a[0, 0]) / 1000.0 for _, a in runs)
    print("%d files, %d runs, %d samples (%.0f s of driving and coasting)" % (len(paths), len(runs), n, secs))

    pts = steady_points(runs)
    ratios = {}
    for d, name in [(1, "ahead"), (4, "back")]:
        print("\n== %s: steady speed (edges/s) against PWM ==" % name)
        tl, fl = curve(pts, d, 0)
        tr, fr = curve(pts, d, 1)
        for w, t, f in [("left", tl, fl), ("right", tr, fr)]:
            row = "  ".join("%.0f:%.0f(%d)" % (b, v, c) for b, v, c in t) or "no steady samples yet"
            print("  %-5s %s" % (w, row))
            if f:
                print("        fit: speed = %.3f x (pwm - %.0f)" % f)
        print("  right/left PWM for equal speed, where both wheels have data:")
        for b, v, c in tl:
            pr = pwm_for(tr, v)
            if pr and v > 5:
                print("    left %4.0f -> %3.0f edges/s; right needs %4.0f: ratio %.3f  (%d samples)" % (b, v, pr, pr / b, c))
        print("  at the table's powers (wheel_lock.h):")
        ratios[name] = {}
        for p in POWERS:
            v = speed_at(tl, p)
            pr = pwm_for(tr, v) if v is not None else None
            if pr:
                ratios[name][p] = pr / p
                print("    left %4d -> %.0f edges/s; right needs %4.0f: ratio %.3f" % (p, v, pr, pr / p))
            else:
                print("    left %4d: not enough data" % p)

    print("\n== starts, coasting, heading (manual driving) ==")
    for d, name in [(1, "ahead"), (4, "back")]:
        for lock in (0, 1):
            kicks, coast, heads = [], [], []
            for _, a in runs:
                t = a[:, 0]
                for s, e in drives(a):
                    if int(a[s, 1]) != d or a[s, 9] or (a[s, 8] > 0) != bool(lock):
                        continue
                    if s > 0 and a[s - 1, 1] != 0:
                        continue   # not from a stop
                    k = s
                    while k < e and t[k] - t[s] < START_MS:
                        k += 1
                    if t[k] - t[s] >= START_MS * 0.8:
                        dl, dr = a[k, 5] - a[s, 5], a[k, 6] - a[s, 6]
                        kicks.append(dl - dr)
                    sign = 1 if d == 1 else -1
                    heads.append(sign * ((a[e, 6] - a[s, 6]) - (a[e, 5] - a[s, 5])) * DEG_PER_EDGE)
                    m = e + 1
                    while m < len(a) and a[m, 1] == 0 and t[m] - t[e] < 1000:
                        m += 1
                    if m - 1 > e and t[m - 1] - t[e] > 500:
                        coast.append((a[m - 1, 5] - a[e, 5], a[m - 1, 6] - a[e, 6]))
            if not heads:
                continue
            print("  %-5s lock %s: %d drives" % (name, "on " if lock else "off", len(heads)))
            if kicks:
                k = np.array(kicks)
                print("    start (first %.1f s), left - right edges: mean %+.1f, spread %.1f, worst %+.0f (%.0f deg)"
                      % (START_MS / 1000.0, k.mean(), k.std(), k[np.argmax(np.abs(k))], abs(k[np.argmax(np.abs(k))]) * DEG_PER_EDGE))
            if coast:
                c = np.array(coast)
                print("    coasting after the stop: left %.1f, right %.1f edges (left - right %+.1f, %.0f deg)"
                      % (c[:, 0].mean(), c[:, 1].mean(), (c[:, 0] - c[:, 1]).mean(), abs((c[:, 0] - c[:, 1]).mean()) * DEG_PER_EDGE))
            h = np.array(heads)
            print("    heading change per drive (+ left): mean %+.1f deg, spread %.1f, worst %+.0f" % (h.mean(), h.std(), h[np.argmax(np.abs(h))]))

    if "--cal" in sys.argv:
        print("\n# wheel_cal.txt lines (right/left PWM for equal speed; powers without data keep 1.0)")
        for name in ("ahead", "back"):
            for p in POWERS:
                print("%s %d %.4f" % (name, p, ratios.get(name, {}).get(p, 1.0)))


if __name__ == "__main__":
    main()
