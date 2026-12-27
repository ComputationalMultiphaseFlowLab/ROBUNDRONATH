#!/usr/bin/env python3
# hard_negatives.py: collect hard-negative frames for retraining the Mickey model, from a recorded ride.
#
# A hard negative is a whole frame in which the Mickey model drew a doll box on something that is not the doll
# (an air purifier's grille, a vacuum cleaner, a foot: ride 20261227_102818). Trained on such frames with no
# doll label, the model learns to leave them alone. Frames are taken where
#   - the ride's mickey.csv marks the track doubted or set aside (the general model never agreed: VERIFY in
#     vision/follow_target.h; rides from 2026-12-27 on), or
#   - a box falls in a time window given by hand (--false, seconds of the ride's clock), for older rides or
#     for false boxes that were never doubted.
# Each frame is copied once (at most one every --gap ms), with its false boxes in boxes.csv, so a label tool
# can check them by eye before training.
#
#   python3 tools/hard_negatives.py ~/ROBU_runs/rides/20261227_102818 --false 48-527 1505-1512
#   (out: ~/ROBU_runs/datasets/hard_negatives/<ride>/)
import argparse, bisect, csv, os, shutil

ap = argparse.ArgumentParser()
ap.add_argument("ride")
ap.add_argument("--false", nargs="*", default=[], help="time windows (s) where every Mickey box is false: A-B ...")
ap.add_argument("--out", default=os.path.expanduser("~/ROBU_runs/datasets/hard_negatives"))
ap.add_argument("--gap", type=int, default=300, help="at most one frame this often (ms)")
ap.add_argument("--min-score", type=float, default=0.25)
a = ap.parse_args()

ride = os.path.abspath(os.path.expanduser(a.ride))
name = os.path.basename(ride.rstrip("/"))
wins = [tuple(float(v) * 1000 for v in w.split("-")) for w in a.false]
frames = sorted(int(f[:-4]) for f in os.listdir(os.path.join(ride, "frames")) if f.endswith(".jpg"))
out = os.path.join(a.out, name)
os.makedirs(out, exist_ok=True)
rows, last, n_box = [], -10**9, 0
for x in csv.DictReader(open(os.path.join(ride, "mickey.csv"))):
    t = int(x["t_ms"])
    flagged = x.get("doubted") == "1" or x.get("rejected") == "1"
    hand = any(lo <= t <= hi for lo, hi in wins)
    if not (flagged or hand) or not x["boxes"] or t - last < a.gap:
        continue
    boxes = []
    for b in x["boxes"].split(";"):
        p = b.split(":")
        if len(p) == 5 and float(p[0]) >= a.min_score:
            boxes.append(p)
    if not boxes:
        continue
    i = bisect.bisect_right(frames, t) - 1   # the newest frame by the detection's time
    if i < 0:
        continue
    f = "%08d.jpg" % frames[i]
    shutil.copy2(os.path.join(ride, "frames", f), os.path.join(out, f))
    for p in boxes:
        rows.append([f, t, p[0], p[1], p[2], p[3], p[4], "doubted" if flagged else "by hand"])
        n_box += 1
    last = t
with open(os.path.join(out, "boxes.csv"), "w", newline="") as fo:
    w = csv.writer(fo)
    w.writerow(["frame", "t_ms", "score", "x", "y", "w", "h", "why"])
    w.writerows(rows)
print("%s: %d frames, %d false boxes -> %s" % (name, len(set(r[0] for r in rows)), n_box, out))
