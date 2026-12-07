"""Open-loop check of when the straight-section trim would learn.

Only the learning gate is replayed on a recorded trace.csv. The car's path is not
re-simulated: once a trim is learned the real car would move toward the centre and
pure pursuit would shrink, but the recorded aims do not. So the integrated value
here keeps growing and is NOT the value the car would settle at. What this does show:
  - in which frames each gate would learn (straights only, not curve exits?)
  - the steady command in those frames (mean logged kappa = the pull the trim must
    cancel), and whether its sign is the same in every run and every straight.

Usage: python -I tools/replay_trim.py runs/<a>/trace.csv [...] [--spans]

Gates (printed sign: + = right):
  now    : current code. Gearbox straight and |fit| < 0.2 (when valid), and that
           has lasted 1 s; |pure pursuit| < 0.3.
  steady : timer reset only by a gearbox turn (1 s after it), both lines seen,
           |fit| < 0.2 when valid, |pure pursuit| < 0.3, |aim| <= 0.12 and the aim
           changed by less than 0.02 over the last 0.3 s (the car is not still
           returning from a curve).
"""
import csv
import statistics
import sys

HOLD = 1.0
STRAIGHT_FIT = .2
GATE = .3
AIM_MAX = .12
STEADY_WINDOW = .3
STEADY_CHANGE = .02
TAU = 2.0
LIMIT = .4


def replay(path):
    rows = list(csv.DictReader(open(path, newline="", encoding="utf-8", errors="replace")))
    f = lambda r, k: float(r[k])
    prev_sf = prev_t = None
    t_now = t_steady = 0.0
    trim = {"now": 0.0, "steady": 0.0}
    hist = []
    out = []
    for r in rows:
        t = int(r["received_ms"]) / 1000
        dt = 0.0 if prev_t is None else min(max(t - prev_t, 0.0), .2)
        prev_t = t
        if not r["reason"].startswith("DT_"):
            continue
        side = int(float(r["white_side"])) or 1
        sf = f(r, "speed_fraction")
        turning = sf <= 1e-3 or (prev_sf is not None and sf < prev_sf - 1e-6)
        prev_sf = sf
        tx, tz, gain = f(r, "target_x"), f(r, "target_z"), f(r, "steering_gain")
        r2 = tx * tx + tz * tz
        pp = gain * 2 * (-side * tx) / r2 if r2 > 1e-9 else 0.0  # internal sign
        ff = f(r, "kappa_ff")
        fit_ok = ff == 0 or abs(ff) < STRAIGHT_FIT  # 0 = no fit logged
        paired = r["reason"] == "DT_PAIRED_PATH"
        hist.append((t, tx))
        while hist and hist[0][0] < t - STEADY_WINDOW - 1e-6:
            hist.pop(0)
        steady_aim = len(hist) >= 3 and hist[-1][0] - hist[0][0] >= STEADY_WINDOW - .05 and \
            max(abs(tx - h[1]) for h in hist) < STEADY_CHANGE
        road_straight = not turning and fit_ok
        t_now = t_now + dt if road_straight else 0.0
        learn_now = road_straight and t_now >= HOLD and abs(pp) < GATE
        t_steady = 0.0 if turning else t_steady + dt
        learn_steady = (not turning and t_steady >= HOLD and paired and fit_ok and
                        abs(pp) < GATE and abs(tx) <= AIM_MAX and steady_aim)
        for name, learn in (("now", learn_now), ("steady", learn_steady)):
            if learn:
                trim[name] = max(-LIMIT, min(LIMIT, trim[name] + dt / TAU * pp))
        out.append(dict(frame=int(r["frame"]), t=t, turning=turning, tx=tx,
                        k=f(r, "kappa"), now=learn_now, steady=learn_steady,
                        trim_now=-side * trim["now"], trim_steady=-side * trim["steady"]))
    return out


def spans(out, key):
    res, start, prev = [], None, None
    for o in out:
        if o[key] and start is None:
            start = o
        if not o[key] and start is not None:
            res.append((start, prev))
            start = None
        prev = o
    if start is not None:
        res.append((start, prev))
    return res


def main():
    for path in [a for a in sys.argv[1:] if a.endswith(".csv")]:
        out = replay(path)
        print(path)
        for key in ("now", "steady"):
            L = [o for o in out if o[key]]
            if not L:
                print(f"  {key:6s}: learns in 0 frames")
                continue
            per_span = []
            for a, b in spans(out, key):
                seg = [o for o in out if a["frame"] <= o["frame"] <= b["frame"]]
                if b["t"] - a["t"] >= .2:
                    per_span.append(f"{a['frame']}-{b['frame']}({b['t']-a['t']:.1f}s k{statistics.mean(o['k'] for o in seg):+.2f})")
            print(f"  {key:6s}: learns in {len(L)} frames ({sum(1 for _ in spans(out, key))} spans); "
                  f"logged k there mean {statistics.mean(o['k'] for o in L):+.3f}, aim mean {statistics.mean(o['tx'] for o in L):+.3f}")
            if "--spans" in sys.argv:
                print("          " + " ".join(per_span))


if __name__ == "__main__":
    main()
