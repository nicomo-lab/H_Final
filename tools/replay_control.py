"""Open-loop replay of the steering law on a recorded lane_run trace.csv.

The camera frames, targets and fits are taken from the recording; only the
steering command is recomputed. Because the car's path is not re-simulated, the
result says what the changed code would have commanded on the same frames, not
where the car would then have gone.

Usage: replay_control.py runs/<name>/trace.csv [--plot-frames A-B]

Variants compared:
  logged  : the kappa column as recorded
  model   : current code rebuilt from the CSV (checks the reconstruction)
  new     : path-curvature FF off (quadratic fit + its hold only) and the
            trim timer reset only on gearbox turns.

Gearbox turn state is not logged. It is inferred from speed_fraction: the
gearbox raises speed on Straight and lowers it in a turn, so a falling value or
0 means turning and a rising value or 1 means straight.
"""
import csv
import math
import sys

FF_SHARE = .6
OVERRIDE_LATERAL = .12
OVERRIDE_MIN = .3
FF_HOLD = .4  # code default was 0.4 s until 2026-12-07; now 1.0 s
TRIM_TAU = 2.0
TRIM_LIMIT = .4
TRIM_STRAIGHT_KAPPA = .2
TRIM_GATE = .3
TRIM_HOLD = 1.0


def feed_forward(pp, fit, lateral):
    if fit is None:
        return pp
    same = fit * pp >= 0
    small_opposite = abs(lateral) <= OVERRIDE_LATERAL and abs(fit) >= OVERRIDE_MIN
    if (same or small_opposite) and abs(fit) > abs(pp):
        return pp + FF_SHARE * (fit - pp)
    return pp


def main():
    path = sys.argv[1]
    rows = list(csv.DictReader(open(path, newline="", encoding="utf-8", errors="replace")))
    has_flags = "ff_held" in rows[0]
    f = lambda r, k: float(r[k])
    prev_sf = None
    prev_t = None
    held, held_age = 0.0, 1e9
    timer, trim = 0.0, 0.0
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
        y = -side * tx
        r2 = tx * tx + tz * tz
        pp = gain * 2 * y / r2 if r2 > 1e-9 else 0.0
        ff_printed = f(r, "kappa_ff")
        held_flag = has_flags and int(r["ff_held"])
        path_flag = has_flags and int(r.get("ff_path", 0) or 0)
        logged_fit = None if ff_printed == 0 and not held_flag else -side * ff_printed
        logged_trim = -side * f(r, "kappa_trim")
        model = feed_forward(pp, logged_fit, y) + logged_trim

        # New variant.
        quad = None if (logged_fit is None or held_flag or path_flag) else logged_fit
        if not turning:
            held, held_age = 0.0, 1e9
            fit_new = quad
        elif quad is not None:
            held, held_age = quad, 0.0
            fit_new = quad
        else:
            held_age += dt
            fit_new = held * (1 - held_age / FF_HOLD) if held != 0 and held_age < FF_HOLD else None
        timer = 0.0 if turning else timer + dt
        learn = (not turning and timer >= TRIM_HOLD and abs(pp) < TRIM_GATE and
                 (quad is None or abs(quad) < TRIM_STRAIGHT_KAPPA))
        if learn:
            trim = max(-TRIM_LIMIT, min(TRIM_LIMIT, trim + dt / TRIM_TAU * pp))
        new = feed_forward(pp, fit_new, y) + trim
        out.append(dict(frame=int(r["frame"]), t=t, reason=r["reason"], turning=turning,
                        logged=f(r, "kappa"), model=-side * model, new=-side * new,
                        pp=-side * pp, trim_new=-side * trim, learn=learn,
                        yclr=f(r, "yellow_clearance"), tx=tx))
    t0 = out[0]["t"]
    err = max(abs(o["logged"] - o["model"]) for o in out)
    close = sum(abs(o["logged"] - o["model"]) < .02 for o in out) / len(out) * 100
    print(f"{path}: {len(out)} driving frames")
    print(f"reconstruction of current code: {close:.1f}% within 0.02, max error {err:.3f}")
    turn = [o for o in out if o["turning"]]
    for name in ("logged", "new"):
        right = sum(o[name] > .3 for o in turn)
        flips = sum(1 for a, b in zip(turn, turn[1:]) if b["frame"] - a["frame"] == 1 and (a[name] > .1) != (b[name] > .1))
        print(f"  {name:6s}: turning frames {len(turn)}, right steer (k>+0.3) {right}, right/left switches {flips}")
    learned = [o for o in out if o["learn"]]
    print(f"  trim (new): learned in {len(learned)} frames, final {out[-1]['trim_new']:+.3f}, "
          f"range {min(o['trim_new'] for o in out):+.3f}..{max(o['trim_new'] for o in out):+.3f}")
    # Trim at the end of every straight stretch (printed sign: + = right bias).
    marks = []
    for a, b in zip(out, out[1:]):
        if not a["turning"] and b["turning"]:
            marks.append(f"{a['frame']}:{a['trim_new']:+.2f}")
    print("  trim before each turn (frame:value):", " ".join(marks))
    if "--plot-frames" in sys.argv:
        lo, hi = map(int, sys.argv[sys.argv.index("--plot-frames") + 1].split("-"))
        print("frame  t     turn reason          pp     logged  new    trim")
        for o in out:
            if lo <= o["frame"] <= hi:
                print(f"{o['frame']:5d} {o['t']-t0:5.2f} {'T' if o['turning'] else '-'}   {o['reason'][:14]:14s} "
                      f"{o['pp']:+.2f}  {o['logged']:+.2f}  {o['new']:+.2f}  {o['trim_new']:+.2f}")


if __name__ == "__main__":
    main()
