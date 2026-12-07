"""Open-loop replay of longer feed-forward holds inside turns.

Only the steering command is recomputed from a recorded trace.csv; the car's path
is not re-simulated, so a changed command does not move the later frames. The
result says what each variant would have commanded on the same frames.

Usage: python -I tools/replay_ff_hold.py runs/<a>/trace.csv [runs/<b>/trace.csv ...]
       add --window A-B to print frames A..B of the last file.

Variants:
  now      : current code, hold 0.4 s fading linearly to 0
  fade1s   : hold 1.0 s fading linearly to 0
  const1s  : hold 1.0 s at the full last value, then drop to 0

Turn state is not logged; it is inferred from speed_fraction as in
replay_control.py (the gearbox lowers speed in a turn and raises it on Straight).
Printed sign: positive kappa = right turn. The track's curves are left turns, so
in turn frames a right command (k > +0.3) is taken as wrong and a weak command
(-0.5 < k <= +0.3) as under-steer. A right-hand bend, if the track has one, would
be counted wrongly by both measures.
"""
import csv
import sys

FF_SHARE = .6
OVERRIDE_LATERAL = .12
OVERRIDE_MIN = .3
VARIANTS = {"now": (.4, True), "fade1s": (1.0, True), "const1s": (1.0, False)}


def feed_forward(pp, fit, lateral):
    if fit is None:
        return pp
    same = fit * pp >= 0
    small_opposite = abs(lateral) <= OVERRIDE_LATERAL and abs(fit) >= OVERRIDE_MIN
    if (same or small_opposite) and abs(fit) > abs(pp):
        return pp + FF_SHARE * (fit - pp)
    return pp


def replay(path):
    rows = list(csv.DictReader(open(path, newline="", encoding="utf-8", errors="replace")))
    f = lambda r, k: float(r[k])
    state = {name: [0.0, 1e9] for name in VARIANTS}
    prev_sf = prev_t = None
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
        printed = f(r, "kappa_ff")
        held_flag = int(r.get("ff_held", 0) or 0)
        path_flag = int(r.get("ff_path", 0) or 0)
        quad = None if (printed == 0 and not held_flag) or held_flag or path_flag else -side * printed
        trim = -side * f(r, "kappa_trim")
        o = dict(frame=int(r["frame"]), turning=turning, logged=f(r, "kappa"), pp=-side * pp, tx=tx)
        for name, (hold, fade) in VARIANTS.items():
            st = state[name]
            if not turning:
                st[0], st[1] = 0.0, 1e9
                fit = quad
            elif quad is not None:
                st[0], st[1] = quad, 0.0
                fit = quad
            else:
                st[1] += dt
                if st[0] != 0 and st[1] < hold:
                    fit = st[0] * (1 - st[1] / hold) if fade else st[0]
                else:
                    fit = None
            o[name] = -side * (feed_forward(pp, fit, y) + trim)
            o[name + "_held"] = fit is not None and quad is None
            o[name + "_fit"] = None if fit is None else -side * fit
        out.append(o)
    return out


def main():
    files = [a for a in sys.argv[1:] if a.endswith(".csv")]
    last = None
    for path in files:
        out = replay(path)
        last = out
        turn = [o for o in out if o["turning"]]
        err = max(abs(o["logged"] - o["now"]) for o in out)
        print(f"{path}: {len(out)} driving frames, {len(turn)} turn frames, reconstruction max error {err:.3f}")
        for name in VARIANTS:
            right = sum(o[name] > .3 for o in turn)
            weak = sum(-.5 < o[name] <= .3 for o in turn)
            held = [o for o in turn if o[name + "_held"]]
            held_right = sum(o[name + "_fit"] > 0 for o in held)
            changed = sum(abs(o[name] - o["now"]) > .05 for o in turn)
            print(f"  {name:8s} right {right:3d}  weak {weak:3d}  held frames {len(held):3d} "
                  f"(right-signed {held_right:2d})  changed vs now {changed:3d}")
    if "--window" in sys.argv and last:
        lo, hi = map(int, sys.argv[sys.argv.index("--window") + 1].split("-"))
        print("frame turn  tx     pp     now    fade1s const1s")
        for o in last:
            if lo <= o["frame"] <= hi:
                print(f"{o['frame']:5d}  {'T' if o['turning'] else '-'}  {o['tx']:+.2f}  {o['pp']:+.2f}  "
                      f"{o['now']:+.2f}  {o['fade1s']:+.2f}  {o['const1s']:+.2f}")


if __name__ == "__main__":
    main()
