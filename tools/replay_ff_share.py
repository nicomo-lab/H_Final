"""Open-loop replay: follow a strong curve fit fully when the aim is on the other side.

Only the steering command is recomputed from a recorded trace.csv; the car's path is
not re-simulated, so a changed command does not move the later frames.

Usage: python -I tools/replay_ff_share.py runs/<a>/trace.csv [...] [--window A-B]

Rule now (curve_follow.hpp): with a fit, kappa = pp + 0.6*(fit - pp) when pure
pursuit (pp) leans the same way, or leans the other way with the aim within the
override lateral (0.12, white-only 0.30) and |fit| >= 0.3; only if |fit| > |pp|.
Variants "oppNN": additionally, when pp and the fit point opposite ways and
|fit| >= NN/100, kappa = fit (share 1.0), whatever the aim's lateral offset.

The logged kappa_ff is the fit actually used (fresh, held or path), so it is taken
as is. white_only is approximated as DT_WHITE_PATH with no yellow clearance logged.
The yellow guard (off by default) is not modelled. Printed sign: + = right turn.
"""
import csv
import sys

SHARE = .6
OVERRIDE_LATERAL = .12
OVERRIDE_WHITE = .30
OVERRIDE_MIN = .3
VARIANTS = {"opp100": 1.0, "opp50": .5}


def command(pp, fit, y, white_only, strong):
    if fit is None:
        return pp
    lateral = max(OVERRIDE_LATERAL, OVERRIDE_WHITE) if white_only else OVERRIDE_LATERAL
    same = fit * pp >= 0
    if strong is not None and not same and abs(fit) >= strong:
        return fit
    small_opposite = abs(y) <= lateral and abs(fit) >= OVERRIDE_MIN
    if (same or small_opposite) and abs(fit) > abs(pp):
        return pp + SHARE * (fit - pp)
    return pp


def replay(path):
    out = []
    for r in csv.DictReader(open(path, newline="", encoding="utf-8", errors="replace")):
        if not r["reason"].startswith("DT_"):
            continue
        f = lambda k: float(r[k])
        side = int(f("white_side")) or 1
        tx, tz, gain = f("target_x"), f("target_z"), f("steering_gain")
        y = -side * tx
        r2 = tx * tx + tz * tz
        pp = gain * 2 * y / r2 if r2 > 1e-9 else 0.0
        printed = f("kappa_ff")
        fit = None if printed == 0 else -side * printed
        trim = -side * f("kappa_trim")
        white_only = r["reason"] == "DT_WHITE_PATH" and f("yellow_clearance") < 0
        o = dict(frame=int(r["frame"]), reason=r["reason"], tx=tx, ff=printed, logged=f("kappa"),
                 sf=f("speed_fraction"), early=r.get("early_slow") == "1")
        o["now"] = -side * (command(pp, fit, y, white_only, None) + trim)
        for name, strong in VARIANTS.items():
            o[name] = -side * (command(pp, fit, y, white_only, strong) + trim)
        out.append(o)
    return out


def main():
    files = [a for a in sys.argv[1:] if a.endswith(".csv")]
    last = None
    for path in files:
        out = last = replay(path)
        err = sorted(abs(o["logged"] - o["now"]) for o in out)
        print(f"{path}: {len(out)} frames, reconstruction |err| median {err[len(err)//2]:.3f}, "
              f"over 0.05 in {sum(e > .05 for e in err)}")
        for name in VARIANTS:
            ch = [o for o in out if abs(o[name] - o["now"]) > .05]
            left = [o for o in ch if o["ff"] < 0]
            right = [o for o in ch if o["ff"] > 0]
            straight = [o for o in ch if o["sf"] > .99 and not o["early"]]
            paired = [o for o in ch if o["reason"] == "DT_PAIRED_PATH"]
            gain = [o[name] / o["now"] for o in left if o["now"] < -.05]
            print(f"  {name}: changed {len(ch)} (left fit {len(left)}, right fit {len(right)}), "
                  f"at full speed {len(straight)}, paired {len(paired)}; "
                  f"left-fit command now->new mean {sum(o['now'] for o in left)/max(len(left),1):+.2f}->"
                  f"{sum(o[name] for o in left)/max(len(left),1):+.2f}")
            if right:
                print("    right-fit changes: " + " ".join(f"f{o['frame']}({o['now']:+.2f}->{o[name]:+.2f})" for o in right[:12]))
            if straight:
                print("    full-speed changes: " + " ".join(f"f{o['frame']}({o['now']:+.2f}->{o[name]:+.2f})" for o in straight[:12]))
    if "--window" in sys.argv and last:
        lo, hi = map(int, sys.argv[sys.argv.index("--window") + 1].split("-"))
        print("frame  tx     ff     logged now    " + " ".join(f"{n:7s}" for n in VARIANTS))
        for o in last:
            if lo <= o["frame"] <= hi:
                print(f"{o['frame']:5d} {o['tx']:+.2f} {o['ff']:+.2f}  {o['logged']:+.2f}  {o['now']:+.2f}  "
                      + " ".join(f"{o[n]:+.2f}  " for n in VARIANTS))


if __name__ == "__main__":
    main()
