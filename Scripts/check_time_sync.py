#!/usr/bin/env python3
"""Check SENSOR.CSV time synchronization ($TIME and $TMRK).

Usage:
    python check_time_sync.py SENSOR.CSV [SENSOR.CSV ...]

For each file reports (see Docs/TIME-SYNC.md, section 5):

$TIME (PPS edge labelled with its UTC second, Part B)
  - label errors: lines whose (tow - time) differs from the session median by
    a whole number of seconds
  - missing seconds between consecutive lines
  - straight-line fit tow = a + b*time over correctly labelled lines:
    drift (ppm) and residual (us)

$TMRK (MCU-raised edge timestamped by the receiver, Part A)
  - receiver time base (from TIM-TM2 flags), accuracy estimate
  - rising-edge counter continuity
  - straight-line fit: drift and residual

A-B agreement
  - difference between the sensor-time -> TOW offsets of the two fits at the
    middle of the overlap (us). Acceptance: within ~10 us. If the receiver
    reports time marks on GNSS time instead of UTC, the whole-second
    (leap-second) part is reported separately.
"""

import statistics as st
import sys

TIME_BASES = {0: "receiver", 1: "GNSS", 2: "UTC", 3: "?"}


def fit_line(xs, ys):
    """Least-squares y = a + b*x, computed on centred data for precision."""
    mx, my = st.fmean(xs), st.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx else 1.0
    a = my - b * mx
    res = [y - (a + b * x) for x, y in zip(xs, ys)]
    return a, b, res


def read(path):
    hdr, time, tmrk = {}, [], []
    with open(path, errors="ignore") as f:
        for line in f:
            p = line.rstrip().split(",")
            tag = p[0]
            if tag == "$TIME" and len(p) >= 4:
                time.append((float(p[1]), float(p[2]), int(p[3])))
            elif tag == "$TMRK" and len(p) >= 7:
                tmrk.append((float(p[1]), float(p[2]), int(p[3]), int(p[4]),
                             int(p[5]), int(p[6], 16)))
            elif tag == "$VAR" and len(p) >= 3:
                hdr[p[1]] = p[2]
    return hdr, time, tmrk


def week_tow(week, tow):
    return week * 604800.0 + tow


def check_time(time):
    print(f"  $TIME: {len(time)} lines")
    if len(time) < 3:
        return None
    t = [r[0] for r in time]
    g = [week_tow(r[2], r[1]) for r in time]
    off = [gi - ti for ti, gi in zip(t, g)]
    med = st.median(off)
    err = [round(o - med) for o in off]
    bad = sum(1 for e in err if e != 0)
    missing = sum(max(0, round(b - a) - 1) for a, b in zip(t, t[1:]))
    print(f"    label errors: {bad}/{len(time)}"
          + (f"  (offsets {sorted(set(err))} s)" if bad else ""))
    print(f"    missing seconds: {missing}")
    good = [(ti, gi) for ti, gi, e in zip(t, g, err) if e == 0]
    a, b, res = fit_line([x for x, _ in good], [y for _, y in good])
    res_us = [r * 1e6 for r in res]
    print(f"    fit: drift {(b - 1) * 1e6:+.2f} ppm, residual sd {st.pstdev(res_us):.2f} us,"
          f" max {max(abs(r) for r in res_us):.2f} us")
    return a, b, t[0], t[-1]


def check_tmrk(tmrk):
    print(f"  $TMRK: {len(tmrk)} lines")
    if len(tmrk) < 3:
        return None, None
    bases = sorted({(r[5] >> 3) & 3 for r in tmrk})
    print(f"    time base: {', '.join(TIME_BASES[x] for x in bases)}"
          f"  (flags {sorted({hex(r[5]) for r in tmrk})})")
    acc = [r[4] for r in tmrk]
    print(f"    accuracy estimate: median {st.median(acc)} ns, max {max(acc)} ns")
    jumps = [(b[3] - a[3]) % 65536 for a, b in zip(tmrk, tmrk[1:])]
    dt = [round(b[0] - a[0]) for a, b in zip(tmrk, tmrk[1:])]
    gaps = sum(1 for j, d in zip(jumps, dt) if j != d)
    print(f"    counter steps != sensor-time steps: {gaps}"
          f"  (skipped marks: {sum(j - 1 for j in jumps if j > 1)})")
    t = [r[0] for r in tmrk]
    g = [week_tow(r[2], r[1]) for r in tmrk]
    a, b, res = fit_line(t, g)
    res_us = [r * 1e6 for r in res]
    print(f"    fit: drift {(b - 1) * 1e6:+.2f} ppm, residual sd {st.pstdev(res_us):.2f} us,"
          f" max {max(abs(r) for r in res_us):.2f} us")
    return (a, b, t[0], t[-1]), bases


def check_agreement(fa, fb, bases):
    lo, hi = max(fa[2], fb[2]), min(fa[3], fb[3])
    if hi <= lo:
        print("  A-B: no overlap")
        return
    tm = (lo + hi) / 2
    diff = (fb[0] + fb[1] * tm) - (fa[0] + fa[1] * tm)   # TMRK - TIME (s)
    whole = round(diff)
    frac_us = (diff - whole) * 1e6
    note = ""
    if whole:
        note = f"  (+{whole} s whole-second offset"
        note += ", expected for GNSS-time marks: leap seconds)" if 1 in bases else ")"
    print(f"  A-B agreement (TMRK - TIME at t={tm:.1f} s): {frac_us:+.2f} us{note}")


def main(paths):
    for path in paths:
        hdr, time, tmrk = read(path)
        print(f"== {path}")
        print(f"  firmware {hdr.get('FIRMWARE_VER', '?')}")
        fb_time = check_time(time)
        fb_tmrk, bases = check_tmrk(tmrk)
        if fb_time and fb_tmrk:
            check_agreement(fb_time, fb_tmrk, bases)
        print()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1:])
