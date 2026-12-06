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
  - each $TMRK compared with $TIME interpolated between its neighbouring PPS
    edges (slow clock wander cancels). Acceptance: within ~10 us. A small
    constant offset (PPS interrupt entry latency, ~2-3 us) is expected. If
    the receiver reports time marks on GNSS time instead of UTC, the
    whole-second (leap-second) part is reported separately.
"""

import bisect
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
    t_mid = st.median(t)
    # Off by more than 10 ms plus 100 ppm drift from the median: wrong
    # second, or an edge from an unlocked (free-running) time pulse
    err = [o - med for o in off]
    ok = [abs(e) <= 0.010 + 1e-4 * abs(ti - t_mid) for ti, e in zip(t, err)]
    bad = [e for e, k in zip(err, ok) if not k]
    missing = sum(max(0, round(b - a) - 1) for a, b in zip(t, t[1:]))
    print(f"    label errors: {len(bad)}/{len(time)}"
          + (f"  (offsets {sorted({round(e, 3) for e in bad})} s)" if bad else ""))
    jumps = sum(1 for (t0, g0), (t1, g1) in zip(zip(t, g), zip(t[1:], g[1:]))
                if abs((g1 - g0) - (t1 - t0)) > 0.001 + 2e-4 * abs(t1 - t0))
    print(f"    missing seconds: {missing}, phase jumps between edges: {jumps}")
    good = [(ti, gi) for ti, gi, k in zip(t, g, ok) if k]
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
    print(f"    counter gaps: {sum(1 for j in jumps if j != 1)}"
          f"  (marks not logged between records: {sum(j - 1 for j in jumps if j > 1)})")
    t = [r[0] for r in tmrk]
    g = [week_tow(r[2], r[1]) for r in tmrk]
    a, b, res = fit_line(t, g)
    res_us = [r * 1e6 for r in res]
    print(f"    fit: drift {(b - 1) * 1e6:+.2f} ppm, residual sd {st.pstdev(res_us):.2f} us,"
          f" max {max(abs(r) for r in res_us):.2f} us")
    return (a, b, t[0], t[-1]), bases


def check_agreement(time, tmrk, bases):
    """Compare each $TMRK with $TIME interpolated between its neighbouring
    PPS edges, so slow clock wander common to both cancels."""
    t_pps = [r[0] for r in time]
    g_pps = [week_tow(r[2], r[1]) for r in time]
    diffs = []
    for r in tmrk:
        i = bisect.bisect(t_pps, r[0])
        if 0 < i < len(time) and round(t_pps[i] - t_pps[i - 1]) == 1:
            t0, t1, g0, g1 = t_pps[i - 1], t_pps[i], g_pps[i - 1], g_pps[i]
            g = g0 + (g1 - g0) * (r[0] - t0) / (t1 - t0)
            diffs.append(week_tow(r[2], r[1]) - g)
    if not diffs:
        print("  A-B: no overlap")
        return
    whole = round(st.median(diffs))
    us = [(d - whole) * 1e6 for d in diffs]
    note = ""
    if whole:
        note = f"  (+{whole} s whole-second offset"
        note += ", expected for GNSS-time marks: leap seconds)" if 1 in bases else ")"
    print(f"  A-B agreement (TMRK - interpolated TIME, n={len(us)}): mean {st.fmean(us):+.2f} us,"
          f" sd {st.pstdev(us):.2f} us, range {min(us):+.2f}..{max(us):+.2f} us{note}")


def main(paths):
    for path in paths:
        hdr, time, tmrk = read(path)
        print(f"== {path}")
        print(f"  firmware {hdr.get('FIRMWARE_VER', '?')}")
        fb_time = check_time(time)
        fb_tmrk, bases = check_tmrk(tmrk)
        if fb_time and fb_tmrk:
            check_agreement(time, tmrk, bases)
        print()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1:])
