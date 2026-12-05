# SENSOR.CSV ↔ GNSS Time Synchronization — Analysis and Plan

Status: **Parts A and B implemented on `developfusion`** (B1 `91109b5`, B2
`effd7b1`; Part A `FlySight/time_mark.c`, pending bench test). Bench
results are in [DEV-ROADMAP.md](DEV-ROADMAP.md) §2.2–2.3. Analysis:
`python Scripts/check_time_sync.py SENSOR.CSV`.
Branch base: `developfusion` (`v2026.05.13.develop-44-gb9e5f4c`).

Part A as implemented differs from the sequence below in these ways:
- The pin is lowered when TIM-TM2 arrives, or after 2 timer periods without
  one, rather than by a separate 100 ms timer.
- Pairing requires the TM2 rising-edge counter to advance by exactly the
  number of marks raised since the last paired mark. On a mismatch the
  record is skipped and the base resynchronized; it is never logged.
- Marks run only in active mode with GNSS enabled. EVENT.CSV gets
  logged / timed-out / no-time / mismatch / unexpected counts and the
  maximum time to raise a mark.

Goal: every SENSOR.CSV sample can be mapped to UTC (and so to TRACK.CSV) to
**better than 1 ms**, with **no ambiguity**. The mapping must not depend on
when a message arrives, and must not need a sync record every second.

## 1. What happens today

### 1.1 Mechanism

| Step | Where | What |
|---|---|---|
| Receiver config | [gnss.c:784](../FlySight/gnss.c) `cfgTp5` | 1 Hz pulse, 100 ms long, rising edge at the top of each **UTC** second (`flags = 0x73`: active, lock, isLength, alignToTow, rising; UTC grid). |
| Message | [gnss.c:757](../FlySight/gnss.c) | `UBX-TIM-TP` enabled. It reports the TOW of the **next** time pulse. |
| Message handler | [gnss.c:695](../FlySight/gnss.c) `FS_GNSS_HandleTp` | Stores `towMS`/`week` and sets `validTime = true`. Called from the UART parser, which runs in task context. |
| PPS edge | [stm32wbxx_it.c:237](../Core/Src/stm32wbxx_it.c) → `HAL_GPIO_EXTI_Callback` → [gnss.c:1103](../FlySight/gnss.c) `FS_GNSS_Timepulse` | Reads `FS_SensorTime_GetTicks()` (TIM2, 1 MHz). EXTI3 is at NVIC priority 2 ([main.c:1021](../Core/Src/main.c)). Calls the callback with `validTime`, then clears it. |
| Logging | [active_control.c:225](../FlySight/active_control.c) | If `validTime`, write `$TIME,<edge sensor s>,<towMS/1000>,<week>`. Otherwise write nothing. |

Two problems follow from this:

1. **Labels are paired by arrival order.** The edge gets whatever TIM-TP
   arrived last. Nothing checks that this TIM-TP describes this edge.
   - If the message describing edge *N* arrives just after edge *N*, edge *N*
     is skipped and edge *N+1* is labelled *N* (−1 s).
   - Occasionally the message for *N+1* arrives before edge *N* is handled
     (+1 s).
   - If no message arrives between two edges, that second is missing.
2. **The edge timestamp is read in software.** It is read after the HAL
   dispatch, inside an interrupt at priority 2 that higher-priority
   interrupts and `__disable_irq` sections can delay.

### 1.2 Evidence (four recordings, firmware `v2026.05.13.develop-43-g00f1590`, 20 Hz GNSS)

Errors are measured against the correct second. The correct second was
confirmed two independent ways: ESKF NIS (how well GPS and IMU agree), and an
attitude-free comparison of |IMU specific force| with |GNSS dv/dt − g|.

| Recording | `$TIME` lines | Correct | −1 s | +1 s | Missing seconds | Edge fit residual | Drift |
|---|---|---|---|---|---|---|---|
| dome 2026-11-21 | 1249 | 1248 | 0 | 1 (first) | 1 | 37 ms* | 0.1 ppm |
| pormenaz | 912 | 389 | 485 | 38 | 158 | 0.17 ms | 4.9 ppm |
| molaire/head | 1135 | 501 | 548 | 86 | 165 | 1.95 ms | 4.6 ppm |
| 2026-11-03 | 604 | 353 | 202 | 49 | 94 | 2.0 ms | 1.4 ppm |

\* The dome outlier is the first line after lock. The other dome lines fit
within ~1 ms.

Notes:
- **Edge fit residual** is the maximum deviation of the edge timestamps from a
  straight line, after removing whole seconds.
- Errors flip every 1–2 lines (median run length 2) throughout the recording,
  so there is no stretch, such as a jump, that is reliably labelled.
- The majority group is not always the correct one: on pormenaz the plain
  median of all lines is 1 s off.
- Why dome is clean is unknown. Most likely TIM-TP happened to arrive well
  away from the edge in that session.
- After removing whole seconds, all edges lie on one line with 1–5 ppm drift.
  **The clock link is good; only the labels and the latency jitter are broken.**

## 2. Proposed design

Two independent parts. Both are planned, and they cross-check each other.

### Part A — Time marks (`$TMRK`): the receiver timestamps an edge the MCU creates

The board already has `GNSS_EXTINT` (PB12, MCU → receiver). The receiver
reports each edge on it with `UBX-TIM-TM2`, which is already enabled
([gnss.c:758](../FlySight/gnss.c)). Starter-pistol mode uses exactly this path
([start_control.c:186](../FlySight/start_control.c)), so it works on this
hardware.

Sequence (default every 1 s; the interval only affects drift resolution and
recovery time):

1. A timer callback fires, and only if no mark is outstanding.
2. In a critical section:
   `__disable_irq(); t0 = ticks(); EXTINT = 1; t1 = ticks(); __enable_irq();`
   The mark time is `t0`. `t1 − t0` (normally ≤ 1 µs) is kept as a quality
   value. Increment `markSeq`.
3. Drive EXTINT low again 100 ms later (timer). The receiver counts **rising**
   edges.
4. When `UBX-TIM-TM2` arrives with `newRisingEdge` (flags bit 7) and `time`
   valid (bit 6):
   - Pair it with the outstanding mark.
   - Require `count == countAtFirstMark + markSeq` (mod 2¹⁶). On a mismatch,
     log an event and resynchronize the counter base.
   - Log one record, then clear the outstanding mark.
5. If no TM2 arrives within 1.5 s (no fix, time not valid), drop the mark,
   lower the pin, and retry at the next interval.

With only one mark outstanding, plus the counter check, pairing cannot be
wrong. **The arrival time of TM2 is irrelevant**: it reports the time of an
edge that already happened, not "the next" one.

Record (new):

```
$COL,TMRK,time,tow,week,count,acc,flags
$UNIT,TMRK,s,s,,,ns,
$TMRK,583.123456,210412.123456789,2436,17,25,0xE8
```

| Field | Source |
|---|---|
| `time` | Mark edge, sensor clock (µs, 6 decimals; same scale as `$IMU`) |
| `tow` | `towMsR/1000 + towSubMsR·1e-9` (9 decimals) |
| `week` | `wnR` |
| `count` | TM2 rising-edge counter |
| `acc` | TM2 `accEst`, ns |
| `flags` | TM2 flags. Bits 3–4 = time base (0 receiver, 1 GNSS, 2 UTC), bit 5 UTC available, bit 6 time valid. |

Accuracy budget:
- Sensor side: the 1 µs tick, plus ≤ 1 µs between `t0` and the GPIO write
  (interrupts are disabled).
- Receiver side: `accEst`, typically tens of ns on M8 (confirm on the bench).
- Between marks: crystal drift (≤ 5 ppm, so ≤ 5 µs per second), which a
  linear fit over the marks removes.

Expected total: **well under 10 µs.**

### Part B — Make the existing `$TIME` lines correct (keeps the file format)

This keeps every existing consumer working (FlySight Viewer, sensor_fusion_viewer,
Polar), and they become exact without changes.

**B1. Timestamp the PPS edge first thing in the interrupt.**
- In `EXTI3_IRQHandler`, in the `USER CODE BEGIN EXTI3_IRQn 0` block, read
  `FS_SensorTime_GetTicks()` before `HAL_GPIO_EXTI_IRQHandler`, and pass it
  to `FS_GNSS_Timepulse`.
- Raise EXTI3 priority from 2 to 1. TIM2 overflow stays at 0, so it can still
  preempt.
- Make `FS_SensorTime_GetTicks()` ([sensor_time.c:89](../FlySight/sensor_time.c))
  safe when called from an interrupt that blocks the TIM2 overflow handler: if
  `TIM2->SR & UIF` is pending and `CNT` is small, add one to the high word.
  Otherwise a read near a counter wrap is off by 2³² µs (~72 min). This is a
  latent bug for every timestamp taken in an interrupt.

**B2. Label each edge from the receiver's own UTC time, not from TIM-TP arrival order.**
- In `FS_GNSS_HandlePvt` ([gnss.c:661](../FlySight/gnss.c)), keep the PVT
  `valid` flags and the sensor time the message was parsed (`t_pvt`). This
  needs `validDate`, `validTime` and `fullyResolved`.
- At each edge, compute `utc_est = UTC(PVT epoch) + (t_edge − t_pvt)` and
  round it to the nearest whole second.
  - PPS is aligned to the top of the UTC second, and PVT is parsed within
    ~100 ms of its epoch at 20 Hz, so the margin is ~0.4 s.
- Write `$TIME` only if PVT is valid, is less than 2 s old, and `utc_est` is
  within ±0.25 s of a whole second. Otherwise skip that edge and count it.
- Compute `tow`/`week` from the UTC date and time. This keeps today's UTC-based
  TOW convention (GPS epoch 1980-01-06, no leap-second correction).
- Keep TIM-TP only as a diagnostic. Count how often its label disagrees, and
  write the counts to EVENT.CSV at the end of the session (see the existing
  `$TIME` buffer stats at [log.c:1078](../FlySight/log.c)).
- Do the labelling in task context (log or sequencer), not in the interrupt.
  The interrupt only stores `t_edge`. The `$TIME` ring buffer
  (`TIME_COUNT = 2`, [log.c:54](../FlySight/log.c)) is enough for 1 Hz.

### Why both

- **Part A is the reference.** It is immune to interrupt latency, because
  both clocks timestamp the same physical edge. It doesn't depend on pulse
  semantics, and it can go at any rate.
- **Part B repairs existing tools for free** and removes the 1–2 ms latency
  scatter.

On the same recording, the offsets from A and B must agree within ~10 µs.
That is the acceptance test for both.

## 3. Related latency to keep in mind (separate from the labels)

These matter for "aligned to < 1 ms" end to end. They are constant or nearly
so, so they can be measured once rather than fixed in this change.

- **IMU sample time**
  ([imu.c:407](../FlySight/imu.c)) is also read in software, in the INT1
  interrupt at priority 2. It is taken before the SPI read, which is good, but
  it has the same latency path. The LSM6DSO also adds a fixed delay
  (decimation and filtering) that depends on the output rate. Same treatment:
  timestamp at handler entry, and document the per-ODR group delay.
- **GNSS velocity latency.** Comparing |IMU f| with |GNSS dv/dt − g| shows a
  consistent ~30–40 ms lag on all four recordings. This is a property of the
  receiver's velocity solution, not of the sync. Once the sync is exact, it
  can be measured cleanly and handled as a GPS time-shift parameter in
  post-processing.

## 4. Edge cases

- **Before fix / time not valid.** Part A: TM2 `time` bit clear → no record.
  Part B: PVT not `validTime` + `fullyResolved` → no `$TIME`.
- **Time base.** Starter pistol already treats TM2 `towMs` as UTC
  ([start_control.c](../FlySight/start_control.c)). Verify on the bench that
  `flags` bits 3–4 = 2 (UTC) with the UTC `CFG-TP5` grid. If it reports GNSS
  time, we would need `NAV-TIMELS` leap seconds, or switch TM2's grid.
- **Leap second during a recording.** Rare. Log it; consumers can split the
  fit.
- **Counter wrap.** 16-bit TM2 counter: compare mod 2¹⁶.
- **Starter-pistol mode** uses EXTINT for its own purpose. Time marks run only
  in active (logging) mode, so the two never overlap.
- **BLE / CPU2.** CPU2 is a separate core, so the critical section in Part A
  is not affected. Keep it to a few instructions.

## 5. Verification plan

1. **Static outdoor bench recording**, ≥ 20 min, at the highest IMU ODR, with
   BLE connected and SD logging all sensors.
   - `$TIME`: zero label errors. The TOW step equals the rounded sensor-time
     step on every line. Edges fit a line within **50 µs**.
   - `$TMRK`: continuous counter, `acc` stays low, mark offsets fit a line
     within **10 µs**.
   - A vs B: offsets agree within **10 µs**.
2. **Script:** `Scripts/check_time_sync.py SENSOR.CSV [TRACK.CSV]` reports:
   - label errors, missing seconds
   - fit residual and drift (for both `$TIME` and `$TMRK`)
   - A–B agreement
   - with TRACK.CSV: the |f| vs |dv/dt − g| lag
3. **A jump**, run through Polar:
   - the whole-second ambiguity check reports a single group
   - ESKF mean NIS ≈ 1 with no auto-resolution
   - a constant velocity lag of ~30–40 ms
4. **Regression:** starter-pistol mode still works, and the `$TIME` buffer
   statistics in EVENT.CSV show no overflow.

## 6. Consumer changes (after firmware)

- **Polar:**
  - Prefer `$TMRK`, then `$TIME`.
  - Fit offset + drift by least squares over all records instead of the
    median.
  - Keep whole-second resolution only for legacy files, using the
    attitude-free acceleration check.
- **sensor_fusion_viewer:** same parser change, or rely on corrected `$TIME`.

## 7. Open questions

- Mark interval fixed at 1 s, or configurable in CONFIG.TXT?
- Keep TIM-TP enabled for diagnostics, or disable it once B2 is proven? It
  costs some UART bandwidth at 921600 baud.
- How should the ~30–40 ms GNSS velocity lag be handled? It is most likely
  measured in post-processing once the sync is exact.
- Should the IMU timestamp (§3) be fixed in the same change, since it shares
  the interrupt path?
- Upstream: offer A and B to `flysight/flysight-2-firmware`, since the bug
  affects all FlySight 2 users of `$TIME`.
