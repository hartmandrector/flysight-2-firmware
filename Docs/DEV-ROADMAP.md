# Development Roadmap — upstream sync, time sync, gyro scale, ESKF

Status: **planning, nothing implemented.** Written 2026-12-05 on `developfusion`
(`6fc802e`).

Work is in four phases, in order:

1. Sync with upstream (`flysight/flysight-2-firmware`).
2. Correctness fixes on the current fusion branch: time sync, gyro scale,
   IMU latency audit.
3. Fast-forward `develop`, then branch `developESKF`.
4. On `developESKF`: remove MotionFX and MagCal, add an on-device ESKF, and
   give attitude its own CSV record and BLE characteristic.

---

## 0. Where things stand

### Branches

| Branch | Head | Notes |
|---|---|---|
| `developfusion` (current) | `6fc802e` time-sync bug | MotionFX 9-DOF + MagCal + BLE sensor streams. 10 commits ahead of `develop`. |
| `develop` | `06f7fd2` | Ancestor of `developfusion`, so it can fast-forward. |
| `master` | `6061363` | Old. |
| `upstream/master` | `9ec7186` | 2 commits we don't have (see 1.1). |
| `upstream/develop` | `80fe307` | **11 commits** we don't have. The ActiveLook/BLE-central history from earlier is already merged (merge base `68f438e`). |

### Build footprint (`Debug/flysight-2-firmware.elf`, May 2026 build)

| | Bytes |
|---|---|
| text (flash) | 303,586 |
| data | 630 |
| bss (RAM) | 101,694 |

Linker script: our [STM32WB5MMGHX_FLASH.ld](../STM32WB5MMGHX_FLASH.ld) uses
`FLASH ORIGIN 0x08000000, LENGTH 0x88000` (dev unit, no bootloader, 544 KB).
Upstream uses `0x08019200 / 0x6EE00` (bootloader, **444 KB**). The release
layout has the hard limit, so budget against 444 KB. Today there is about
140 KB of headroom.

---

## 1. Phase 1 — Upstream sync

### 1.1 What is new upstream (11 commits on `upstream/develop`, which includes both `upstream/master` commits)

| Commit | What | Want? | Files |
|---|---|---|---|
| `fd5114e` | **Session folder named from the RTC at the end of the session.** Fixes first-session-after-flash flights stuck in `/temp/NNNN`. Start mode now runs the sensor timer. | **Yes** (this is the "folder naming" change) | `log.c`, `start_mode.c` |
| `47bb6db` | USB MSC: failed CSW for unsupported SCSI opcodes (macOS mount fix) | Yes | ST USB middleware (local patch) |
| `80fe307` | Start-pistol countdown runs from a task (fixes watchdog reset). `FS_Audio_BeepSync`. Only accept the time mark raised for the start tone. | **Yes.** Touches the EXTINT/TIM-TM2 path that TIME-SYNC Part A reuses. | `audio.c/h`, `start_control.c`, `app_conf.h` |
| `541bbeb` | printf float option | Yes (build) | `.cproject` |
| `7b57cc8` | Mode-update task marked as using HCI | Yes (harmless) | `app_conf.h` |
| `bdab843`, `0a734b4`, `b11e597` | Deployment keys, firmware-download docs | Yes (docs/keys only) | `Deploy/`, `Docs/firmware.md` |
| `c17506a`, `4fd8d08` | Scan for ENGO 3 as well as ENGO 2, fix ENGO 3 connect | Neutral | `app_ble.c` (~30 lines) |
| `98f15bb` | ActiveLook "altitude at destination" (AltW) | Neutral | `activelook*.c`, `config.c/h`, `active_control.c` |

**ActiveLook does not use BLE unless enabled.** Central scanning and connecting
only start when `al_mode != 0`
([active_mode.c](../FlySight/active_mode.c) lines 93 and 234). The ENGO
commits are small and stay inert with `al_mode = 0`. They don't affect our
sensor streams or the divider budget.

**Recommendation:** merge all of `upstream/develop` rather than cherry-picking.
Skipping commits makes every future upstream merge harder, and the parts we
don't use cost nothing at runtime. (If you still want them out, add a
compile-time `#define FS_ACTIVELOOK_ENABLE 0` later. That is a separate
change.)

### 1.2 Expected conflicts (from `git merge-tree`)

- `.cproject`: our include/lib paths for MotionFX vs. the printf-float flag.
- `Core/Inc/app_conf.h`: our task IDs / GATT attribute counts vs. new tasks
  (countdown, HCI classification).
- `FlySight/config.c`: our config keys vs. the AltW keys.
- `FlySight/start_mode.c`: our edits vs. the sensor-timer start/stop.

Everything else auto-merges, including `log.c`, `audio.c` and `start_control.c`.

### 1.3 Steps

1. On `developfusion`: `git merge upstream/develop`, then resolve the 4 conflicts.
2. Build (Debug and the bootloader layout) and check size.
3. Bench test: logging session, folder renamed to `YY-MM-DD/HH-MM-SS`,
   BLE sensor streams + dividers, start pistol, USB mount.

---

## 2. Phase 2 — Correctness fixes (on `developfusion`, upstream-friendly commits)

Keep each fix in its own commit, based only on upstream code where possible, so
it can be offered upstream as a PR.

### 2.1 Gyro full-scale bug (**confirmed by datasheet; affects upstream too**)

[imu.c](../FlySight/imu.c) converts raw gyro as
`raw × FS × 1000 / 32768` (mdps). That assumes ±FS maps exactly onto ±32768.
The LSM6DSO datasheet sensitivity is different:

| FS | Datasheet sensitivity | Real span (× 32768) | Ratio |
|---|---|---|---|
| ±125 | 4.375 mdps/LSB | 143.4 dps | 1.1469 |
| ±250 | 8.75 mdps/LSB | 286.7 dps | 1.1469 |
| ±500 | 17.5 mdps/LSB | 573.4 dps | 1.1469 |
| ±1000 | 35 mdps/LSB | 1146.9 dps | 1.1469 |
| ±2000 | 70 mdps/LSB | 2293.8 dps | 1.1469 |

So logged gyro is **low by a factor of 1.1469 on every range**. This matches
`sensor_fusion_viewer`'s measurements:
- per-axis flip fit `[1.131, 1.132, 1.142]`
- slow and fast 360° Z spins 1.150 / 1.130
- the conclusion "a constant ~1.14, not rate dependent"
  (`sensor_fusion_viewer/GPS-VELOCITY-AIDED-ESKF-PLAN.md` §Stage A)

It also explains why the MotionFX quaternion's body rate looked 5–9% higher
than the logged gyro: MotionFX's own gyro-gain learning partly compensated.

Accel is fine: 0.061 mg/LSB × 32768 = 1.999 g at ±2 g. Check the other ranges
against the datasheet when making the fix: 0.122 / 0.244 / 0.488 mg/LSB.

Upstream has the identical code, so this affects **all FlySight 2 gyro data**,
not just the "new firmware".

Fix (**done**):
- `gyroFactor = sensitivity × 32768` (286720 / 573440 / 1146880 / 2293760);
  these are exact integers, and the formula is unchanged.
- The `wx/wy/wz` units stay deg/s × 1000. No format change.
- Accel is unchanged: its 0.061 mg/LSB is just a rounded 2 g / 32768.

**Consumer impact:** Polar and `sensor_fusion_viewer` currently apply
`gyroScale = 1.14` automatically **when device quaternions are present**
(`DEVICE_QUAT_GYRO_SCALE`, `NEW_FIRMWARE_GYRO_SCALE`). After the fix, that
heuristic double-scales. Phase 4 also removes the quaternion from `$IMU`, which
changes the heuristic again. Firmware announces the fix explicitly:
- SENSOR.CSV header line `$VAR,GYRO_SCALE_FIX,1`
- consumers apply 1.1469 only when that line is absent
- use 1.1469 (theory) instead of 1.14 (fit) for legacy files

### 2.2 Time sync — [TIME-SYNC.md](TIME-SYNC.md)

Implement the plan in that document:
- **Part B** (keeps the `$TIME` format and fixes existing consumers):
  - B1 (**done**, shipped with the IMU timestamp fix):
    - The PPS edge is timestamped at `EXTI3_IRQHandler` entry
      (`FS_GNSS_TimepulseCapture`).
    - EXTI3 priority 2 → 1 (main.c and .ioc).
    - `FS_SensorTime_GetTicks()` is ISR-safe: it adds the pending TIM2 `UIF`
      when CNT has just wrapped.
  - B2 (**done, pending bench test**):
    - The PPS EXTI runs at priority 0 and only latches the edge and wakes
      the GNSS task.
    - After parsing, the task labels the edge from the latest fully valid
      NAV-PVT (`FlySight/pps_label.h`, host test `Tests/test_pps_label.c`).
    - Acceptance window: PVT age ≤ 1.5 s, estimate 400 ms early to 50 ms
      late. A late estimate can only mean wrong rounding.
    - TIM-TP is kept as a diagnostic only. EVENT.CSV logs the counts:
      labelled / skipped (no time, not locked, stale, off grid, phase jump) /
      overwritten / TIM-TP agreement.
    - **Fix (12-06, bench run 00-20-44):** before GNSS lock the receiver
      still outputs a pulse from its free-running clock, at an arbitrary
      phase. NAV-PVT already reports valid RTC time then (tAcc 0.66 ms,
      no fix). 9 edges about 294 ms early fell inside the 400 ms latency
      window and were labelled; when the pulse locked, second 1253 was
      labelled twice.
      - An edge is now labelled only if a TIM-TP was parsed *before* it,
        within 2.5 s. Each TIM-TP describes the next pulse. In steady state
        it arrives ~50 ms before that pulse, or sometimes just after the
        previous one. The first TIM-TP arrives just after the last unlocked
        edge. The last two TIM-TP times are kept, because the next one may
        be parsed before an edge is labelled.
      - Bench 12-06 00:54 (`af4ea4d`, which allowed TIM-TP up to 2.5 s
        after the edge): 6 unlocked edges skipped. One edge 9 ms off was
        still labelled, and the backstop rejected the next edge. That
        pass-through is closed by the before-edge rule.
      - Backstop: each label must agree with the tick spacing to the
        previous labelled edge (1 ms + 200 ppm). If it doesn't, the edge
        is rejected and the chain restarts.
      - `check_time_sync.py` now flags sub-second label errors and phase
        jumps; the old whole-second rounding missed this case.
- **Part A** (**done, bench-tested 12-05 22:53, `7f7e530`**): `$TMRK` from
  an MCU-driven `GNSS_EXTINT` edge and `UBX-TIM-TM2`
  ([time_mark.c](../FlySight/time_mark.c)).
  - 199/205 marks logged; the other 6 had no valid receiver time yet.
    0 timeouts / mismatches. Raising a mark takes at most 3 µs.
  - Receiver side: time base UTC, accuracy median 40 ns.
  - Mark by mark, `$TMRK` − `$TIME` = **+2.60 µs mean, 0.88 µs sd**.
    The offset is constant PPS interrupt entry latency.
  - Both straight-line fits leave the same ~7 µs sd residual. That is
    sensor-clock (TIM2) wander, not measurement noise. Consumers should
    interpolate between marks rather than fit one line per session.
  - One 0.49 s mark interval near the start: a one-off timer-server phase
    shift (likely the RTC being set from GNSS). Harmless.
  - Owns the TM2 callback only in active mode. Start mode sets its own,
    and the modes never overlap.
- `Scripts/check_time_sync.py` (**done**) reports:
  - `$TIME` label errors, missing seconds, and the fit
  - `$TMRK` time base, accuracy, counter continuity, and the fit
  - A–B agreement

### 2.3 IMU / sensor latency and sampling audit

Findings and fixes so far (from code review):

- **IMU timestamp at IRQ entry (done):**
  - `EXTI9_5_IRQHandler` calls `FS_IMU_CaptureTime()` before HAL dispatch.
  - The time is latched into the read only when that read actually starts
    (`readTicks`, in `FS_IMU_BeginRead` under the `busy` lock).
  - It is copied into `imuData.time` in the DMA-complete callback, together
    with the gyro and accel values.
  - **Bug fixed:** `FS_IMU_Read` used to write `imuData.time` on every INT1
    edge, even when a read was already in flight. An overrun therefore
    stamped the in-flight sample with the *next* edge's time.
- **Interrupt priorities:**

  | Priority | Interrupts |
  |---|---|
  | 0 | SysTick, TIM2 (sensor clock) |
  | 1 | SPI1 DMA (IMU, DMA2 Ch1/2; upstream `e0332f6`), **EXTI3 / PPS (now)** |
  | 2 | other EXTI (IMU INT1, mag, baro, hum, VBUS, button) |
  | 3 | other DMA, I2C, UARTs, RTC wakeup |

  The IMU data-ready chain (`FS_IMU_DataReady_Callback`: log ring, BLE build)
  runs inside the priority-1 DMA ISR. Upstream's callback is light, so this
  is fine there.
- **Bench, 12-05 (fusion never actually ran in these sessions; see the
  init-order fix):**

  | Session | PPS edge scatter |
  |---|---|
  | 85 s | sd 0.4 µs |
  | 131 s | sd 4.6 µs, max 39 µs |
  | 34 s | sd 133 µs, max 597 µs |
  | old firmware | sd 326 µs, max 1946 µs |

  The remaining scatter is load-dependent. EXTI3 at priority 1 still waits
  for a running priority-1 SPI1 DMA ISR, and that ISR's `Custom_*_Update`
  BLE calls block on CPU2.
- **Clean A/B after the init-order fix (12-05, 22:03 vs 22:06):**

  | Fusion | PPS edge scatter |
  |---|---|
  | `Enable_Fusion: 0` | sd 4.2 µs, max 24 µs |
  | `Enable_Fusion: 1` | sd 363 µs, max 1877 µs (old-firmware level) |

  **Confirmed:** MotionFX running inside the priority-1 IMU DMA ISR is the
  dominant PPS latency source.
  **Next (with B2):** EXTI3 → priority 0, capture only, and do the `$TIME`
  labelling/callback work in task context.
- **B2 bench result (12-05 22:33, fusion on, 202 s, `92ebabb`):**
  - `$TIME` label errors: **0/184**, with 0 missing seconds.
  - PPS edges: residual sd 13.5 µs, max 36 µs (fusion on; was 363 / 1877 µs).
  - EVENT.CSV: 185 labelled, 17 off-grid skips (all before the first
    label, i.e. at start-up), 0 stale, 0 overwritten.
  - TIM-TP agreed with the PVT label on 172/185 edges.
  - IMU: dt sd 3.9 µs, no gaps or duplicates; quaternion OK.
  IMU dt is clean: sd 3.5 µs, no duplicates after `4efaf11`.
- **Fork-only problem: MotionFX runs inside that priority-1 ISR**
  (`FS_Fusion_UpdateIMU` in `active_control.c`).
  - While it runs, no EXTI (PPS, INT1, mag, baro) can be serviced, so their
    timestamps slip by the MotionFX runtime. This is the likely cause of the
    1–2 ms PPS edge scatter in TIME-SYNC §1.2.
  - It also lets the IMU update preempt `FS_Fusion_UpdateMag` / MagCal
    (I2C DMA at priority 3) partway through: a data race on MotionFX state.
  - Not fixed on `developfusion`. To validate time sync there, bench-test
    with `Enable_Fusion: 0` as well.
  - On `developESKF` the ISR only queues `{time, gyro, accel}`, and the ESKF
    runs in a sequencer task (see §5.1).

Still to do (bench / measurement):

- **LSM6DSO group delay** per configured ODR / LPF setting (CTRL1_XL,
  CTRL6_C/CTRL8_XL). Document it as a fixed offset per ODR, or log it in
  the header.
- **Sample loss / overrun:** count `IMU data overrun` events and look for
  timestamp gaps vs the nominal ODR across a long, BLE-heavy session.
  Check the `$IMU` interval jitter histogram.
- **Accel/gyro ODR coherence:** make sure both run at the same ODR when
  fusion is on, so each sample pair is from the same instant.
- **Other sensors** (baro, hum, mag): they are still timestamped inside the
  HAL callback, not at IRQ entry. Mag shares EXTI9_5, so it is cheap to
  move if needed.
- **Logging/BLE pressure:** check that the SD batch writer and the BLE TX
  queue don't stall the IMU read path. Reuse `Tests/BLE_Stress_Test.md` and
  `Tests/calc_ble_dividers.py`.

Output: a short `Docs/SENSOR-LATENCY.md` with measured numbers plus any fixes.

---

## 3. Phase 3 — Branching

```
upstream/develop ──merge──► developfusion ──(fixes §2)──► develop (fast-forward)
                                                            │
                                                            └──► developESKF
```

1. When Phase 2 is merged on `developfusion`, fast-forward `develop` to it
   and push.
2. `git switch -c developESKF develop`.
3. Keep `developfusion` as the MotionFX reference build for A/B comparisons.

---

## 4. Phase 4 — `developESKF`

### 4.1 Remove

| Item | Where | Notes |
|---|---|---|
| ST MotionFX | `Middlewares/ST/STM32_MotionFX_Library` (50 KB `.a`), [fusion_integration.c/h](../FlySight/fusion_integration.c) | Replaced by the ESKF. |
| ST MotionMC | `Middlewares/ST/STM32_MotionMC_Library` | Check whether it's linked; remove. |
| MagCal | [mag_cal.c/h](../FlySight/mag_cal.c), the `SD_CMD_GET_MAG_CAL (0x34)` BLE command, `Scripts/read_magcal.py`, `Scripts/mfx_query.py`, `Docs/mag_cal.md`, `Docs/motionfx_init.md` | Mag cal moves to post-processing. The ESKF starts without mag (as in the viewer). |
| xio `Fusion` | `Middlewares/Third_Party/Fusion` | Only `#include "Fusion.h"` in `fusion_integration.h`; no calls. Dead code. |
| Quaternion in `$IMU` | `$COL,IMU,…,q_w,q_x,q_y,q_z`, `FS_IMU_Data_t.q_*`, `GYRO_BLE_BIT_QUATERNION` | Moves to its own record and characteristic (4.3). |
| `.cproject` lib/include entries | | For MotionFX/MotionMC/Fusion. |

Keep: `$MAG` raw logging and `mag_ble`. Raw mag is still useful offline.

**Done on `developESKF`:**
- Everything above is removed. MotionMC was only empty folders.
- Also removed:
  - the `Fusion_*` CONFIG.TXT keys (`Enable_Fusion` now switches the ESKF)
  - BLE commands 0x20/0x21/0x22/0x34 (now "not supported")
  - `Scripts/analyze_sensor.py`
  - the FUSION_* docs
- Gyro BLE packet: max 20 bytes, default mask `0xE0`, bit `0x10` reserved.
- Budget size 19 B in `current_config.c` and `calc_ble_dividers.py`.
- Size: flash 335.9 → 281.1 KB, RAM (bss) 104.4 → 94.2 KB.

### 4.2 Add — on-device ESKF

- Port the ESKF already validated in `sensor_fusion_viewer` / Polar:
  - nominal state: attitude quaternion, velocity, position, gyro bias,
    accel bias
  - 15-state error covariance
  - GNSS velocity/position updates
  - NIS gating
  - Single-precision `float`, CM4F FPU. No dynamic allocation.
- Inputs: corrected gyro (§2.1), accel, GNSS PVT, aligned by the sensor-clock
  timestamps from §2.2–2.3. Apply the measured GNSS velocity lag (~30–40 ms)
  as a configurable shift.
- Rate: propagate at the IMU ODR (or a decimated sub-rate), update at the
  GNSS rate. Check the CPU budget with the ODR at its maximum.
- Config keys (CONFIG.TXT): enable, output rate, process noise, GNSS lag.
  Leave out tuning knobs that aren't needed.
- Unit tests (`Tests/`): replay a SENSOR.CSV + TRACK.CSV through the C ESKF
  on the host. Compare with the viewer's TypeScript ESKF within a tolerance
  (parity test, like `polar-visualizer/src/tests/eskf-parity.test.ts`).

**Done (pending bench test):**
- **Core** ([eskf.c](../FlySight/eskf.c)): a port of `propagation.ts` /
  `update.ts`, plus a gravity tilt update, the delayed-epoch velocity update,
  levelling and yaw rotation.
  - Parity with the TypeScript reference: `Tests/test_eskf.c`, max relative
    error 1e-7 to 1e-5.
- **Manager** ([attitude.c](../FlySight/attitude.c)): queue-fed sequencer
  task, modes LEVEL → AHRS → GNSS heading alignment → AIDED (decisions 7–8).
  - Gravity (tilt) updates run at 10 Hz in AHRS mode with a soft gate:
    per-axis σ² = 0.5² + (2·||f|−g|)² + (1·|ω|)² + (1·a_GNSS)² (m/s², ω in
    rad/s), and a χ² innovation gate of 16. Hard limits apply only for
    ||f|−g| > 0.5 g, |ω| > 500°/s, or GNSS acceleration > 3 m/s².
  - GNSS epochs are mapped through the labelled PPS edges
    (`FS_GNSS_GetPvtEpochTicks`) minus `Fusion_GNSS_Lag`.
  - The innovation uses the predicted velocity at the epoch, from a 100 Hz
    history.
  - The defaults are the viewer's `DEFAULT_FILTER_CONFIG`. No tuning keys
    yet.
- **Replay** (`Tests/replay/eskf_replay.c`, real `attitude.c` on recordings,
  old firmware with the gyro scale corrected):
  - Two wingsuit flights: body +Y tracks the GNSS course with sd 7.5° and
    14.2°. MotionFX on the same flights: 10.9° and 22.6°.
  - Mean NIS 2.2 / 2.7. No resets or rejected updates.
  - Heading is aligned at exit.
- **Size:** flash 306.9 KB, RAM (bss) 107.4 KB.
- **First bench run (12-05 23:49, Debug `-O0`): CPU overload.**
  - One propagation took ~8.6 ms per sample. 8,921 of ~26,000 IMU samples
    were dropped from the queue, and the log/GNSS/audio tasks were starved
    (gaps up to 179 ms, audio buffer full).
  - Fixed:
    - `eskf.c` is compiled `-O2` by pragma, including in Debug builds.
    - The zero-skipping sandwich product A·(A·M)ᵀ is used for Φ·P·Φᵀ and
      the Joseph and reset products.
    - No newlib-nano `memset` (it writes one byte at a time; it was 34% of
      the time).
    - The covariance is propagated over 20 ms windows; the nominal state is
      still propagated every sample.
    - The gravity update now runs at 10 Hz.
  - Cortex-M4 instruction counts from emulating the target build (unicorn,
    calibrated at ~1.6 cycles/instruction against this run):

    | Operation | Instructions | Rate |
    |---|---|---|
    | Nominal step | 666 | every sample |
    | Covariance window | ~55k | 50 Hz |
    | Gravity update | 64k | 10 Hz |
    | Velocity update | 55k | 20 Hz |

    Estimated ~6–10% CPU. EVENT.CSV now reports the measured ESKF CPU share.
- **Second bench run (12-06 00:20, `10340c7`, 73 s, waved by hand):**
  - CPU 8.2%, maximum task time 3.0 ms, 0 IMU overflows; logging is
    healthy again.
  - PPS labelling bug before lock: fixed in `36b8363` (see B2).
  - **Tilt drifted to ~30°** (gravity-direction check over 2 s windows).
    The hard gates (|ω| < 30°/s, ||f|−g| < 0.05 g, GNSS acceleration
    < 0.5 m/s²) blocked almost every gravity update. The antenna moves with
    the hand, so GNSS acceleration was > 0.5 m/s² 97% of the time.
    Integrating the gyro alone drifts the same way.
  - This unit's gyro zero-rate bias is x −0.6 to −1.15°/s, y ±0.2, z +0.1
    (still windows in six recordings). Within the LSM6DSO spec, but only
    observable through gravity updates.
  - Fixed with the soft gate above. Replay (`gravity tilt` metric):

    | Recording | Before | After |
    |---|---|---|
    | 00-20-44 handheld, max / end | 29° / 29° | 6.9° / 3.7° |
    | 00-33-09 mostly still, median | 0.65° | 0.45° |
    | 11-22 wingsuit, median / 90% | 2.0° / 5.2° | 1.5° / 2.8° |
    | 11-03 wingsuit, median | 1.15° | 1.05° |

    Course consistency and NIS are unchanged. The tunables are `#ifndef`
    macros, so the replay can sweep them with `-D`.
- **Still to do on the bench:**
  - CPU (`maximum task time` in EVENT.CSV)
  - IMU queue overflows at the configured ODR
  - VR check of AHRS mode
  - GNSS lag value

### 4.3 Output format

**SENSOR.CSV**: a new record, written at the configured attitude rate:

```
$COL,ATT,time,q_w,q_x,q_y,q_z
$UNIT,ATT,s,,,,
$ATT,583.123456,0.70711,0.00000,0.00000,0.70711
```

- `time` is the sensor-clock timestamp of the IMU sample the state refers to
  (see §5.1).
- `$IMU` goes back to the upstream column set:
  `time,wx,wy,wz,ax,ay,az,temperature`.
- Together with `$TMRK` / `$TIME` (§2.2), every record maps to UTC.

**BLE**: a new `SD_ATTITUDE_MEASUREMENT` characteristic in the Sensor Data
service. Use the same pattern as the others: mask byte + time + fields, with
its own divider.
- Add it to the existing divider/budget algorithm (`sensor_odr.h`,
  `Tests/calc_ble_dividers.py`, `Docs/ble.md`).
- GATT cost: +3 attributes (decl, value, CCCD).
  - Raise `CFG_BLE_NUM_GATT_ATTRIBUTES` (71 now) and
    `CFG_BLE_ATT_VALUE_ARRAY_SIZE` (1385 now) in `app_conf.h`.
  - Check against the CPU2 stack limits.
- Remove `GYRO_BLE_BIT_QUATERNION` (0x10) from the gyro packet. Leave the bit
  reserved so old clients don't misparse.

**Do not change:** the other sensor characteristics, the masks, dividers, or
the budgeting algorithm.

**Done (pending bench test):**
- `$ATT` as above, plus `SD_ATT_Measurement`:
  - UUID `0000000D-8e22-4541-9d4c-21edae82ed19`
  - 13 bytes: mask + time + quaternion int16 × 10000
  - divider sensor id 5, `BLE_Att_Divider`
- Added to the budget as a sixth entry at `Att_Rate` Hz, in both
  `current_config.c` and `calc_ble_dividers.py`.
- GATT: 74 attributes, value array 1425 bytes.
- **Budget review needed:** with GNSS at 20 Hz (880 B/s), auto-scaling gives
  all auto sensors one shared divider, so attitude drops to about 4 Hz.
  For VR, set `BLE_Att_Divider: 1`.

### 4.4 Consumers to update after Phase 4

- Polar / sensor_fusion_viewer:
  - parse `$ATT`
  - drop the "quaternions in `$IMU`" ⇒ gyroScale 1.14 heuristic (§2.1)
  - prefer `$TMRK`
- BLE clients: subscribe to the attitude characteristic.

---

## 5. Decisions (2026-12-05)

1. **Merge all of `upstream/develop`**, including ENGO 3 / AltW.
2. **Gyro fix marker:** a `$VAR` header line in SENSOR.CSV.
3. **`$ATT` is quaternion only:** `time,q_w,q_x,q_y,q_z`.
4. **ESKF output rate** is a new CONFIG.TXT option, like the other sensor
   rates. The default is 60 Hz.
   - The BLE attitude characteristic gets its own divider in the existing
     budget.
   - Review the BLE budget calculation once all streams are in.
5. **The IMU timestamp fix ships with TIME-SYNC B1.**
6. **Upstream PRs:** offer gyro scale and the timestamp fixes after bench
   testing, once discussed with the repo owner.
7. **Before the first GNSS fix the filter runs as an AHRS:**
   - tilt from accel, heading 0 at start (relative yaw)
   - gravity tilt correction
   - switches to GNSS velocity aiding when fixes arrive
   This keeps VR and indoor use working.
8. **Absolute heading with no magnetometer:** coarse alignment compares GNSS
   dv/dt with the tilt-corrected specific force during horizontal
   acceleration. The velocity-aided ESKF then refines it.

### 5.1 ESKF timing model (the reason for doing this on-device)

The post-processing ESKFs suffered from timing problems in the reconstructed
data stream. On the device, the filter must follow the way the samples are
actually taken:

- **One IMU sample = one instant.**
  - The LSM6DSO's accel and gyro run on the same ODR clock. One INT1
    data-ready triggers one burst read of both, which gets one sensor-clock
    timestamp.
  - The ESKF propagates once per sample with `dt` from consecutive sample
    timestamps (not the nominal ODR).
  - Accel and gyro must run at the same ODR when the ESKF is on.
  - The per-ODR filter group delays of accel and gyro are constants from the
    latency audit (§2.3). If they differ, document them; don't resample.
- **The timestamp is taken at the start of the IRQ** (§2.2 B1 / §2.3), so its
  jitter is bounded and doesn't depend on load.
- **The filter never runs in an interrupt.**
  - The SPI1 DMA-complete ISR (priority 1) pushes `{time, gyro, accel}` into
    a single-producer queue and schedules a sequencer task.
  - The task drains the queue in order and propagates once per sample.
  - That keeps every edge interrupt free to timestamp promptly, and it
    serializes IMU, GNSS and (optional) mag updates without data races.
  - Queue depth covers the worst task latency at the maximum ODR. Overflow
    is counted and logged, never silently dropped.
- **GNSS updates are applied at their true epoch.**
  - Convert the PVT epoch to sensor time through the fixed time sync
    (`$TIME` / `$TMRK`), then subtract the configured velocity lag.
  - Apply the update at the IMU step that brackets that time. Don't use the
    time the UART message arrived.
- **Output is decimated, not interpolated.**
  - The 60 Hz output schedule selects the first propagated state at or after
    each output tick.
  - That state is logged with the timestamp of **its own IMU sample**. The
    output spacing therefore jitters by up to one IMU period (e.g. ≤ 4.8 ms at
    208 Hz), but every `$ATT` time is exact.
  - This is the "sample the ESKF output at an arbitrary time" model, with the
    time always being a real sample instant.
  - The same state feeds the BLE attitude characteristic. Its divider counts
    `$ATT` outputs.
- `float` (single precision) is enough on-device. Each step uses a short
  measured `dt`, so precision is not lost to long absolute timestamps. Keep
  absolute time in the 64-bit µs sensor clock and use `float` only for
  relative `dt`.
