# Magnetometer Hard-Iron Calibration (`mag_cal.c`)

## Overview

`mag_cal.c` wraps the ST MotionFX MagCal sphere-fitting library to continuously estimate and apply magnetometer hard-iron bias.  It is deliberately decoupled from the AHRS (MotionFX 9-DOF fusion) so the fusion algorithm can be replaced without touching calibration.

The module state lives in static RAM and **survives active/sleep mode transitions**.  On each active-mode entry, `MagCal_Init()` re-applies any previously learned calibration to fusion immediately, then resumes refining.

---

## Coordinate Frame

Input samples come from `FS_Mag_DataReady_Callback()` **after** `mag.c` has already remapped the raw LIS2MDL register values to ENU body frame (East, North, Up).  All hard-iron values stored in RAM and in `MAGCAL.BIN` are therefore in the **ENU device body frame**, directly comparable to accelerometer and gyroscope data.

---

## Data Flow

```
LIS2MDL register read (ISR)
    │
    ▼
mag.c  negate X and Z  →  ENU milligauss  (int16_t × 3)
    │
    ├── FS_Fusion_UpdateMag()   ← fusion AHRS path (see motionfx_init.md)
    │
    └── MagCal_Update()         ← calibration path (this module)
            │
            │ subsample gate: drop if < MAGCAL_SAMPLE_PERIOD_MS since last accepted
            │
            ▼ (buffered to task context via s_pend_x/y/z + UTIL_SEQ_SetTask)
        MagCal_SaveTask()
            │
            ├── MotionFX_MagCal_run()       ← add sample to sphere buffer
            ├── MotionFX_MagCal_getParams() ← read current fit result
            │
            ├── if quality >= OK and >= current:
            │       update s_hi_gauss[]
            │       FS_Fusion_SetMagHardIron()   ← applied to running filter
            │       if quality improved: s_save_pending = true
            │
            └── if s_save_pending:
                    write MAGCAL.BIN
```

---

## Sphere Buffer and Sample Rate

MotionFX MagCal fits a sphere to accumulated magnetometer samples.  The sphere buffer is a library-internal fixed-size structure.  Based on disassembly analysis:

- Buffer point count is readable at `state_base + 8` (uint16_t, diagnostic field `s8`)
- A secondary counter at `state_base + 10` (uint16_t, diagnostic field `s10`) tracks processed samples
- The sphere fitter runs whenever the buffer has enough angularly diverse samples

### Why subsampling is mandatory

Without the subsample gate, samples arrive at the raw mag ODR (up to 100 Hz).  At 100 Hz the sphere buffer fills with ~200 correlated samples in ~2 seconds from a small range of orientations.  The sphere fit is geometrically underdetermined — all points lie on a tiny arc of the sphere — so the library returns `MFX_MAGCALUNKNOWN`.

The gate enforces that **no more than one sample per gate period** reaches the calibration algorithm.  Spreading samples in time ensures that the device has moved between successive accepted samples, producing angular diversity in the sphere buffer rather than a tight cluster.

### Real-world calibration rate: reference comparisons

#### ST MOTENV1 (FP-SNS-MOTENV1)

ST's own reference application, FP-SNS-MOTENV1, uses MotionFX MagCal with the following structure:

```c
#define SAMPLE_PERIOD  ((uint8_t)10)   /* [ms] — declared to MotionFX_MagCal_init() */

/* In the 100 Hz fusion loop: */
calibIndex++;
if (calibIndex == 4) {          /* runs every 4th iteration → effective 25 Hz */
    calibIndex = 0;
    mag_data_in.time_stamp = (int)mag_time_stamp;
    mag_time_stamp += SAMPLE_PERIOD;   /* adds 10 ms even though 40 ms has elapsed */
    MotionFX_manager_MagCal_run(&mag_data_in, &magOffset);
}
```

Key observations:
- **Effective MagCal rate: 25 Hz** (every 4th iteration of a 100 Hz loop)
- **Inconsistency:** declares `sampletime = 10 ms` to `MagCal_init()`, but actual interval is 40 ms; `time_stamp` increments by 10 ms per call, so the library believes it is seeing 100 Hz samples
- **Our approach is more correct:** real `HAL_GetTick()` timestamps match the declared gate period, so the library's internal timing sees accurate data

#### ArduPilot CompassCalibrator

ArduPilot's sphere-fitting magnetometer calibrator provides a useful reference for sample diversity requirements:

- **300 geometrically diverse samples required** (`COMPASS_CAL_NUM_SAMPLES = 300`)
- **Two-pass Levenberg-Marquardt:** sphere fit first (10 iterations) → ellipsoid fit (35 iterations)
- **Angular diversity gate:** each new sample must satisfy a minimum angular distance from all existing accepted samples — enforcing geometric spread *independent of sample rate*
- **Continuous operation:** runs in a background thread fed as fast as desired; the angular gate does the diversity work

This confirms the key design principle: what matters is **geometric coverage**, not raw sample count or rate.

### Buffer fill time at various gate rates

The MotionFX sphere buffer holds a fixed number of samples (readable at runtime from `state_base + 8`, diagnostic field `s8`).  Assuming a buffer around the 300-sample reference size (confirm from the `s8` plateau in the diagnostic log):

| Gate rate | Period | Time to fill buffer | Notes |
|---|---|---|---|
| 10 Hz (current) | 100 ms | ~30 s | Slow initial convergence |
| 25 Hz (proposed) | 40 ms | ~12 s | Matches ST reference effective rate |
| 100 Hz (no gate) | 10 ms | ~3 s | Fills with correlated arc → `UNKNOWN` |

These are **fill times during continuous tumbling** through all orientations, not time-to-quality.  Good angular coverage (tumbling through many axes) is still required for the sphere fit to converge to OK or GOOD.

### Calibration continuity

**Calibration is continuous, not one-shot.**  The sphere fit re-runs on every accepted sample.  Key properties:

- Quality can only improve over time — the apply/save logic is monotonically non-decreasing (see below)
- Even after the buffer is fully populated, new samples replace old ones, so the fit continues to refine as new orientations are explored
- A FlySight in freefall, under canopy, and on landing covers a wide range of orientations over a full jump, giving the fitter excellent long-term angular coverage
- The 25 Hz gate is not a fixed "calibration window" — **calibration never stops**; the gate controls only how quickly the initial buffer fill occurs and how quickly each new orientation contributes a sample

### Buffer size and fit quality

The sphere buffer size is fixed inside the closed-source library binary and cannot be changed without patching the binary.  The actual capacity can be inferred empirically by watching the `s8` field plateau in the diagnostic log once the buffer is full.

If buffer utilization becomes a quality bottleneck (e.g., `s8` saturates early and quality stalls at OK):
- **Reduce the gate rate slightly** (e.g., 20 Hz instead of 25 Hz) so each buffer slot spans a wider angular range — more diversity per slot at the cost of a slower initial fill
- Use the `s8` plateau value as empirical data to tune the gate accordingly
- Patching the library binary to increase the internal buffer is theoretically possible given the offset map in [`motionfx_init.md`](motionfx_init.md), but is a last resort

### ODR-adaptive gate (planned implementation)

Replace the hardcoded `MAGCAL_SAMPLE_PERIOD_MS = 100 ms` with a value computed at runtime from the configured mag ODR, capped at `MAGCAL_MAX_HZ`:

```c
#define MAGCAL_MAX_HZ  25U    /* do not feed sphere fitter faster than this */

/* In MagCal_StartAlgorithm(): */
uint16_t  mag_hz           = mag_odr_table[cfg->mag_odr];
uint32_t  odr_period_ms    = (mag_hz > 0) ? (1000U / mag_hz) : 100U;
uint32_t  target_period_ms = 1000U / MAGCAL_MAX_HZ;          /* 40 ms */
s_sample_period_ms = (odr_period_ms > target_period_ms) ? odr_period_ms : target_period_ms;
```

| Configured ODR | `mag_hz` | ODR period | `s_sample_period_ms` | Effective cal rate |
|---|---|---|---|---|
| 0 (10 Hz) | 10 | 100 ms | 100 ms | 10 Hz (pass all) |
| 1 (20 Hz) | 20 | 50 ms | 50 ms | 20 Hz (pass all) |
| 2 (50 Hz) | 50 | 20 ms | 40 ms | 25 Hz (capped) |
| 3 (100 Hz, default) | 100 | 10 ms | 40 ms | 25 Hz (capped) |

Both the subsample gate check and the `MotionFX_MagCal_init()` period argument use `s_sample_period_ms`, keeping them consistent and accurate with respect to real `HAL_GetTick()` timestamps — correcting the inconsistency present in ST's reference implementation.

---

## Quality Levels

| Level | `MagCal_Quality_t` | Meaning |
|---|---|---|
| 0 | `MAG_CAL_QUALITY_UNKNOWN` | No fit yet; hard iron is zero |
| 1 | `MAG_CAL_QUALITY_POOR` | Fit converging; not yet applied |
| 2 | `MAG_CAL_QUALITY_OK` | Applied to fusion but not saved |
| 3 | `MAG_CAL_QUALITY_GOOD` | Applied and saved to disk |

Quality below OK is **never** applied to fusion.  This prevents an early bad fit from corrupting heading output.

---

## Apply vs. Save Logic

```
new_quality >= OK  AND  new_quality >= current_quality
    → update s_hi_gauss[], call FS_Fusion_SetMagHardIron()   (applied)
    → save (s_save_pending) if any of:
        - new_quality > current_quality
        - nothing has been saved/loaded yet this boot
        - new_quality == GOOD and it is > 20 mG from the hard iron in MAGCAL.BIN
```

- **Apply at OK**: keeps the running estimate live in the fusion filter as the fit improves.
- **Save on improvement or drift**: once at GOOD, a new GOOD solution is saved only if it has moved more than
  `MAGCAL_SAVE_DELTA_MG` (20 mG) from the stored one, so repeated identical solutions don't rewrite the card.
  Before this rule, a file loaded as GOOD could never be replaced (a May 2026 file holding [72, +381, 199] mG
  persisted until it was deleted by hand; the true offset was about [140, −120, 245] mG).
- **Reset via BLE `0x22`** clears RAM and the file and restarts the fit.

### Consistency check of the calibration in use

With the correct hard iron, `|m − hi|` is the local field strength in every orientation. Each fed sample
(10 Hz) adds to a window of `MAGCAL_CHECK_SAMPLES` (300, ~30 s):

- Windows where no axis spans at least 300 mG (too little rotation) are skipped; they neither pass nor fail.
- Otherwise the coefficient of variation of `|m − hi|` is computed. Two consecutive windows above 8% demote
  the calibration to UNKNOWN: it stays applied, but the next OK/GOOD solution replaces it and is saved.
  EVENT.CSV: `MagCal: calibration in use inconsistent (|B| spread X%), accepting new solutions`.
- The window restarts whenever a new solution is applied.

Thresholds come from replaying 13 bench sessions (26-12-22, 30 s windows at 10 Hz):

| Hard iron applied | Windows above 8%, two in a row |
|---|---|
| Good, [140, −120, 245] mG | 0 of 13 sessions |
| Weaker GOOD fit, [80, −120, 208] mG | 3 of 13 |
| Stale file, [72, 381, 199] mG | 11 of 13, typically within 60 s |

A single window can reach ~16% with a good offset (local magnetic disturbance), hence two in a row.

### Session summary

At the end of active mode EVENT.CSV gets:

```
MagCal summary: q=GOOD hi=[139,-117,241]e-3g, 1 new solutions, 1 saves, 0 rejected as inconsistent
MagCal |B| spread over 3 checked 30 s windows: last 1.4%, worst 1.9% (limit 8%)
```

`hi` is the hard iron in use at the end (mG). A good calibration shows a spread of a few percent.

---

## Persistence: `MAGCAL.BIN`

Located at the root of the SD card.  Binary format:

| Offset | Type | Size | Content |
|---|---|---|---|
| 0 | `float[3]` | 12 bytes | Hard iron X, Y, Z in gauss (ENU frame) |
| 12 | `uint8_t` | 1 byte | Quality level (0–3) |
| 13 | (padding) | 3 bytes | Alignment padding to 16 bytes |

`sizeof(MagCal_FileData_t)` is used for both reads and writes, so the file is always self-consistent regardless of struct padding.

On cold boot, `MagCal_Load()` reads this file once and applies it immediately.  On sleep/wake transitions the RAM values survive, so `MagCal_Load()` detects `s_quality != UNKNOWN` and skips the file read, calling `ApplyToFusion()` directly.

---

## Library Workarounds

### Gate byte (`state_base + 0x3C4`)

The MotionFX MagCal subsystem (separate from the AHRS) also uses a gate byte.  Every `MotionFX_MagCal_run()` / `MotionFX_MagCal_getParams()` call returns immediately (no-op) if this byte is zero.  The normal setter (`MotionFX_MagCal_init()`) sets it internally, but our custom init sequence must also set it explicitly:

```c
// In MagCal_StartAlgorithm():
const uint32_t fn         = (uint32_t)(MotionFX_MagCal_init) & ~1U;
const uint32_t state_base = *(const uint32_t *)(fn + 0x10C);  // pool pointer
*((volatile uint8_t *)(state_base + 964)) = 1;                // offset 0x3C4
```

### Sphere-fitter enable flag (`state_base + 0x48`)

`MotionFX_MagCal_init(period, enable=1)` resets the sphere buffer but inadvertently clears `state[0x48]` to 0.  `MotionFX_MagCal_run()` checks `state[0x48] != 0` before invoking the sphere fitter.  If left at 0, samples accumulate but no sphere fit is ever computed.

Fix: set the flag explicitly after every `MotionFX_MagCal_init()` call:

```c
*((volatile uint8_t *)(state_base + 0x48)) = 1;
```

### `cal_quality` strb truncation

`MFX_MagCal_output_t.cal_quality` is declared as an `int`-sized enum in our build, but the library stores only 1 byte via a Thumb `STRB` instruction.  The upper 3 bytes are therefore uninitialized.  Fix: always zero-initialize `data_out` before calling `MotionFX_MagCal_getParams()`:

```c
MFX_MagCal_output_t data_out = {0};
MotionFX_MagCal_getParams(&data_out);
```

### ISR safety

`MotionFX_MagCal_run()` uses significant stack and FPU registers.  Calling it from the mag data-ready ISR would corrupt the main fusion engine's FPU context.  `MagCal_Update()` therefore only buffers the sample (`s_pend_x/y/z`) and sets a UTIL_SEQ task flag.  `MagCal_SaveTask()` runs in main-loop task context where FPU use is safe.

---

## Diagnostic Logging

Every `MAGCAL_LOG_INTERVAL` (50) processed samples (~2 s at 25 Hz, ~5 s at 10 Hz), `EVENT.CSV` receives a line:

```
MagCal n=<count> rq=<raw_quality> hi=[<hx>,<hy>,<hz>] in=[<ix>,<iy>,<iz>] s8=<N> s10=<M> sq=<q> sf=<f>
```

| Field | Meaning |
|---|---|
| `n` | Total samples processed since init/reset |
| `rq` | Raw `MFX_MagCal_quality_t` value (0=UNKNOWN…3=GOOD) |
| `hi` | Current best hard iron in uT/50 × 1000 (approximately milligauss) |
| `in` | Last input sample in uT/50 × 1000 |
| `s8` | Sphere buffer point count (library state+8) |
| `s10` | Secondary sample counter (library state+10) |
| `sq` | Internal quality byte (library state+0x6c) |
| `sf` | Sphere-fitter enable flag (library state+0x48) — should always be 1 |

On mode entry, an additional one-time line is logged:

```
MagCal init q=<quality> hi=[<hx>,<hy>,<hz>]e-3g (state=0x<addr> gate=<g> sf=<f>)
```

`gate` should be 1 and `sf` should be 1; if either is 0 the workarounds failed.

On quality improvement (save triggered):

```
MagCal save q=<quality> hi=[<hx>,<hy>,<hz>]e-3 gauss
```

---

## BLE Interface

| Command | Opcode | Description |
|---|---|---|
| `SD_CMD_RESET_MAG_CAL` | `0x22` | Clear calibration, delete `MAGCAL.BIN`, restart algorithm |
| `SD_CMD_GET_MAG_CAL` | `0x34` | Query current hard iron (i16 milligauss × 3) and quality byte |

See [ble.md](ble.md) for full request/response formats.
