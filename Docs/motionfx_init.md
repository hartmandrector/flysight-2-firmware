# MotionFX Initialization Bypass (`fusion_integration.c`)

## Problem: `MotionFX_initialize()` Hangs on STM32WB5

The ST MotionFX library requires `MotionFX_initialize()` to be called once before any other API.  On STM32WB5, that function attempts to acquire a hardware semaphore (HSEM) that is reserved for the RF co-processor.  It blocks indefinitely waiting for the semaphore — the call never returns.

All other MotionFX public functions (`MotionFX_propagate`, `MotionFX_update`, `MotionFX_setKnobs`, etc.) also check a **gate byte** at a fixed offset in a library-internal global state blob, and return immediately (no-op) if it is zero.  `MotionFX_initialize()` is the only function that normally sets that byte.

The bypass therefore has three parts, executed in order:

1. **Set the gate byte** — so all public APIs stop returning early.
2. **Initialize the per-instance state buffer** — replicating what `MotionFX_initialize` would have done, specifically the Kalman covariance setup.
3. **Configure knobs** — set sensor orientations, output frame, and filter tuning.

---

## Step 1: Gate Byte (`MFX_SetGateByte`)

The library-internal global state pointer is stored in a Thumb-2 constant pool embedded within `MotionFX_initialize` itself — at word offset `+0x154` from the function's code address (with Thumb bit cleared).

```c
const uint32_t fn = (uint32_t)(MotionFX_initialize) & ~1U;  // strip Thumb bit
const uint32_t gs = *(const uint32_t *)(fn + 0x154U);       // global state ptr
*((volatile uint8_t *)(gs + 0x3C4U)) = 1U;                  // set gate byte
```

This offset was found by disassembly of the library binary and verified at runtime via the `EVENT.CSV` diagnostic log printed on first `MagCal_SaveTask()` run.

> **Library-version dependency:** If the MotionFX library `.a` file is updated, `fn + 0x154` must be re-verified by disassembly.  The init log line `gate=<g>` reports the gate byte value — it must be 1.

---

## Step 2: Per-Instance State Initialization (`MFX_ManualInitState`)

### Background: `MFX_emptyAttitude`

Inside `MotionFX_initialize`, the first thing the success path does is call an internal function `MFX_emptyAttitude(state_ptr)`.  That function:

- Reads `DataHist_parameters` (a library-internal constant table) to compute initial Kalman covariance matrices **P**, **Q**, and **R**
- Writes those matrices and several scalar fields into the 2432-byte per-instance state buffer at offsets 8, 12, 16, 20, 36, 48, and 88–184

Without these covariances the filter initializes with **K ≈ 0** (degenerate all-zero covariances).  A Kalman gain near zero means measurements have no effect, so the filter behaves as a pure gyro integrator — accelerometer tilt correction and magnetometer heading correction are both ignored.  This was the root cause observed before this fix was introduced.

### The Fix: Dynamic BL Decode

`MFX_emptyAttitude` is a local, non-exported symbol — it has no entry in the library's symbol table and cannot be called by name.  It is located at runtime by decoding the Thumb-2 `BL` instruction at `MotionFX_initialize + 0xb8` (the first internal call site in the success path, before the orientation-string `strcpy` calls):

```
MotionFX_initialize+0xb8:  BL  MFX_emptyAttitude   ← target decoded at runtime
MotionFX_initialize+0xbc:  ... strcpy(acc_orientation, ...) ...
```

The `BL T1` (32-bit branch-with-link) encoding is:

```
hw1: [15:11]=11110  [10]=S   [9:0]=imm10
hw2: [15:14]=11     [13]=J1  [12]=1  [11]=J2  [10:0]=imm11

I1 = NOT(J1 XOR S)
I2 = NOT(J2 XOR S)
imm32 = SignExtend(S : I1 : I2 : imm10 : imm11 : 0,  25)
target = (PC at BL) + imm32
       = (instruction_address + 4) + imm32
```

The decoded target address has bit 0 set (`| 1`) for Thumb interworking before calling:

```c
((init_fn_t)(target | 1U))(s_mfxstate);
```

After this call, `s_mfxstate` contains proper initial Kalman covariances.  `MFX_ConfigureKnobs()` (via `MotionFX_setKnobs`) then overwrites all user-visible knob fields.

> **Library-version dependency:** If the MotionFX library is updated, the `BL` at `+0xb8` must be re-confirmed by disassembly.  If the offset shifts, `MFX_CallEmptyAttitude` will branch to the wrong function and corrupt state or fault.

### State Buffer Size

```c
#define MFX_STATE_SIZE  2432
static uint8_t s_mfxstate[MFX_STATE_SIZE];
```

`MFX_STATE_SIZE` is verified at runtime against `MotionFX_GetStateSize()` via an `assert()`:

```c
assert(MotionFX_GetStateSize() <= MFX_STATE_SIZE);
```

This fires in Debug builds (when `NDEBUG` is not defined) and is a silent no-op in Release.

---

## Step 3: Knob Configuration (`MFX_ConfigureKnobs`)

```c
knobs.acc_orientation  = "enu"   // accelerometer: East, North, Up
knobs.gyro_orientation = "enu"   // gyroscope:     East, North, Up
knobs.mag_orientation  = "enu"   // magnetometer:  East, North, Up (remapped by mag.c)
knobs.output_type      = MFX_ENGINE_OUTPUT_ENU
knobs.LMode            = 1       // static gyro bias learning (device held still)
knobs.modx             = 1       // no decimation
knobs.gbias_acc_th_sc  = 2.0f × 0.000765f
knobs.gbias_gyro_th_sc = 2.0f × 0.002f
knobs.gbias_mag_th_sc  = 2.0f × 0.0015f
```

All three sensor orientation strings are `"enu"` because `mag.c` already remaps the back-mounted LIS2MDL output to ENU (negating X and Z), so no asymmetric remapping is needed here.  See [mag_cal.md](mag_cal.md) for the coordinate frame details.

---

## Initialization Call Sequence

```
FS_Fusion_Init()          ← called once per mode entry
    MFX_SetGateByte()         1. unlock library gate
    MFX_ManualInitState()     2. zero state, call MFX_emptyAttitude
    MFX_ConfigureKnobs()      3. set orientations + tuning knobs, enable 9X
    clear runtime variables

FS_Fusion_Start()         ← called at start of each recording
    MFX_ManualInitState()     re-initialize (fresh filter for each recording)
    MFX_ConfigureKnobs()
    fusion_active = true
```

`FS_Fusion_Init()` is called from `FS_ActiveControl_Init()`.  `FS_Fusion_Start()` is called from `FS_ActiveControl_Start()` just before logging begins.  Splitting init from start ensures the filter covariances are correct but the filter restarts cleanly at the beginning of each flight recording.

---

## MagCal Library Gate (Separate Subsystem)

The MotionFX MagCal subsystem (`MotionFX_MagCal_run` / `MotionFX_MagCal_getParams`) uses a **separate** gate byte and state structure.  These are distinct from the AHRS gate above.  See [mag_cal.md](mag_cal.md) for the MagCal-specific workarounds.

---

## 9-DOF vs. 6-DOF Mode

```c
#define MFX_6DOF_ONLY  0   // 0 = 9-DOF (default), 1 = 6-DOF (accel+gyro only)
```

Setting `MFX_6DOF_ONLY 1` disables magnetometer input (useful for diagnosing compass interference).  In normal operation it is 0 and `MotionFX_enable_9X()` is called.

---

## Output Discard Period

```c
#define SAMPLES_TO_DISCARD  15
```

The first 15 IMU-rate outputs (~150 ms at 100 Hz) are discarded while the filter converges.  `fusion_data.initialising` remains `true` during this period.

---

## Summary of Disassembly-Derived Offsets

These offsets are specific to the MotionFX library version currently in the repository.  If the library binary changes, all of them must be re-verified.

| Symbol / Use | How Located | Offset / Address |
|---|---|---|
| AHRS gate byte | `MotionFX_initialize` constant pool | `fn + 0x154` → `gs + 0x3C4` |
| `MFX_emptyAttitude` | BL decode at `MotionFX_initialize + 0xb8` | runtime computed |
| MagCal state pointer | `MotionFX_MagCal_init` constant pool | `fn + 0x10C` |
| MagCal gate byte | MagCal state pointer | `state_base + 0x3C4` (964) |
| MagCal sphere-fitter flag | MagCal state pointer | `state_base + 0x48` |
| MagCal sphere point count | MagCal state pointer | `state_base + 8` (uint16) |
| MagCal internal quality | MagCal state pointer | `state_base + 0x6c` |
