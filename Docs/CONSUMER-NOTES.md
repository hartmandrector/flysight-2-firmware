# Firmware notes for data consumers — Microfusion builds

For tools that read FlySight 2 recordings or the BLE stream: Sensor Fusion
Viewer, Polar, Baseline XR. One document covers both fork builds, so a
single parser can handle either one, and older upstream firmware too.

| Build | Branch | First tag | Attitude source |
|---|---|---|---|
| **Microfusion** | `developfusion` | `v2026.12.13.microfusion-v1` | ST MotionFX (9-DOF, magnetometer), quaternion inside `$IMU` |
| **Microfusion ESKF** | `developESKF` | `v2026.12.14.microfusion-eskf-v1` | On-device ESKF (GNSS-aided, no magnetometer), separate `$ATT` record |

Both builds share the gyro scale fix, the time-sync improvements and
`$TMRK`. They differ only in how attitude is delivered.

**Short version:**

1. If `$VAR,GYRO_SCALE_FIX,1` is in the header, the gyro is already correct.
   Otherwise multiply wx, wy, wz by 1.14688.
2. Find columns by their `$COL` names, never by position, and skip `$`
   record types you don't know.
3. Read attitude from `$ATT` if the file has a `$COL,ATT` header. Otherwise
   read it from the `q_*` columns of `$IMU`, if present. The two use
   **different navigation frames** (§4).

## 1. Identifying the build

### SENSOR.CSV header

```
$VAR,FIRMWARE_VER,v2026.12.14.microfusion-eskf-v1
$VAR,GYRO_SCALE_FIX,1
$COL,IMU,time,wx,wy,wz,ax,ay,az,temperature
$COL,ATT,time,q_w,q_x,q_y,q_z
```

Decide from the header **lines**, not the version string:

| Header shows | Meaning |
|---|---|
| `$VAR,GYRO_SCALE_FIX,1` | Gyro already correct (both builds) |
| `$COL,ATT,...` | ESKF build: attitude in `$ATT`, NWU frame |
| `$COL,IMU,...,q_w,q_x,q_y,q_z` | MotionFX build (or older firmware): attitude in `$IMU`, ENU frame |
| `$COL,TMRK,...` | `$TMRK` time marks present (optional, §3) |

### BLE (no header lines)

1. Write `0x01` (`DS_CMD_GET_FW_VERSION`) to `DS_Control_Point`
   (`00000007-8e22-4541-9d4c-21edae82ed19`) with indications enabled.
2. The reply is `F0 01 01 <ASCII version>`.

| Version string contains | Gyro | Attitude over BLE |
|---|---|---|
| `microfusion-eskf` | fixed | `SD_ATT_Measurement` characteristic, NWU |
| `microfusion` (no `eskf`) | fixed | quaternion in `SD_GYRO_Measurement`, ENU |
| neither | apply ×1.14688 | quaternion in `SD_GYRO_Measurement` if fusion is on, ENU |

Later commits report e.g. `v2026.12.14.microfusion-eskf-v1-3-gabc1234`, so
match by substring. A robust BLE client can also just check whether
`SD_ATT_Measurement` exists after service discovery.

> Untagged development builds between the gyro fix and the first tags
> report `v2026.09.09.develop-<N>-g<hash>` with N ≥ 51. Only the bench unit
> ran these, so clients can ignore them.

## 2. Gyro full-scale fix (both builds; action required)

**What was wrong.** Older firmware converted raw LSM6DSO gyro counts as
`raw × FS / 32768`. The datasheet sensitivity at ±2000 dps is 70 mdps/LSB,
not 2000/32768 = 61.04 mdps/LSB, so every angular rate was too small by
exactly

```
k = 70 / (2000 / 32768) = 1.14688
```

The factor is the same at every full scale (±250 to ±2000 dps). All
upstream FlySight 2 releases so far have this error.

**What changed.** The gyro is scaled by the datasheet sensitivity, in:

- `$IMU` `wx`, `wy`, `wz`;
- BLE `SD_GYRO_Measurement` `wx`, `wy`, `wz`;
- every on-device attitude estimate (MotionFX and ESKF), since both use the
  corrected gyro.

Units and layouts are unchanged.

```python
def gyro_correction(header_vars):
    # header_vars: dict of the $VAR,<key>,<value> lines
    return 1.0 if header_vars.get("GYRO_SCALE_FIX") == "1" else 1.14688
```

- Correct the angular rates only, never the accelerometer.
- The quaternion in older files was computed from the under-scaled gyro.
  Rescaling the gyro doesn't repair it; recompute attitude from the
  corrected gyro if you need it.
- If upstream adopts the fix, it may not write the same `$VAR`. We'll
  update this note when that happens.

## 3. Time sync (both builds; no action required)

Older parsers keep working unchanged.

- **`$TIME`** (format unchanged: `time,tow,week`): more accurate and more
  trustworthy.
  - The PPS edge is timestamped at interrupt entry (jitter a few µs).
  - Each edge is labelled from the receiver's own navigation solution.
  - Edges from before the receiver's time pulse locks to GNSS are no longer
    logged. Before, they could be off by a few hundred ms or one whole
    second at start-up.
  - Rows still appear about once per second; the first one now comes a few
    seconds after the GNSS fix.
- **`$IMU` time:** the sensor's data-ready edge. Older builds took it later
  and occasionally logged duplicate timestamps.
- **`$TMRK`** (new, optional): pairs an MCU timestamp with the receiver's
  measurement of the same edge, to ~50 ns.

  ```
  $COL,TMRK,time,tow,week,count,acc,flags
  $UNIT,TMRK,s,s,,,ns,
  $TMRK,12.345678,345678.000123456,2448,17,42,0xf1
  ```

  - `tow` has 9 decimals.
  - `flags` is **hex text** (`0xf1`); don't parse it as a number.
  - To ignore it, skip unknown `$` record types.
- The ESKF build also uses this timing internally: it maps each GNSS
  velocity to sensor time through the labelled PPS edges.

## 4. Attitude: the one difference between the builds

### 4.1 Microfusion (`developfusion`): quaternion in `$IMU`

```
$COL,IMU,time,wx,wy,wz,ax,ay,az,temperature,q_w,q_x,q_y,q_z
$UNIT,IMU,s,deg/s,deg/s,deg/s,g,g,g,deg C,,,,
$IMU,9.403211,-0.560,-0.070,0.070,0.03271,0.01806,0.98974,25.93,-0.5223,-0.0142,0.0050,-0.8526
```

- One quaternion per IMU sample (~208 Hz), as **float with 4 decimals**.
  Renormalise before use: |q| can be off by about 2e-4, which looks like a
  ~2° step if you take the dot product of consecutive rows without
  normalising.
- MotionFX 9-DOF: heading is **magnetic**, from the magnetometer.
- **Frame:** body → **ENU** (East-North-Up).
- It's identity for the first ~15 rows (~70 ms) while the filter
  initialises, and identity throughout when `Enable_Fusion: 0`.
- **BLE:** carried in `SD_GYRO_Measurement` when mask bit `0x10`
  (`GYRO_BLE_BIT_QUATERNION`) is set: 4 × int16 (w, x, y, z), ×10000,
  after the temperature field; max packet 28 bytes. The bit is on by
  default (mask `0xF0`).

### 4.2 Microfusion ESKF (`developESKF`): separate `$ATT` record

```
$COL,IMU,time,wx,wy,wz,ax,ay,az,temperature
$COL,ATT,time,q_w,q_x,q_y,q_z
$UNIT,ATT,s,,,,
$ATT,43.448218,0.70711,0.00000,0.00000,-0.70711
```

- `$IMU` is back to the upstream 8-column layout, with no quaternion.
- `$ATT` comes at `Att_Rate` (config, default 60 Hz, range 1–200), as
  **float with 5 decimals**.
  - Each row is taken at an IMU sample, and its `time` is that sample's
    time, the same clock as `$IMU`.
  - At 60 Hz the rows are 15–20 ms apart, not exactly 16.7 ms.
- With `Enable_Fusion: 0` (or the IMU disabled) there are no `$ATT` rows at
  all.
- **Frame:** body → **NWU** (North-West-Up): `v_nav = q ⊗ v_body ⊗ q*`. The
  body frame is the `$IMU` axes in both builds.
- **Heading** (no magnetometer):
  - Tilt is absolute from the start.
  - Yaw starts arbitrary at power-on and drifts slowly until the ESKF
    aligns it from GNSS. That needs ~20 s of real GNSS-measured
    acceleration: the climb to exit, the exit itself, or driving.
  - On alignment, yaw **steps once** to true heading.
  - After 10 s without GNSS it falls back to relative heading, and it can
    step again when it re-aligns.
  - Status lines in EVENT.CSV:
    - `ESKF: levelled …` (start, relative heading)
    - `ESKF: heading aligned, rotated N deg …`
    - `ESKF: no GNSS update for 10 s, AHRS`
    - `ESKF: GNSS aiding resumed`
    - `ESKF: … re-aligning heading`
    - `ESKF: reset (…)`
- **BLE:** separate characteristic `SD_ATT_Measurement`
  (`0000000D-8e22-4541-9d4c-21edae82ed19`, Read/Notify, 13 bytes):
  - byte 0: mask (`0xC0`);
  - uint32 time in ms (same clock as accel/gyro);
  - 4 × int16 (w, x, y, z) ×10000.
- The rate is `Att_Rate` divided by the attitude divider (`sensor_id` 5).
  Set `BLE_Att_Divider: 1` for VR; the default 0 auto-divides within the
  shared BLE budget and can leave only a few Hz.
- `SD_GYRO_Measurement` no longer carries a quaternion (max 20 bytes; bit
  `0x10` never set).
- New config keys: `Att_Rate`, `BLE_Att_Divider`, `Fusion_GNSS_Lag`. The
  MotionFX/MagCal keys and their BLE opcodes (`0x20`–`0x22`, `0x34`) are
  gone.

### 4.3 Converting between frames

Both quaternions rotate body (`$IMU` axes) into the navigation frame; only
the navigation axes differ:

```
q_enu = (√½, 0, 0,  √½) ⊗ q_nwu      # +90° about Up
q_nwu = (√½, 0, 0, −√½) ⊗ q_enu
```

Worked example: device flat, face up, light edge (+y) pointing North.

- ENU: q = (1, 0, 0, 0)
- NWU: q = (√½, 0, 0, −√½)

### 4.4 One parser for both

```python
def attitude_rows(records, cols):
    """records: {'$IMU': [...], '$ATT': [...]} split by record type.
    cols: {'IMU': [names], 'ATT': [names]} from the $COL lines.
    Yields (time, q_wxyz, frame)."""
    if 'ATT' in cols:                              # ESKF build
        i = {n: k for k, n in enumerate(cols['ATT'])}
        for r in records.get('$ATT', []):
            yield r[i['time']], [r[i[n]] for n in ('q_w', 'q_x', 'q_y', 'q_z')], 'NWU'
    elif 'q_w' in cols.get('IMU', []):             # MotionFX build / older firmware
        i = {n: k for k, n in enumerate(cols['IMU'])}
        for r in records.get('$IMU', []):
            yield r[i['time']], [r[i[n]] for n in ('q_w', 'q_x', 'q_y', 'q_z')], 'ENU'
    # else: no on-device attitude (upstream firmware); compute it yourself
```

## 5. BLE notes for both builds

- **Re-pair after switching builds.** The ESKF build has one extra
  characteristic, so every Starter_Pistol and Device_State handle differs
  by 3 between the two builds.
  - The firmware sends no Service Changed indication. Bonded Android/iOS
    clients (including Quest) keep the cached handle table, so writes go to
    the wrong handle.
  - Symptom: mode commands (sleep/active) stop working while sensor
    settings still work.
  - Fix: forget the FlySight and pair again, or call
    `BluetoothGatt.refresh()` on Android before `discoverServices()`.
- **Mode commands** (`DS_Control_Point`): `0x10` sleep, `0x11` active,
  `0x12` start.
  - Changes are only allowed from sleep or to sleep. Active → active or
    active → start returns `F0 <op> 05`.
  - The switch happens after the reply indication is confirmed, or after
    200 ms without indications.
  - A second request before the first completes returns `06` (busy).
- Everything else (GNSS, baro, humidity, accel, mag characteristics; the
  `SD_Control_Point` opcodes) is identical in both builds and matches
  [ble.md](ble.md).

## 6. Unchanged in both builds

TRACK.CSV, `$GNSS`, `$BARO`, `$HUM`, `$MAG`, `$VBAT`, `$RAW` and the
accelerometer scaling are unchanged from upstream.
