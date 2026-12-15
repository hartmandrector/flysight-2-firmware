# Firmware changes for data consumers — `developfusion` (Microfusion V-1)

For tools that read FlySight 2 recordings or the BLE stream: Sensor Fusion
Viewer, Polar, Baseline XR.

- **Covers:** builds from the `developfusion` branch, first tagged
  `v2026.12.13.microfusion-v1` (commit `db99fa6`).
- **Short version:** the **gyro values are now about 14.7% larger (correct)**.
  Check for the `$VAR,GYRO_SCALE_FIX,1` header line and don't apply any old
  correction when it's there. Everything else is backward compatible.

## 1. Gyro full-scale fix (action required)

**What was wrong.** Older firmware converted raw LSM6DSO gyro counts as
`raw × FS / 32768`. The datasheet sensitivity at ±2000 dps is 70 mdps/LSB,
not 2000/32768 = 61.04 mdps/LSB. Every angular rate was too small by a
factor of exactly

```
k = 70 / (2000 / 32768) = 1.14688
```

The factor is the same at every full scale (±250, ±500, ±1000, ±2000 dps).
All upstream FlySight 2 releases so far have this error.

**What changed.** The gyro is now scaled by the datasheet sensitivity, which
affects:

| Output | Effect |
|---|---|
| `$IMU` `wx`, `wy`, `wz` in SENSOR.CSV | ×1.14688 larger (correct) |
| BLE `SD_GYRO_Measurement` `wx`, `wy`, `wz` | ×1.14688 larger (correct) |
| `$IMU` quaternion (MotionFX) | now computed from the corrected gyro |

Units, column order and packet layout are unchanged.

### Detecting it in SENSOR.CSV

Fixed files have this header line, before `$DATA`:

```
$VAR,GYRO_SCALE_FIX,1
```

```python
def gyro_correction(header_vars):
    # header_vars: dict of the $VAR,<key>,<value> lines
    if header_vars.get("GYRO_SCALE_FIX") == "1":
        return 1.0          # already correct
    return 1.14688          # older firmware: multiply wx, wy, wz by this
```

Rely on the `$VAR` line, not on parsing the firmware version.

- Apply the correction to the angular rates only, never to the
  accelerometer.
- In older files, the logged quaternion was computed from the under-scaled
  gyro. Rescaling the gyro doesn't repair it. If you need attitude from old
  data, recompute it from the corrected gyro (as the viewer's ESKF does).
- If upstream adopts the fix, it may not write the same `$VAR`. We'll
  update this note when that happens.

### Detecting it over BLE

BLE has no header lines, so read the firmware version string:

1. Write `0x01` (`DS_CMD_GET_FW_VERSION`) to `DS_Control_Point`.
2. The indication is `F0 01 01 <ASCII version>`.

Treat the gyro as **fixed** if the version string contains `microfusion`
(for example `v2026.12.13.microfusion-v1`, or
`v2026.12.13.microfusion-v1-3-gabc1234` for later commits). Otherwise apply
the ×1.14688 correction.

ESKF builds are tagged `…microfusion-eskf-v<N>`, starting with
`v2026.12.14.microfusion-eskf-v1`. They also contain `microfusion`, so the
same rule covers them. Use `eskf` in the version string to select the ESKF
layout (separate attitude characteristic, NWU frame, see §4) instead of
the gyro-packet quaternion.

> Untagged development builds between the fix and the first tag report
> `v2026.09.09.develop-<N>-g<hash>` with N ≥ 51. Only the bench unit ran
> these, so clients can ignore them.

## 2. Time sync (no action required)

Older parsers keep working unchanged.

- **`$TIME`** (format unchanged: `time,tow,week`): more accurate and more
  trustworthy.
  - The PPS edge is time-stamped at interrupt entry (jitter now a few µs).
  - Each edge is labelled from the receiver's own navigation solution.
  - Edges before the receiver's time pulse is locked to GNSS are no longer
    logged. Before, they could be off by a few hundred ms or one whole
    second at start-up.
  - Rows still appear about once per second; the first one now comes a few
    seconds after the GNSS fix.
- **`$IMU` time:** now the sensor's data-ready edge. Older builds took it
  later and occasionally logged duplicate timestamps.
- **`$TMRK`** (new record, optional):
  - Each row pairs an MCU timestamp with the receiver's measurement of the
    same edge, to ~50 ns accuracy:

    ```
    $COL,TMRK,time,tow,week,count,acc,flags
    $UNIT,TMRK,s,s,,,ns,
    $TMRK,12.345678,345678.000123456,2448,17,42,0xf1
    ```

  - `tow` has 9 decimals.
  - `flags` is **hex text** (`0xf1`). Don't parse it as a float. Skip the
    record if you don't use it.
  - To ignore it, skip unknown `$` record types. That's the recommended
    behaviour for all records anyway.

## 3. Unchanged

- The `$IMU` column layout is
  `time,wx,wy,wz,ax,ay,az,temperature,q_w,q_x,q_y,q_z`.
- The quaternion is **float, 4 decimals**, from MotionFX 9-DOF, body → ENU.
  - It's identity for about the first 15 rows (~70 ms) while the filter
    initialises.
  - It's identity throughout when `Enable_Fusion: 0`.
- TRACK.CSV, `$BARO`, `$HUM`, `$MAG`, `$VBAT`, `$GNSS`: unchanged.
- The BLE GATT table is unchanged from earlier fork builds. Every sensor
  characteristic keeps its UUID and layout, and the gyro packet still
  carries the quaternion (`GYRO_BLE_BIT_QUATERNION`, ×10000, ENU).

## 4. Coming on `developESKF`: not in this build

For planning only. The ESKF branch:

- Removes the quaternion columns from `$IMU`, which goes back to the upstream
  8-column layout.
- Adds a separate `$ATT,time,q_w,q_x,q_y,q_z` record at `Att_Rate`
  (default 60 Hz), body → **NWU**.
- Moves the BLE quaternion to its own characteristic
  (`0000000D-8e22-4541-9d4c-21edae82ed19`).

Parse by `$COL` headers rather than fixed column positions, and both
branches can be handled by the same code. Details: [ble.md](ble.md),
[DEV-ROADMAP.md](DEV-ROADMAP.md).

> **BLE note when switching between the two branches:** the GATT handles
> differ, so a bonded client must forget and re-pair after reflashing.
> See "GATT Cache After Firmware Updates" in `ble.md` on `developESKF`.
