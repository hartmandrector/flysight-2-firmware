# MotionFX Memory Footprint

Build: `developfusion`, 2026-05-21  
Device: STM32WB5MMGHX — RAM1 = 192 KB (0x2FFFC), Flash = 544 KB (0x88000)

---

## MotionFX allocations

| Symbol | Section | Address | Size |
|--------|---------|---------|------|
| `s_mfxstate` — Kalman filter state (user buffer) | BSS | `0x20003448` | 2,432 B |
| `s_mfx_out` — filter output struct | BSS | `0x2000340C` | 60 B |
| `memsState` — MagCal internal state (library) | BSS | `0x20000254` | 960 B |
| `magProcBuff` — MagCal sphere-fitter buffer (library) | BSS | `0x2000061C` | 1,040 B |
| mag_cal.c app state (hi_gauss, quality flags, etc.) | BSS | `0x2000e1b9` | ~60 B |
| **Total** | | | **≈ 4,552 B** |

`s_mfxstate` is our explicitly sized buffer (`MFX_STATE_SIZE 2432`).  
`memsState` and `magProcBuff` are internal to the library — no user allocation required.

---

## Overall device utilization

| Region | Used | Available | Utilization |
|--------|------|-----------|-------------|
| Flash | 205,592 B (text + data) | 557,056 B | 36.9% |
| Static RAM (data + bss) | 104,604 B | 196,604 B | 53.2% |

Remaining ~92 KB of RAM is runtime headroom for stack and heap.  
Linker minimums: stack 1 KB (`_Min_Stack_Size 0x400`), heap 512 B (`_Min_Heap_Size 0x200`).

### Largest static RAM consumers

| Symbol | Size |
|--------|------|
| `scratchBuffer` | 32,768 B |
| `imuBuf` | 32,016 B |
| `s_mfxstate` | 2,432 B |
| `memsState` + `magProcBuff` (MagCal) | 2,000 B |
