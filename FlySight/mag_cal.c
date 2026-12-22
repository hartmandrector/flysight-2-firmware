/***************************************************************************
**                                                                        **
**  FlySight 2 firmware                                                   **
**  Copyright 2024 Bionic Avionics Inc.                                   **
**                                                                        **
**  This program is free software: you can redistribute it and/or modify  **
**  it under the terms of the GNU General Public License as published by  **
**  the Free Software Foundation, either version 3 of the License, or     **
**  (at your option) any later version.                                   **
**                                                                        **
**  This program is distributed in the hope that it will be useful,       **
**  but WITHOUT ANY WARRANTY; without even the implied warranty of        **
**  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         **
**  GNU General Public License for more details.                          **
**                                                                        **
**  You should have received a copy of the GNU General Public License     **
**  along with this program.  If not, see <http://www.gnu.org/licenses/>. **
**                                                                        **
****************************************************************************
**  Contact: Bionic Avionics Inc.                                         **
**  Website: http://flysight.ca/                                          **
****************************************************************************/

#include "mag_cal.h"
#include "app_conf.h"
#include "config.h"
#include "ff.h"
#include "fusion_integration.h"
#include "log.h"
#include "motion_fx.h"
#include "main.h"
#include "sensor_odr.h"
#include "stm32_seq.h"
#include <math.h>

/*
 * Persistent calibration cache file on the SD card.
 * Layout: float hi_gauss[3]  (12 bytes)
 *         uint8_t quality     ( 1 byte)
 * sizeof(MagCal_FileData_t) may be 16 due to trailing alignment padding;
 * we always write and read with sizeof(), so it is self-consistent.
 */
#define MAGCAL_BIN_PATH   "/MAGCAL.BIN"

typedef struct
{
    float   hi_gauss[3];   /* hard iron offset in gauss */
    uint8_t quality;       /* MagCal_Quality_t cast to uint8_t */
} MagCal_FileData_t;

/*
 * Unit conversions
 *
 * LIS2MDL produces gauss stored as int16_t * 1000 (milligauss).
 * MotionFX MagCal wants uT/50.
 *   1 gauss = 100 uT
 *   1 uT/50 = 50 uT ... wait, uT/50 means "the value represents uT divided by 50"
 *   so 1 unit of uT/50 = 1/50 uT ... no.
 *   The field is labelled [uT/50], meaning the physical quantity divided by 50.
 *   So: value_ut50 = physical_uT / 50
 *   1 gauss = 100 uT  =>  value_ut50 = 100 / 50 = 2
 *   Therefore: milligauss_int16 / 1000 [gauss] * 2 [uT/50 per gauss] = milligauss / 500
 *
 * hi_bias output is also in [uT/50]:
 *   hi_gauss = hi_bias_ut50 / 2
 */
#define MILLIGAUSS_TO_UT50   (1.0f / 500.0f)   /* int16 mg -> float uT/50 */
#define UT50_TO_GAUSS        (0.5f)             /* float uT/50 -> float gauss */

/*
 * Maximum rate at which samples are fed to the MotionFX sphere fitter.
 * At 100 Hz ODR the sphere buffer fills in ~2 s from a narrow arc of
 * orientations, which produces UNKNOWN fits.  Capping at MAGCAL_MAX_HZ
 * ensures the device has moved appreciably between successive accepted
 * samples, enforcing angular diversity in the buffer.
 *
 * The actual gate period is computed from the configured mag ODR at
 * MagCal_StartAlgorithm() time and stored in s_sample_period_ms.
 * If the ODR period is already longer than the cap, all samples pass through.
 *
 * 10 Hz gives a ~30 s fill window (300 samples / 10 Hz) which is long enough
 * to cover all orientations in a mounted/helmet calibration.  25 Hz was too
 * fast (12 s window) for a user to achieve sufficient angular coverage while
 * wearing the device.
 */
#define MAGCAL_MAX_HZ   10U   /* sphere-fitter feed rate cap */

/*
 * Persist a GOOD solution whenever it moves this far (mG, vector distance)
 * from the one on disk, not only when quality improves. Otherwise a stale
 * MAGCAL.BIN loaded as GOOD can never be replaced.
 */
#define MAGCAL_SAVE_DELTA_MG    20.0f

/*
 * Consistency check of the calibration in use: with the right hard iron,
 * |m - hi| is the local field strength in every orientation. Over windows
 * of MAGCAL_CHECK_SAMPLES fed samples (~30 s) with enough rotation (some
 * axis spans MAGCAL_CHECK_MIN_SPAN_MG), compute the coefficient of variation
 * of |m - hi|. MAGCAL_CHECK_FAIL_RUN consecutive windows above
 * MAGCAL_CHECK_MAX_CV demote the calibration, so the next OK/GOOD solution
 * replaces it (and is saved). Thresholds from 13 bench sessions (26-12-22):
 * a good offset never tripped; the stale file's offset tripped within ~60 s.
 */
#define MAGCAL_CHECK_SAMPLES      300U
#define MAGCAL_CHECK_MIN_SPAN_MG  300.0f
#define MAGCAL_CHECK_MAX_CV       0.08f
#define MAGCAL_CHECK_FAIL_RUN     2U

/* ---- Module-level persistent state (survives active/sleep transitions) ---- */

/* Best calibration quality seen since boot/hard-reset */
static MagCal_Quality_t s_quality = MAG_CAL_QUALITY_UNKNOWN;

/* Hard iron estimate in gauss, corresponding to s_quality */
static float s_hi_gauss[3] = {0.0f, 0.0f, 0.0f};

/* Set when a quality improvement needs to be persisted to disk */
static volatile bool s_save_pending = false;

/* Hard iron currently in MAGCAL.BIN (gauss), if any */
static float s_saved_hi_gauss[3] = {0.0f, 0.0f, 0.0f};
static bool  s_saved_valid = false;

/* Consistency-check window (task context) */
static uint32_t s_chk_n;
static float    s_chk_sum, s_chk_sum2;
static float    s_chk_min[3], s_chk_max[3];
static uint32_t s_chk_fail_run;

/* Per-session statistics for the summary line */
static uint32_t s_sess_solutions;   /* distinct solutions applied */
static uint32_t s_sess_saves;
static uint32_t s_sess_demotions;
static uint32_t s_sess_windows;     /* windows with enough rotation */
static float    s_sess_cv_last;
static float    s_sess_cv_worst;

/* Counts samples processed by the task */
static uint32_t s_update_count = 0;

/* Set every LOG_INTERVAL processed samples to write a status line to EVENT.CSV */
static bool s_log_pending = false;

/* Most recent raw output from MotionFX_MagCal_getParams */
static float s_last_hi_bias[3] = {0.0f, 0.0f, 0.0f};
static MagCal_Quality_t s_last_quality = MAG_CAL_QUALITY_UNKNOWN;
static MFX_MagCal_quality_t s_last_raw_quality = MFX_MAGCALUNKNOWN;

/* Last input values (uT/50) saved for diagnostic logging */
static float s_last_data_in[3] = {0.0f, 0.0f, 0.0f};

/* Pending input buffered from ISR for processing in task context */
static volatile bool s_run_pending = false;
static volatile int16_t s_pend_x, s_pend_y, s_pend_z;
static volatile int      s_pend_ts;

#define MAGCAL_LOG_INTERVAL   50   /* ~5 s at 10 Hz; reduce after diagnosis */

/* Set once on first task execution to log the runtime state address and gate byte */
static bool s_first_task_run = false;

/* Cached state_base pointer (populated on first task run) */
static uint32_t s_state_base = 0;

/* Subsample gate: timestamp of last call forwarded to MagCal library (ms) */
static uint32_t s_last_cal_tick = 0;

/* Gate period (ms) computed from mag ODR and MAGCAL_MAX_HZ at init time */
static uint32_t s_sample_period_ms = 100;

/* ---- Internal helpers ---- */

static void MagCal_Save(void);  /* forward declaration */
static void MagCal_StartAlgorithm(void);  /* forward declaration */
static MagCal_Quality_t MFXQualityMap(MFX_MagCal_quality_t q);  /* forward declaration */
static void ApplyToFusion(void);  /* forward declaration */

static const char * const quality_names[] = { "UNKNOWN", "POOR", "OK", "GOOD" };

static float HiDistanceMg(const float a[3], const float b[3])
{
    const float dx = (a[0] - b[0]) * 1000.0f;
    const float dy = (a[1] - b[1]) * 1000.0f;
    const float dz = (a[2] - b[2]) * 1000.0f;
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

static void CheckReset(void)
{
    s_chk_n = 0;
    s_chk_sum = 0.0f;
    s_chk_sum2 = 0.0f;
    for (int i = 0; i < 3; i++)
    {
        s_chk_min[i] = 1e9f;
        s_chk_max[i] = -1e9f;
    }
}

/* Feed one sample (mG) to the consistency check of the calibration in use */
static void CheckSample(int16_t x, int16_t y, int16_t z)
{
    const float m[3] = { (float)x, (float)y, (float)z };
    float r2 = 0.0f;

    if (s_quality < MAG_CAL_QUALITY_OK)
    {
        return;
    }

    for (int i = 0; i < 3; i++)
    {
        const float d = m[i] - s_hi_gauss[i] * 1000.0f;
        r2 += d * d;
        if (m[i] < s_chk_min[i]) s_chk_min[i] = m[i];
        if (m[i] > s_chk_max[i]) s_chk_max[i] = m[i];
    }
    s_chk_sum += sqrtf(r2);
    s_chk_sum2 += r2;

    if (++s_chk_n < MAGCAL_CHECK_SAMPLES)
    {
        return;
    }

    float span = 0.0f;
    for (int i = 0; i < 3; i++)
    {
        const float sp = s_chk_max[i] - s_chk_min[i];
        if (sp > span) span = sp;
    }

    /* Windows without enough rotation neither pass nor fail */
    if (span >= MAGCAL_CHECK_MIN_SPAN_MG)
    {
        const float n = (float)s_chk_n;
        const float mean = s_chk_sum / n;
        const float var = s_chk_sum2 / n - mean * mean;
        const float cv = ((mean > 0.0f) && (var > 0.0f)) ? sqrtf(var) / mean : 0.0f;

        ++s_sess_windows;
        s_sess_cv_last = cv;
        if (cv > s_sess_cv_worst) s_sess_cv_worst = cv;

        s_chk_fail_run = (cv > MAGCAL_CHECK_MAX_CV) ? (s_chk_fail_run + 1U) : 0U;
        if (s_chk_fail_run >= MAGCAL_CHECK_FAIL_RUN)
        {
            /* Keep applying it until something better arrives, but let
             * any OK/GOOD solution replace it and be saved */
            FS_Log_WriteEvent("MagCal: calibration in use inconsistent (|B| spread %lu.%lu%%), accepting new solutions",
                (unsigned long)(cv * 100.0f), (unsigned long)(cv * 1000.0f) % 10U);
            s_quality = MAG_CAL_QUALITY_UNKNOWN;
            s_chk_fail_run = 0;
            ++s_sess_demotions;
        }
    }

    CheckReset();
}

static void MagCal_SaveTask(void)
{
    /* One-time diagnostic: log state_base and gate byte to confirm whether
     * the constant-pool gate-byte hack actually worked at runtime. */
    if (!s_first_task_run)
    {
        const uint32_t fn = (uint32_t)(MotionFX_MagCal_init) & ~1U;
        const uint32_t sb = *(const uint32_t *)(fn + 0x10C);
        const uint8_t  gb = *((volatile uint8_t *)(sb + 964));
        const uint8_t  sf = *((volatile uint8_t *)(sb + 0x48));
        s_state_base = sb;
        FS_Log_WriteEvent("MagCal init q=%s hi=[%ld,%ld,%ld]e-3g (state=0x%lx gate=%d sf=%d)",
            quality_names[s_quality],
            (long)(s_hi_gauss[0] * 1000.0f),
            (long)(s_hi_gauss[1] * 1000.0f),
            (long)(s_hi_gauss[2] * 1000.0f),
            (unsigned long)sb, (int)gb, (int)sf);
        s_first_task_run = true;
    }

    if (s_run_pending)
    {
        MFX_MagCal_input_t data_in;
        /* Zero-init so the upper 3 bytes of cal_quality (a 4-byte int in our
         * build but written as 1 byte by the library's strb) stay zero.
         * Without this, uninitialized stack bytes produce rq garbage. */
        MFX_MagCal_output_t data_out = {0};
        MagCal_Quality_t new_quality;

        s_run_pending = false;

        /* Convert milligauss to uT/50 */
        data_in.mag[0]    = (float)s_pend_x * MILLIGAUSS_TO_UT50;
        data_in.mag[1]    = (float)s_pend_y * MILLIGAUSS_TO_UT50;
        data_in.mag[2]    = (float)s_pend_z * MILLIGAUSS_TO_UT50;
        data_in.time_stamp = (int)s_pend_ts;

        /* Run calibration step — safe here in main-loop task context */
        s_last_data_in[0] = data_in.mag[0];
        s_last_data_in[1] = data_in.mag[1];
        s_last_data_in[2] = data_in.mag[2];
        MotionFX_MagCal_run(&data_in);
        MotionFX_MagCal_getParams(&data_out);

        s_last_raw_quality = data_out.cal_quality;
        new_quality = MFXQualityMap(data_out.cal_quality);

        s_last_quality    = new_quality;

        CheckSample(s_pend_x, s_pend_y, s_pend_z);

        s_last_hi_bias[0] = data_out.hi_bias[0];
        s_last_hi_bias[1] = data_out.hi_bias[1];
        s_last_hi_bias[2] = data_out.hi_bias[2];

        s_update_count++;
        if ((s_update_count % MAGCAL_LOG_INTERVAL) == 0)
        {
            s_log_pending = true;
        }

        /* Apply to fusion whenever quality is at least OK and at least as
         * good as what we currently have — keeps the running sphere-fit
         * estimate current in the fusion engine.
         * Save to disk only when quality strictly improves — prevents
         * constant SD writes while sitting at GOOD quality.  Use the
         * 0x22 BLE Reset command to force a fresh save after recalibration. */
        if (new_quality >= MAG_CAL_QUALITY_OK && new_quality >= s_quality)
        {
            bool quality_improved = (new_quality > s_quality);
            float hi[3];
            /* Guard against NaN/Inf — treat as 0 rather than corrupting MAGCAL.BIN */
            hi[0] = isfinite(data_out.hi_bias[0]) ? data_out.hi_bias[0] * UT50_TO_GAUSS : 0.0f;
            hi[1] = isfinite(data_out.hi_bias[1]) ? data_out.hi_bias[1] * UT50_TO_GAUSS : 0.0f;
            hi[2] = isfinite(data_out.hi_bias[2]) ? data_out.hi_bias[2] * UT50_TO_GAUSS : 0.0f;

            if (quality_improved || (HiDistanceMg(hi, s_hi_gauss) > 1.0f))
            {
                /* New solution: restart the consistency check on it */
                ++s_sess_solutions;
                CheckReset();
                s_chk_fail_run = 0;
            }

            s_quality = new_quality;
            s_hi_gauss[0] = hi[0];
            s_hi_gauss[1] = hi[1];
            s_hi_gauss[2] = hi[2];
            ApplyToFusion();

            /* Save on improvement, when nothing is on disk yet, or when a
             * GOOD solution has moved away from the stored one */
            if (quality_improved || !s_saved_valid ||
                ((new_quality == MAG_CAL_QUALITY_GOOD) &&
                 (HiDistanceMg(s_hi_gauss, s_saved_hi_gauss) > MAGCAL_SAVE_DELTA_MG)))
            {
                s_save_pending = true;
            }
        }
    }

    if (s_log_pending)
    {
        /* Use 99999 sentinel to flag NaN/Inf in hi_bias (ARM: (long)NaN == 0) */
        long hx = isfinite(s_last_hi_bias[0]) ? (long)(s_last_hi_bias[0] * 1000.0f) : 99999L;
        long hy = isfinite(s_last_hi_bias[1]) ? (long)(s_last_hi_bias[1] * 1000.0f) : 99999L;
        long hz = isfinite(s_last_hi_bias[2]) ? (long)(s_last_hi_bias[2] * 1000.0f) : 99999L;
        s_log_pending = false;
        /* Read sphere-buffer point count (state+8, halfword) and raw
         * internal quality byte (state+0x6c) to diagnose rq=0. */
        uint16_t s8  = (s_state_base != 0) ? *((volatile uint16_t *)(s_state_base + 8))   : 0xFFFF;
        uint16_t s10 = (s_state_base != 0) ? *((volatile uint16_t *)(s_state_base + 10))  : 0xFFFF;
        uint8_t  sq  = (s_state_base != 0) ? *((volatile uint8_t  *)(s_state_base + 0x6c)) : 0xFF;
        uint8_t  sf2 = (s_state_base != 0) ? *((volatile uint8_t  *)(s_state_base + 0x48)) : 0xFF;
        FS_Log_WriteEvent("MagCal n=%lu rq=%d hi=[%ld,%ld,%ld] in=[%ld,%ld,%ld] s8=%u s10=%u sq=%u sf=%u",
            (unsigned long)s_update_count,
            (int)s_last_raw_quality,
            hx, hy, hz,
            (long)(s_last_data_in[0] * 1000.0f),
            (long)(s_last_data_in[1] * 1000.0f),
            (long)(s_last_data_in[2] * 1000.0f),
            (unsigned)s8, (unsigned)s10, (unsigned)sq, (unsigned)sf2);
    }
    if (s_save_pending)
    {
        s_save_pending = false;
        FS_Log_WriteEvent("MagCal save q=%s hi=[%ld,%ld,%ld]e-3 gauss",
            quality_names[s_quality],
            (long)(s_hi_gauss[0] * 1000.0f),
            (long)(s_hi_gauss[1] * 1000.0f),
            (long)(s_hi_gauss[2] * 1000.0f));
        MagCal_Save();
        ++s_sess_saves;
    }
}

static MagCal_Quality_t MFXQualityMap(MFX_MagCal_quality_t q)
{
    switch (q)
    {
    case MFX_MAGCALPOOR:   return MAG_CAL_QUALITY_POOR;
    case MFX_MAGCALOK:     return MAG_CAL_QUALITY_OK;
    case MFX_MAGCALGOOD:   return MAG_CAL_QUALITY_GOOD;
    default:               return MAG_CAL_QUALITY_UNKNOWN;
    }
}

static void ApplyToFusion(void)
{
    FusionVector hi;
    hi.axis.x = s_hi_gauss[0];
    hi.axis.y = s_hi_gauss[1];
    hi.axis.z = s_hi_gauss[2];
    FS_Fusion_SetMagHardIron(hi);
}

/*
 * Load calibration from MAGCAL.BIN on the SD card.
 * Called only once on cold boot (s_quality == UNKNOWN).
 * FATFS is already mounted by active_mode.c before MagCal_Init() is reached.
 */
static void MagCal_Load(void)
{
    FIL f;
    UINT br;
    MagCal_FileData_t data;

    /* If we already have an in-RAM calibration (sleep/wake cycle), re-apply
     * it to the freshly initialised fusion module and return — no file I/O. */
    if (s_quality != MAG_CAL_QUALITY_UNKNOWN)
    {
        ApplyToFusion();
        return;
    }

    if (f_open(&f, MAGCAL_BIN_PATH, FA_READ) != FR_OK)
    {
        return;
    }

    if ((f_read(&f, &data, sizeof(data), &br) == FR_OK) &&
        (br == sizeof(data)) &&
        (data.quality > (uint8_t)MAG_CAL_QUALITY_UNKNOWN) &&
        (data.quality <= (uint8_t)MAG_CAL_QUALITY_GOOD))
    {
        s_quality     = (MagCal_Quality_t)data.quality;
        s_hi_gauss[0] = data.hi_gauss[0];
        s_hi_gauss[1] = data.hi_gauss[1];
        s_hi_gauss[2] = data.hi_gauss[2];
        s_saved_hi_gauss[0] = data.hi_gauss[0];
        s_saved_hi_gauss[1] = data.hi_gauss[1];
        s_saved_hi_gauss[2] = data.hi_gauss[2];
        s_saved_valid = true;
        ApplyToFusion();
    }

    f_close(&f);
}

/*
 * Save current calibration to MAGCAL.BIN.
 * Called whenever quality improves so the best-seen calibration is always
 * on disk.  FATFS is held by active_mode.c for the duration of active mode.
 */
static void MagCal_Save(void)
{
    FIL f;
    UINT bw;
    MagCal_FileData_t data;

    data.hi_gauss[0] = s_hi_gauss[0];
    data.hi_gauss[1] = s_hi_gauss[1];
    data.hi_gauss[2] = s_hi_gauss[2];
    data.quality     = (uint8_t)s_quality;

    if (f_open(&f, MAGCAL_BIN_PATH, FA_WRITE | FA_CREATE_ALWAYS) != FR_OK)
    {
        return;
    }

    if ((f_write(&f, &data, sizeof(data), &bw) == FR_OK) && (bw == sizeof(data)))
    {
        s_saved_hi_gauss[0] = s_hi_gauss[0];
        s_saved_hi_gauss[1] = s_hi_gauss[1];
        s_saved_hi_gauss[2] = s_hi_gauss[2];
        s_saved_valid = true;
    }
    f_close(&f);
}

/*
 * Gate byte + MotionFX_MagCal_init + sphere-fitter flag — extracted so both
 * MagCal_Init (on mode entry) and MagCal_Reset (on BLE command) can call it
 * without duplicating the workaround comment block.
 */
static void MagCal_StartAlgorithm(void)
{
    /* Compute gate period from configured mag ODR, capped at MAGCAL_MAX_HZ.
     * At 100 Hz ODR: odr_period=10ms, target=40ms → s_sample_period_ms=40 (25 Hz)
     * At  10 Hz ODR: odr_period=100ms, target=40ms → s_sample_period_ms=100 (pass all) */
    {
        const FS_Config_Data_t *cfg = FS_Config_Get();
        uint8_t  odr_idx        = (cfg->mag_odr < MAG_ODR_TABLE_SIZE) ? cfg->mag_odr : 0;
        uint16_t mag_hz         = mag_odr_table[odr_idx];
        uint32_t odr_period_ms  = (mag_hz > 0U) ? (1000U / mag_hz) : 100U;
        uint32_t target_ms      = 1000U / MAGCAL_MAX_HZ;  /* 100 ms at 10 Hz */
        s_sample_period_ms = (odr_period_ms > target_ms) ? odr_period_ms : target_ms;
    }

    /* Strip Thumb bit to get raw instruction address */
    const uint32_t fn = (uint32_t)(MotionFX_MagCal_init) & ~1U;
    /* Pool entry at fn+0x10C holds the library global state pointer */
    const uint32_t state_base = *(const uint32_t *)(fn + 0x10C);
    /* Gate byte: enables all three MagCal functions */
    *((volatile uint8_t *)(state_base + 964)) = 1;   /* state + 0x3C4 */

    /* (Re)start the MagCal algorithm with the computed period */
    MotionFX_MagCal_init((int)s_sample_period_ms, 1);

    /*
     * Sphere-fitter enable flag: MagCal_init(100,1) clears state[0x48]
     * to 0 (r6=0 at lib offset 0xb0), but MagCal_run checks state[0x48]
     * != 0 at offset 0x3fa before invoking the sphere fitter.  Without
     * this, MagCal_run stores samples but never computes a calibration.
     * MotionFX_initialize() normally sets this flag via internal sub-init
     * routines that we bypass.  Set it explicitly here, after the reset.
     */
    *((volatile uint8_t *)(state_base + 0x48)) = 1;
}

/* ---- Public API ---- */

void MagCal_Init(void)
{
    /* Restore calibration from SD card on cold boot */
    MagCal_Load();

    /* Reset per-session flag so the diag event fires on each mode entry
     * (the log is not yet active during MagCal_Init, so we defer the
     * init log message to the first MagCal_SaveTask run). */
    s_first_task_run = false;

    /* Per-session consistency check and statistics */
    CheckReset();
    s_chk_fail_run = 0;
    s_sess_solutions = 0;
    s_sess_saves = 0;
    s_sess_demotions = 0;
    s_sess_windows = 0;
    s_sess_cv_last = 0.0f;
    s_sess_cv_worst = 0.0f;

    /* Register deferred-save task (safe to call multiple times) */
    UTIL_SEQ_RegTask(1<<CFG_TASK_FS_MAGCAL_SAVE_ID, UTIL_SEQ_RFU, MagCal_SaveTask);

    MagCal_StartAlgorithm();

    /*
     * If a valid calibration already exists (from RAM or just loaded from
     * disk), apply it to fusion immediately so hard iron correction is not
     * lost on mode re-entry (FS_Fusion_Init reloads from config, overwriting
     * any runtime value set last session).
     */
    if (s_quality >= MAG_CAL_QUALITY_OK)
    {
        ApplyToFusion();
    }
    /* NOTE: FS_Log_WriteEvent is intentionally NOT called here.
     * MagCal_Init() runs before FS_Log_Init() (logState is still
     * UNINITIALIZED at this point), so any WriteEvent call would be
     * silently dropped.  The init summary is instead logged on the
     * first MagCal_SaveTask run, which executes after the log is active.
     */
}

void MagCal_Reset(void)
{
    /* Clear all in-RAM calibration state */
    s_quality          = MAG_CAL_QUALITY_UNKNOWN;
    s_hi_gauss[0]      = 0.0f;
    s_hi_gauss[1]      = 0.0f;
    s_hi_gauss[2]      = 0.0f;
    s_last_quality     = MAG_CAL_QUALITY_UNKNOWN;
    s_last_raw_quality = MFX_MAGCALUNKNOWN;
    s_last_hi_bias[0]  = 0.0f;
    s_last_hi_bias[1]  = 0.0f;
    s_last_hi_bias[2]  = 0.0f;
    s_update_count     = 0;
    s_save_pending     = false;
    s_run_pending      = false;
    s_log_pending      = false;

    /* Remove persisted calibration from SD card */
    f_unlink(MAGCAL_BIN_PATH);
    s_saved_valid = false;
    CheckReset();
    s_chk_fail_run = 0;

    /* Zero the fusion hard iron immediately (s_hi_gauss is already 0) */
    ApplyToFusion();

    /* Restart the calibration algorithm from scratch */
    MagCal_StartAlgorithm();

    FS_Log_WriteEvent("MagCal reset: calibration cleared, restarting from scratch");
}

void MagCal_Update(int16_t x, int16_t y, int16_t z)
{
    /* Subsample to s_sample_period_ms regardless of mag ODR.
     * Without this gate, a high-ODR setting (e.g. 100 Hz) causes the
     * sphere buffer to fill in ~2 s — far too fast for adequate tumbling
     * coverage — so every sphere fit returns UNKNOWN.
     * s_sample_period_ms is set in MagCal_StartAlgorithm() based on the
     * configured ODR capped at MAGCAL_MAX_HZ (10 Hz = 100 ms). */
    uint32_t now = HAL_GetTick();
    if ((now - s_last_cal_tick) < s_sample_period_ms)
    {
        return;
    }
    s_last_cal_tick = now;

    /* Buffer latest sample for processing in task context.
     * MotionFX_MagCal_run must NOT be called from ISR — it uses
     * significant stack and FPU state, which corrupts the main fusion engine. */
    s_pend_x  = x;
    s_pend_y  = y;
    s_pend_z  = z;
    s_pend_ts = (int)now;
    s_run_pending = true;
    UTIL_SEQ_SetTask(1<<CFG_TASK_FS_MAGCAL_SAVE_ID, CFG_SCH_PRIO_1);
}

void MagCal_LogSummary(void)
{
    FS_Log_WriteEvent("MagCal summary: q=%s hi=[%ld,%ld,%ld]e-3g, %lu new solutions, %lu saves, %lu rejected as inconsistent",
        quality_names[s_quality],
        (long)(s_hi_gauss[0] * 1000.0f),
        (long)(s_hi_gauss[1] * 1000.0f),
        (long)(s_hi_gauss[2] * 1000.0f),
        (unsigned long)s_sess_solutions,
        (unsigned long)s_sess_saves,
        (unsigned long)s_sess_demotions);
    FS_Log_WriteEvent("MagCal |B| spread over %lu checked 30 s windows: last %lu.%lu%%, worst %lu.%lu%% (limit %lu%%)",
        (unsigned long)s_sess_windows,
        (unsigned long)(s_sess_cv_last * 100.0f), (unsigned long)(s_sess_cv_last * 1000.0f) % 10U,
        (unsigned long)(s_sess_cv_worst * 100.0f), (unsigned long)(s_sess_cv_worst * 1000.0f) % 10U,
        (unsigned long)(MAGCAL_CHECK_MAX_CV * 100.0f + 0.5f));
}

MagCal_Quality_t MagCal_GetQuality(void)
{
    return s_quality;
}

bool MagCal_GetHardIron(float hi_gauss[3])
{
    if (s_quality == MAG_CAL_QUALITY_UNKNOWN)
    {
        return false;
    }

    hi_gauss[0] = s_hi_gauss[0];
    hi_gauss[1] = s_hi_gauss[1];
    hi_gauss[2] = s_hi_gauss[2];

    return true;
}
