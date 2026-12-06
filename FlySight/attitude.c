/***************************************************************************
**                                                                        **
**  FlySight 2 firmware                                                   **
**  Copyright 2026 Bionic Avionics Inc.                                   **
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

/*
 * On-device attitude estimation (Docs/DEV-ROADMAP.md, sections 4.2 and 5.1).
 *
 * The IMU DMA-complete ISR only queues {time, gyro, accel}; the filter runs
 * in a sequencer task, one propagation per IMU sample with dt from the
 * sample timestamps. GNSS velocity is applied at its true epoch (PVT epoch
 * mapped to sensor time through the labelled PPS edges, minus the configured
 * latency) using the predicted velocity at that epoch from a short history.
 *
 * Modes:
 *  LEVEL  Averages the first samples to level the attitude (heading 0).
 *  AHRS   Gravity tilt updates; velocity is free-running and decoupled.
 *         While GNSS is available, heading is aligned by comparing 1 s
 *         velocity changes from GNSS and from the IMU (no magnetometer).
 *  AIDED  GNSS velocity updates (heading absolute). Falls back to AHRS if
 *         GNSS stops, and re-aligns after repeated rejections.
 *
 * Each output is the state at a real IMU sample, stamped with that
 * sample's time, at the configured rate (Att_Rate).
 */

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "main.h"
#include "app_common.h"
#include "attitude.h"
#include "config.h"
#include "eskf.h"
#include "log.h"
#include "sensor_odr.h"
#include "sensor_time.h"
#include "stm32_seq.h"

#define DEG2RAD              0.017453292519943295f
#define RAD2DEG              57.29577951308232f

#define IMU_QUEUE_LEN        64
#define GNSS_QUEUE_LEN       4
#define HIST_LEN             160      // Velocity history, ~1.6 s at 100 Hz
#define HIST_INTERVAL_US     10000
#define GNSS_HIST_LEN        48       // ~2.4 s at 20 Hz

#define MAX_IMU_HZ           416      // Higher ODRs are subsampled
#define MAX_BATCH            16       // IMU samples per task run

#define LEVEL_SAMPLES        50
#define MAX_IMU_GAP_US       250000

#define GRAVITY_INTERVAL_US  100000
/* Gravity (tilt) updates trust the accelerometer less the more the device
 * accelerates or rotates, instead of switching off: per-axis sigma^2 =
 * SIGMA^2 + (SIGMA_FORCE * ||f| - g|)^2 + (SIGMA_RATE * |w|)^2. Hard limits
 * only for near free fall / impacts and very fast rotation. */
#ifndef GRAVITY_SIGMA
#define GRAVITY_SIGMA        0.5f     // m/s^2, at rest
#endif
#ifndef GRAVITY_SIGMA_FORCE
#define GRAVITY_SIGMA_FORCE  2.0f     // per m/s^2 of ||f| - g|
#endif
#ifndef GRAVITY_SIGMA_RATE
#define GRAVITY_SIGMA_RATE   1.0f     // m/s^2 per rad/s
#endif
#ifndef GRAVITY_NIS_GATE
#define GRAVITY_NIS_GATE     16.0f    // chi-square, 3 dof, ~0.1%
#endif
#define GRAVITY_FORCE_MAX    (0.5f * ESKF_GRAVITY)
#define GRAVITY_RATE_MAX     (500.0f * DEG2RAD)
#ifndef GRAVITY_GNSS_ACCEL
#define GRAVITY_GNSS_ACCEL   3.0f     // m/s^2; sustained GNSS acceleration above this blocks gravity updates
#endif
#ifndef GRAVITY_SIGMA_GNSS
#define GRAVITY_SIGMA_GNSS   1.0f     // per m/s^2 of GNSS acceleration
#endif
#define GNSS_ACCEL_SPAN_US   250000   // Velocity difference span for GNSS acceleration
#define GNSS_ACCEL_VALID_US  1000000  // GNSS acceleration older than this is ignored

#define ALIGN_WINDOW_US      1000000
#define ALIGN_WINDOW_TOL_US  100000
#define ALIGN_MIN_DV         1.5f     // m/s horizontal over the window
#define ALIGN_MIN_WINDOWS    20
#define ALIGN_MIN_CONSIST    0.95f
#define ALIGN_HEADING_SIGMA  (10.0f * DEG2RAD)

#define GNSS_MIN_SV          4
#define GNSS_MAX_SACC        5.0f     // m/s
#define GNSS_SIGMA_FLOOR     0.05f    // m/s
#define GNSS_NIS_GATE        1e4f     // gross outliers only (see update.ts)
#define GNSS_TIMEOUT_US      10000000
#define GNSS_MAX_REJECTS     20

#define HEALTH_INTERVAL_US   1000000
#define COV_INTERVAL_S       0.02f    // Covariance propagation window

typedef struct { uint64_t time; int32_t w[3]; int32_t a[3]; } ImuSample_t;
typedef struct { uint64_t epoch; float v[3]; float sigma; } GnssMeas_t;
typedef struct { uint64_t time; float v[3]; } Hist_t;

typedef enum { MODE_LEVEL = 0, MODE_AHRS, MODE_AIDED } Mode_t;

static volatile bool running = false;

// Queues: single producer, single consumer
static ImuSample_t imuQueue[IMU_QUEUE_LEN];
static volatile uint32_t imuWr, imuRd;
static uint32_t decim, decimCount;
static GnssMeas_t gnssQueue[GNSS_QUEUE_LEN];
static volatile uint32_t gnssWr, gnssRd;

static FS_ESKF_State_t st;
static FS_ESKF_CovWindow_t covWin;
static FS_ESKF_Noise_t noise;
static Mode_t mode;
static bool aligned;

static uint64_t lastTime;
static float lastG[3], lastF[3];

static uint32_t levelCount;
static float levelSum[3];

static uint64_t nextGravity, nextHist, nextHealth, nextOut, outPeriod;
static uint64_t lastAccepted;
static uint32_t rejects;

static Hist_t hist[HIST_LEN];
static uint32_t histCount, histHead;     // head = next write slot
static Hist_t gHist[GNSS_HIST_LEN];
static uint32_t gHistCount, gHistHead;

static float alignRe, alignIm, alignW;
static uint32_t alignN;

static float gnssAccel;          // Latest GNSS acceleration magnitude (m/s^2)
static uint64_t gnssAccelTime;   // Epoch it refers to

static uint32_t imuOverflow, gnssOverflow, samples, outputs;
static uint32_t gnssAccepted, gnssRejected, gnssStale, resets, alignments;
static uint32_t gravityAccepted, gravityRejected;
static uint32_t maxTaskUs;
static uint64_t busyUs, firstTime;
static float nisSum;

/* ------------------------------------------------------------------------ */

static float norm3(const float v[3])
{
	return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void clearAlignment(void)
{
	alignRe = alignIm = alignW = 0.0f;
	alignN = 0;
	gHistCount = 0;
	gHistHead = 0;
}

static void reset(const char *reason)
{
	mode = MODE_LEVEL;
	aligned = false;
	levelCount = 0;
	levelSum[0] = levelSum[1] = levelSum[2] = 0.0f;
	histCount = histHead = 0;
	clearAlignment();
	if (reason)
	{
		++resets;
		FS_Log_WriteEvent("ESKF: reset (%s)", reason);
	}
}

/* Removes position/velocity correlations: in AHRS mode they are unobserved,
 * and decoupling keeps gravity updates from touching them. */
static void decoupleVelocity(float sigmaP, float sigmaV)
{
	for (int i = 0; i < 6; i++)
	{
		for (int j = 0; j < ESKF_N; j++)
		{
			st.P[i * ESKF_N + j] = 0.0f;
			st.P[j * ESKF_N + i] = 0.0f;
		}
		st.P[i * ESKF_N + i] = (i < 3) ? sigmaP * sigmaP : sigmaV * sigmaV;
	}
}

/* Brings the covariance up to the current sample (needed before updates). */
static bool flushCovariance(void)
{
	if (!FS_ESKF_PropagateCovariance(&st, &covWin, &noise))
	{
		reset("covariance not finite");
		return false;
	}
	if (mode == MODE_AHRS) decoupleVelocity(1.0f, 1.0f);
	return true;
}

static void histPush(uint64_t time, const float v[3])
{
	Hist_t *h = &hist[histHead];
	h->time = time;
	memcpy(h->v, v, sizeof(h->v));
	histHead = (histHead + 1) % HIST_LEN;
	if (histCount < HIST_LEN) ++histCount;
}

static const Hist_t *histGet(uint32_t age)   // 0 = newest
{
	return &hist[(histHead + HIST_LEN - 1 - age) % HIST_LEN];
}

/* Predicted velocity at time t from the history; false if t is too old. */
static bool histAt(uint64_t t, float v[3])
{
	if (histCount == 0) return false;

	const Hist_t *newest = histGet(0);
	if (t >= newest->time)
	{
		if (t - newest->time > 2 * HIST_INTERVAL_US) memcpy(v, st.v, sizeof(st.v));
		else memcpy(v, newest->v, sizeof(newest->v));
		return true;
	}
	for (uint32_t k = 1; k < histCount; k++)
	{
		const Hist_t *a = histGet(k), *b = histGet(k - 1);
		if (a->time <= t)
		{
			const float w = (float) (t - a->time) / (float) (b->time - a->time);
			for (int i = 0; i < 3; i++) v[i] = a->v[i] + w * (b->v[i] - a->v[i]);
			return true;
		}
	}
	return false;
}

static void histShift(const float dv[3])
{
	for (uint32_t k = 0; k < histCount; k++)
		for (int i = 0; i < 3; i++) hist[k].v[i] += dv[i];
}

/* ------------------------------------------------------------------------ */

static void startAhrs(void)
{
	float f[3], fn;
	static const float sig[ESKF_N] = {
		1.0f, 1.0f, 1.0f,                                   // p (m)
		1.0f, 1.0f, 1.0f,                                   // v (m/s)
		5.0f * DEG2RAD, 5.0f * DEG2RAD, 1.0f * DEG2RAD,     // attitude (heading is relative)
		0.5f * DEG2RAD, 0.5f * DEG2RAD, 0.5f * DEG2RAD,     // gyro bias
		0.3f, 0.3f, 0.3f };                                 // accel bias (~30 mg)

	for (int i = 0; i < 3; i++) f[i] = levelSum[i] / (float) levelCount;
	fn = norm3(f);

	memset(&st, 0, sizeof(st));
	if (!FS_ESKF_LevelAttitude(f, 0.0f, st.q))
	{
		reset("leveling failed");
		return;
	}
	for (int i = 0; i < ESKF_N; i++) st.P[i * ESKF_N + i] = sig[i] * sig[i];
	FS_ESKF_CovWindowReset(&st, &covWin);

	mode = MODE_AHRS;
	aligned = false;
	clearAlignment();
	histCount = histHead = 0;
	nextGravity = lastTime;
	nextHist = lastTime;
	nextHealth = lastTime + HEALTH_INTERVAL_US;
	nextOut = lastTime;

	FS_Log_WriteEvent("ESKF: levelled, |f| = %lu mg (AHRS, relative heading)",
			(uint32_t) (fn / ESKF_GRAVITY * 1000.0f));
}

static void enterAided(const GnssMeas_t *m)
{
	float R[9], u[3];
	const float h2 = ALIGN_HEADING_SIGMA * ALIGN_HEADING_SIGMA;

	memcpy(st.v, m->v, sizeof(st.v));
	memset(st.p, 0, sizeof(st.p));
	decoupleVelocity(1.0f, m->sigma);

	/* Heading uncertainty about navigation Up, expressed in body axes */
	FS_ESKF_QuatToMatrix(st.q, R);
	u[0] = R[6]; u[1] = R[7]; u[2] = R[8];
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			st.P[(ESKF_IDX_TH + i) * ESKF_N + ESKF_IDX_TH + j] += h2 * u[i] * u[j];

	/* Velocity jumped; older history no longer matches the state */
	histCount = histHead = 0;
	histPush(lastTime, st.v);
	nextHist = lastTime + HIST_INTERVAL_US;

	lastAccepted = lastTime;
	rejects = 0;
	mode = MODE_AIDED;
}

static void alignHeading(const GnssMeas_t *m)
{
	const Hist_t *g0 = NULL;
	float vi0[3], vi1[3], dG[2], dI[2], nG, nI;

	/* GNSS velocity about one window earlier */
	for (uint32_t k = 0; k < gHistCount; k++)
	{
		const Hist_t *h = &gHist[(gHistHead + GNSS_HIST_LEN - 1 - k) % GNSS_HIST_LEN];
		const int64_t d = (int64_t) (m->epoch - h->time) - ALIGN_WINDOW_US;
		if ((d >= -ALIGN_WINDOW_TOL_US) && (d <= ALIGN_WINDOW_TOL_US))
		{
			g0 = h;
			break;
		}
	}
	if (!g0 || !histAt(g0->time, vi0) || !histAt(m->epoch, vi1)) return;

	dG[0] = m->v[0] - g0->v[0];  dG[1] = m->v[1] - g0->v[1];
	dI[0] = vi1[0] - vi0[0];     dI[1] = vi1[1] - vi0[1];
	nG = sqrtf(dG[0] * dG[0] + dG[1] * dG[1]);
	nI = sqrtf(dI[0] * dI[0] + dI[1] * dI[1]);
	if ((nG < ALIGN_MIN_DV) || (nI < 0.5f * ALIGN_MIN_DV)) return;

	/* dG ~ Rz(psi) dI: accumulate dG * conj(dI) as complex numbers (N + iW) */
	alignRe += dG[0] * dI[0] + dG[1] * dI[1];
	alignIm += dG[1] * dI[0] - dG[0] * dI[1];
	alignW  += nG * nI;
	++alignN;

	if (alignN < ALIGN_MIN_WINDOWS) return;

	const float consist = sqrtf(alignRe * alignRe + alignIm * alignIm) / alignW;
	if (consist >= ALIGN_MIN_CONSIST)
	{
		const float psi = atan2f(alignIm, alignRe);
		FS_ESKF_RotateYaw(&st, psi);
		FS_ESKF_CovWindowReset(&st, &covWin);
		aligned = true;
		++alignments;
		FS_Log_WriteEvent("ESKF: heading aligned, rotated %ld deg (%lu windows, consistency %lu%%)",
				(int32_t) lroundf(psi * RAD2DEG), alignN, (uint32_t) (consist * 100.0f));
		enterAided(m);
	}
	else if (alignN >= 4 * ALIGN_MIN_WINDOWS)
	{
		// Inconsistent evidence (e.g. tilt error during manoeuvres): start over
		alignRe = alignIm = alignW = 0.0f;
		alignN = 0;
	}
}

static void velocityUpdate(const GnssMeas_t *m)
{
	float vRef[3], vBefore[3], dv[3], R[9] = { 0 };
	float nis;

	if (!histAt(m->epoch, vRef))
	{
		++gnssStale;
		return;
	}

	R[0] = R[4] = R[8] = m->sigma * m->sigma;
	memcpy(vBefore, st.v, sizeof(vBefore));

	if (FS_ESKF_UpdateVelocity(&st, m->v, vRef, R, GNSS_NIS_GATE, &nis))
	{
		/* Keep the history consistent with the corrected velocity, so the
		 * next delayed epoch does not see this correction again */
		for (int i = 0; i < 3; i++) dv[i] = st.v[i] - vBefore[i];
		histShift(dv);
		++gnssAccepted;
		nisSum += nis;
		lastAccepted = lastTime;
		rejects = 0;
	}
	else
	{
		++gnssRejected;
		if (++rejects >= GNSS_MAX_REJECTS)
		{
			FS_Log_WriteEvent("ESKF: %lu consecutive GNSS rejections, re-aligning heading", rejects);
			mode = MODE_AHRS;
			aligned = false;
			clearAlignment();
		}
	}
}

static void handleGnss(const GnssMeas_t *m)
{
	if (mode == MODE_LEVEL) return;
	if (!flushCovariance()) return;

	if (mode == MODE_AHRS)
	{
		if (aligned)
		{
			FS_Log_WriteEvent("ESKF: GNSS aiding resumed");
			enterAided(m);
		}
		else
		{
			alignHeading(m);
		}
	}
	else
	{
		velocityUpdate(m);
	}

	/* GNSS history for alignment windows */
	Hist_t *h = &gHist[gHistHead];
	h->time = m->epoch;
	memcpy(h->v, m->v, sizeof(h->v));
	gHistHead = (gHistHead + 1) % GNSS_HIST_LEN;
	if (gHistCount < GNSS_HIST_LEN) ++gHistCount;

	/* GNSS acceleration magnitude, to keep accelerations out of the
	 * gravity (tilt) updates; heading-independent */
	for (uint32_t k = 1; k < gHistCount; k++)
	{
		const Hist_t *o = &gHist[(gHistHead + GNSS_HIST_LEN - 1 - k) % GNSS_HIST_LEN];
		const uint64_t span = m->epoch - o->time;
		if (span >= GNSS_ACCEL_SPAN_US)
		{
			float dv[3];
			for (int i = 0; i < 3; i++) dv[i] = m->v[i] - o->v[i];
			gnssAccel = norm3(dv) / ((float) span * 1e-6f);
			gnssAccelTime = m->epoch;
			break;
		}
	}
}

static void output(uint64_t time)
{
	FS_Attitude_Data_t att;
	att.time = time;
	for (int i = 0; i < 4; i++) att.q[i] = (int32_t) lroundf(st.q[i] * 100000.0f);
	FS_Attitude_DataReady_Callback(&att);
	++outputs;
}

static void handleImu(const ImuSample_t *s)
{
	float g[3], f[3];

	for (int i = 0; i < 3; i++)
	{
		g[i] = (float) s->w[i] * (0.001f * DEG2RAD);
		f[i] = (float) s->a[i] * (0.00001f * ESKF_GRAVITY);
	}

	if (mode != MODE_LEVEL)
	{
		if ((s->time <= lastTime) || (s->time - lastTime > MAX_IMU_GAP_US))
		{
			reset("IMU sample gap");
		}
		else if (!FS_ESKF_PropagateNominal(&st, lastG, lastF, g, f, (float) (s->time - lastTime) * 1e-6f, &covWin))
		{
			reset("propagation not finite");
		}
	}

	lastTime = s->time;
	memcpy(lastG, g, sizeof(g));
	memcpy(lastF, f, sizeof(f));
	++samples;

	if (mode == MODE_LEVEL)
	{
		for (int i = 0; i < 3; i++) levelSum[i] += f[i];
		if (++levelCount >= LEVEL_SAMPLES) startAhrs();
		return;
	}

	if ((covWin.dt >= COV_INTERVAL_S) && !flushCovariance()) return;

	if (mode == MODE_AHRS)
	{
		if (s->time >= nextGravity)
		{
			const float ga = (s->time - gnssAccelTime < GNSS_ACCEL_VALID_US) ? gnssAccel : 0.0f;
			const bool gnssAccelerating = ga > GRAVITY_GNSS_ACCEL;
			nextGravity = s->time + GRAVITY_INTERVAL_US;
			const float df = fabsf(norm3(f) - ESKF_GRAVITY);
			const float w = norm3(g);
			if (!gnssAccelerating && (df < GRAVITY_FORCE_MAX) && (w < GRAVITY_RATE_MAX))
			{
				const float sf = GRAVITY_SIGMA_FORCE * df;
				const float sw = GRAVITY_SIGMA_RATE * w;
				const float sg = GRAVITY_SIGMA_GNSS * ga;
				if (!flushCovariance()) return;
				if (FS_ESKF_UpdateGravity(&st, f,
						sqrtf(GRAVITY_SIGMA * GRAVITY_SIGMA + sf * sf + sw * sw + sg * sg),
						GRAVITY_NIS_GATE, NULL))
				{
					++gravityAccepted;
				}
				else
				{
					++gravityRejected;
				}
			}
		}
	}
	else if (s->time - lastAccepted > GNSS_TIMEOUT_US)
	{
		FS_Log_WriteEvent("ESKF: no GNSS update for %lu s, AHRS", (uint32_t) (GNSS_TIMEOUT_US / 1000000));
		mode = MODE_AHRS;
	}

	if (s->time >= nextHist)
	{
		histPush(s->time, st.v);
		nextHist = s->time + HIST_INTERVAL_US;
	}

	if (s->time >= nextHealth)
	{
		nextHealth = s->time + HEALTH_INTERVAL_US;
		if (!FS_ESKF_CovarianceHealthy(&st))
		{
			reset("covariance not positive definite");
			return;
		}
	}

	if (s->time >= nextOut)
	{
		output(s->time);
		nextOut += outPeriod;
		if (nextOut <= s->time) nextOut = s->time + outPeriod;
	}
}

static void FS_Attitude_Task(void)
{
	const uint64_t t0 = FS_SensorTime_GetTicks();
	uint32_t n = 0;

	while (gnssRd != gnssWr)
	{
		handleGnss(&gnssQueue[gnssRd % GNSS_QUEUE_LEN]);
		++gnssRd;
	}

	while ((imuRd != imuWr) && (n < MAX_BATCH))
	{
		const ImuSample_t s = imuQueue[imuRd % IMU_QUEUE_LEN];
		++imuRd;
		handleImu(&s);
		++n;
	}

	if (imuRd != imuWr)
	{
		UTIL_SEQ_SetTask(1<<CFG_TASK_FS_ATTITUDE_ID, CFG_SCH_PRIO_1);
	}

	const uint32_t taskUs = (uint32_t) (FS_SensorTime_GetTicks() - t0);
	maxTaskUs = MAX(maxTaskUs, taskUs);
	busyUs += taskUs;
}

/* ------------------------------------------------------------------------ */

void FS_Attitude_PushImu(const FS_IMU_Data_t *imu)
{
	uint32_t wr;
	ImuSample_t *s;

	if (!running) return;
	if (++decimCount < decim) return;
	decimCount = 0;

	wr = imuWr;
	if (wr - imuRd >= IMU_QUEUE_LEN)
	{
		++imuOverflow;
		return;
	}

	s = &imuQueue[wr % IMU_QUEUE_LEN];
	s->time = imu->time;
	s->w[0] = imu->wx; s->w[1] = imu->wy; s->w[2] = imu->wz;
	s->a[0] = imu->ax; s->a[1] = imu->ay; s->a[2] = imu->az;
	imuWr = wr + 1;

	UTIL_SEQ_SetTask(1<<CFG_TASK_FS_ATTITUDE_ID, CFG_SCH_PRIO_1);
}

void FS_Attitude_PushGnss(const FS_GNSS_Data_t *gnss)
{
	uint64_t epoch;
	uint32_t wr;
	GnssMeas_t *m;
	const float sAcc = (float) gnss->sAcc * 0.001f;

	if (!running) return;
	if ((gnss->gpsFix != 3) || (gnss->numSV < GNSS_MIN_SV)) return;
	if (!(sAcc > 0.0f) || (sAcc > GNSS_MAX_SACC)) return;
	if (!FS_GNSS_GetPvtEpochTicks(&epoch)) return;

	wr = gnssWr;
	if (wr - gnssRd >= GNSS_QUEUE_LEN)
	{
		++gnssOverflow;
		return;
	}

	m = &gnssQueue[wr % GNSS_QUEUE_LEN];
	m->epoch = epoch - (uint64_t) FS_Config_Get()->fusion_gnss_lag * 1000;
	m->v[0] = (float) gnss->velN * 0.001f;     // NED -> NWU
	m->v[1] = (float) -gnss->velE * 0.001f;
	m->v[2] = (float) -gnss->velD * 0.001f;
	m->sigma = (sAcc > GNSS_SIGMA_FLOOR) ? sAcc : GNSS_SIGMA_FLOOR;
	gnssWr = wr + 1;

	UTIL_SEQ_SetTask(1<<CFG_TASK_FS_ATTITUDE_ID, CFG_SCH_PRIO_1);
}

void FS_Attitude_Start(void)
{
	const FS_Config_Data_t *cfg = FS_Config_Get();
	uint32_t odr;

	running = false;

	if (!cfg->enable_fusion || !cfg->enable_imu) return;

	odr = (cfg->accel_odr < ACCEL_ODR_TABLE_SIZE) ? accel_odr_table[cfg->accel_odr] : 0;
	if (odr == 0)
	{
		FS_Log_WriteEvent("ESKF: not started (accelerometer powered down)");
		return;
	}
	if (cfg->gyro_odr != cfg->accel_odr)
	{
		FS_Log_WriteEvent("ESKF: warning, Accel_ODR and Gyro_ODR differ");
	}

	decim = (odr + MAX_IMU_HZ - 1) / MAX_IMU_HZ;
	decimCount = 0;
	outPeriod = 1000000u / cfg->att_rate;

	/* Defaults from sensor_fusion_viewer (filter.ts DEFAULT_FILTER_CONFIG) */
	noise.accelNoise = 2e-3f;
	noise.gyroNoise = 2e-4f;
	noise.gyroBiasWalk = 2e-5f;
	noise.accelBiasWalk = 2e-4f;

	imuWr = imuRd = 0;
	gnssWr = gnssRd = 0;
	imuOverflow = gnssOverflow = samples = outputs = 0;
	gnssAccepted = gnssRejected = gnssStale = resets = alignments = 0;
	gravityAccepted = gravityRejected = 0;
	maxTaskUs = 0;
	busyUs = 0;
	firstTime = FS_SensorTime_GetTicks();
	lastTime = 0;
	gnssAccel = 0.0f;
	gnssAccelTime = 0;
	nisSum = 0.0f;
	reset(NULL);

	UTIL_SEQ_RegTask(1<<CFG_TASK_FS_ATTITUDE_ID, UTIL_SEQ_RFU, FS_Attitude_Task);
	running = true;

	FS_Log_WriteEvent("ESKF: started, IMU %lu Hz (using 1 in %lu), output %u Hz, GNSS lag %d ms",
			odr, decim, cfg->att_rate, cfg->fusion_gnss_lag);
}

void FS_Attitude_Stop(void)
{
	if (!running) return;
	running = false;

	FS_Log_WriteEvent("----------");
	FS_Log_WriteEvent("ESKF: %lu IMU samples, %lu outputs, %lu resets, %lu heading alignments",
			samples, outputs, resets, alignments);
	FS_Log_WriteEvent("ESKF: GNSS %lu accepted, %lu rejected, %lu stale, mean NIS x100 %lu",
			gnssAccepted, gnssRejected, gnssStale,
			(uint32_t) (gnssAccepted ? (nisSum / (float) gnssAccepted * 100.0f) : 0.0f));
	FS_Log_WriteEvent("ESKF: gravity updates %lu accepted, %lu rejected", gravityAccepted, gravityRejected);
	FS_Log_WriteEvent("ESKF: queue overflows IMU %lu, GNSS %lu", imuOverflow, gnssOverflow);
	FS_Log_WriteEvent("ESKF: %lu us maximum task time, CPU %lu.%lu%%", maxTaskUs,
			(uint32_t) (busyUs * 100 / MAX(FS_SensorTime_GetTicks() - firstTime, 1)),
			(uint32_t) (busyUs * 1000 / MAX(FS_SensorTime_GetTicks() - firstTime, 1) % 10));
}

__weak void FS_Attitude_DataReady_Callback(const FS_Attitude_Data_t *att)
{
	(void) att;
}
