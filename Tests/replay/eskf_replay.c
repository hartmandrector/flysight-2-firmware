// tests/replay/eskf_replay.c
//
// Replays a recorded SENSOR.CSV + TRACK.CSV through the real attitude manager
// (FlySight/attitude.c) and ESKF (FlySight/eskf.c) on the host, with the HAL,
// sequencer, log and config stubbed. GNSS fixes are delivered a fixed delay
// after their epoch, as on the device. If the recording has firmware
// (MotionFX) quaternions in $IMU, the attitude is compared against them.
//
// Usage: eskf_replay SENSOR.CSV TRACK.CSV [gnss_lag_ms] [out.csv]

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "attitude.h"
#include "config.h"
#include "eskf.h"
#include "gnss.h"
#include "sensor_odr.h"

#define GNSS_DELIVERY_DELAY_US 80000
#define RAD2DEG 57.29577951308232

/* ------------------------------------------------------------------------
 * Stubs
 * ------------------------------------------------------------------------ */

static uint64_t g_now;
static uint64_t g_epoch;
static int g_epochValid;
static void (*g_task)(void);
static FS_Config_Data_t g_cfg;
static int g_aligned;

uint64_t FS_SensorTime_GetTicks(void) { return g_now; }
void UTIL_SEQ_SetTask(uint32_t id, uint32_t prio) { (void) id; (void) prio; }
void UTIL_SEQ_RegTask(uint32_t id, uint32_t flags, void (*task)(void)) { (void) id; (void) flags; g_task = task; }
const FS_Config_Data_t *FS_Config_Get(void) { return &g_cfg; }
bool FS_GNSS_GetPvtEpochTicks(uint64_t *ticks) { *ticks = g_epoch; return g_epochValid; }

void FS_Log_WriteEvent(const char *format, ...)
{
	va_list ap;
	if (!strncmp(format, "ESKF: heading aligned", 21)) g_aligned = 1;
	if (strstr(format, "re-aligning") || !strncmp(format, "ESKF: reset", 11)) g_aligned = 0;
	printf("  [%9.3f] ", (double) g_now * 1e-6);
	va_start(ap, format);
	vprintf(format, ap);
	va_end(ap);
	printf("\n");
}

/* ------------------------------------------------------------------------
 * Recording
 * ------------------------------------------------------------------------ */

typedef struct { double t; double w[3], a[3]; double q[4]; int hasQ; } Imu_t;
typedef struct { double epoch; double v[3]; double sAcc; int numSV; } Fix_t;
typedef struct { double t, g; } TimeLine_t;

static Imu_t *imu; static size_t nImu, capImu;
static Fix_t *fix; static size_t nFix, capFix;
static TimeLine_t *tl; static size_t nTime, capTime;

#define PUSH(arr, n, cap, val) do { if (n == cap) { cap = cap ? cap * 2 : 1024; arr = realloc(arr, cap * sizeof(*arr)); } arr[n++] = val; } while (0)

static int cmpd(const void *a, const void *b) { double x = *(const double *) a, y = *(const double *) b; return (x > y) - (x < y); }

static long days_from_civil(int y, unsigned m, unsigned d)
{
	y -= m <= 2;
	const long era = (y >= 0 ? y : y - 399) / 400;
	const unsigned yoe = (unsigned) (y - era * 400);
	const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return era * 146097 + (long) doe - 719468;
}

/* ISO UTC time -> seconds since 1980-01-06 (UTC based, as $TIME tow) */
static double isoToGps(const char *s)
{
	int Y, M, D, h, m; double sec;
	if (sscanf(s, "%d-%d-%dT%d:%d:%lfZ", &Y, &M, &D, &h, &m, &sec) != 6) return NAN;
	return (double) (days_from_civil(Y, M, D) - days_from_civil(1980, 1, 6)) * 86400.0 + h * 3600.0 + m * 60.0 + sec;
}

static int readSensor(const char *path, double *gyroScale)
{
	char line[512];
	FILE *f = fopen(path, "r");
	int fixed = 0;
	if (!f) return 0;
	while (fgets(line, sizeof(line), f))
	{
		if (!strncmp(line, "$VAR,GYRO_SCALE_FIX,1", 21)) fixed = 1;
		else if (!strncmp(line, "$IMU,", 5))
		{
			Imu_t r = { 0 };
			int n = sscanf(line + 5, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%*f,%lf,%lf,%lf,%lf",
					&r.t, &r.w[0], &r.w[1], &r.w[2], &r.a[0], &r.a[1], &r.a[2], &r.q[0], &r.q[1], &r.q[2], &r.q[3]);
			if (n < 7) continue;
			r.hasQ = (n == 11) && (fabs(r.q[0]) + fabs(r.q[1]) + fabs(r.q[2]) + fabs(r.q[3]) > 0.5);
			PUSH(imu, nImu, capImu, r);
		}
		else if (!strncmp(line, "$TIME,", 6))
		{
			double t, tow; int week;
			if (sscanf(line + 6, "%lf,%lf,%d", &t, &tow, &week) == 3)
			{
				TimeLine_t x = { t, week * 604800.0 + tow };
				PUSH(tl, nTime, capTime, x);
			}
		}
	}
	fclose(f);
	*gyroScale = fixed ? 1.0 : 1.1469;
	return 1;
}

/* Robust sensor-time -> GPS-seconds fit from $TIME (labels may be off by whole seconds) */
static int fitTime(double *a, double *b)
{
	double *off = malloc(nTime * sizeof(double)), med, sx = 0, sy = 0, sxx = 0, sxy = 0;
	size_t n = 0;
	if (nTime < 3) return 0;
	for (size_t i = 0; i < nTime; i++) off[i] = tl[i].g - tl[i].t;
	qsort(off, nTime, sizeof(double), cmpd);
	med = off[nTime / 2];
	for (size_t i = 0; i < nTime; i++)
	{
		if (fabs(tl[i].g - tl[i].t - med) > 0.3) continue;
		const double x = tl[i].t - tl[0].t, y = tl[i].g - tl[i].t - med;
		sx += x; sy += y; sxx += x * x; sxy += x * y; n++;
	}
	free(off);
	const double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
	const double icpt = (sy - slope * sx) / n;
	/* g = t + med + icpt + slope (t - t0) */
	*b = 1.0 + slope;
	*a = med + icpt - slope * tl[0].t;
	printf("time fit: %zu/%zu $TIME lines, drift %+.2f ppm\n", n, nTime, slope * 1e6);
	return n >= 3;
}

static int readTrack(const char *path, double a, double b)
{
	char line[512];
	FILE *f = fopen(path, "r");
	if (!f) return 0;
	while (fgets(line, sizeof(line), f))
	{
		if (strncmp(line, "$GNSS,", 6)) continue;
		char iso[40]; double lat, lon, h, vn, ve, vd, hAcc, vAcc, sAcc; int nsv;
		if (sscanf(line + 6, "%39[^,],%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%d",
				iso, &lat, &lon, &h, &vn, &ve, &vd, &hAcc, &vAcc, &sAcc, &nsv) != 11) continue;
		const double g = isoToGps(iso);
		if (isnan(g)) continue;
		Fix_t x = { (g - a) / b, { vn, ve, vd }, sAcc, nsv };
		PUSH(fix, nFix, capFix, x);
	}
	fclose(f);
	return 1;
}

/* ------------------------------------------------------------------------
 * Comparison with firmware (MotionFX, body -> ENU) quaternions
 * ------------------------------------------------------------------------ */

static FILE *g_out;
static size_t g_imuIdx, g_fixIdx;
static double sumTilt, maxTilt, *headDiff; static size_t nCmp, capHead, nHead;

/* Course consistency while flying: azimuth of each body axis minus GNSS
 * course, accumulated as unit vectors ([0] = ESKF, [1] = firmware). */
#define COURSE_MIN_SPEED 20.0
static double crsC[2][3], crsS[2][3], crsW[2][3];
static size_t nCourse;

static void courseAccumulate(int which, const double R[9], double course)
{
	for (int k = 0; k < 3; k++)
	{
		const double n = R[k], w = R[3 + k];          // NWU components of body axis k
		const double hz = hypot(n, w);
		if (hz < 0.3) continue;
		const double d = atan2(w, n) - course;
		crsC[which][k] += hz * cos(d);
		crsS[which][k] += hz * sin(d);
		crsW[which][k] += hz;
	}
}

static void qmul(const double a[4], const double b[4], double o[4])
{
	o[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	o[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	o[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
	o[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static void qmat(const double q[4], double R[9])
{
	const double w = q[0], x = q[1], y = q[2], z = q[3];
	R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z);     R[2] = 2 * (x * z + w * y);
	R[3] = 2 * (x * y + w * z);     R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x);
	R[6] = 2 * (x * z - w * y);     R[7] = 2 * (y * z + w * x);     R[8] = 1 - 2 * (x * x + y * y);
}

/* Firmware-independent tilt check: over each window the mean specific force
 * rotated to nav should point Up, as long as accelerations average out
 * (handheld, steady flight; not sustained turns). */
#define GTILT_WINDOW_S 2.0
static double g_q[4]; static int g_hasQ;
static double gtSum[3]; static size_t gtN; static double gtStart;
static double *gTilt; static size_t nGTilt, capGTilt;

static void gravityTiltAccumulate(const Imu_t *r)
{
	if (!g_hasQ) return;
	if (gtN && r->t - gtStart >= GTILT_WINDOW_S)
	{
		const double n = sqrt(gtSum[0] * gtSum[0] + gtSum[1] * gtSum[1] + gtSum[2] * gtSum[2]);
		const double d = n > 0 ? gtSum[2] / n : 1;
		PUSH(gTilt, nGTilt, capGTilt, acos(d > 1 ? 1 : d < -1 ? -1 : d) * RAD2DEG);
		gtSum[0] = gtSum[1] = gtSum[2] = 0; gtN = 0;
	}
	if (!gtN) gtStart = r->t;
	double R[9];
	qmat(g_q, R);
	for (int i = 0; i < 3; i++) gtSum[i] += R[3 * i] * r->a[0] + R[3 * i + 1] * r->a[1] + R[3 * i + 2] * r->a[2];
	gtN++;
}

void FS_Attitude_DataReady_Callback(const FS_Attitude_Data_t *att)
{
	const double t = (double) att->time * 1e-6;
	const double qe[4] = { att->q[0] * 1e-5, att->q[1] * 1e-5, att->q[2] * 1e-5, att->q[3] * 1e-5 };

	memcpy(g_q, qe, sizeof(g_q)); g_hasQ = 1;

	while (g_imuIdx + 1 < nImu && imu[g_imuIdx + 1].t <= t + 1e-7) g_imuIdx++;
	const Imu_t *r = &imu[g_imuIdx];
	while (g_fixIdx + 1 < nFix && fix[g_fixIdx + 1].epoch <= t) g_fixIdx++;
	const Fix_t *x = nFix ? &fix[g_fixIdx] : NULL;
	const int flying = x && fabs(x->epoch - t) < 0.2 && hypot(x->v[0], x->v[1]) > COURSE_MIN_SPEED;
	const double course = x ? atan2(-x->v[1], x->v[0]) : 0;   // NWU azimuth of the GNSS track

	if (flying)
	{
		double Re[9];
		qmat(qe, Re);
		courseAccumulate(0, Re, course);
		nCourse++;
	}

	if (g_out) fprintf(g_out, "%.6f,%.5f,%.5f,%.5f,%.5f", t, qe[0], qe[1], qe[2], qe[3]);

	if (r->hasQ)
	{
		static const double qNwuEnu[4] = { 0.70710678118654752, 0, 0, -0.70710678118654752 };
		double qm[4], Re[9], Rm[9];
		qmul(qNwuEnu, r->q, qm);
		qmat(qe, Re);
		qmat(qm, Rm);
		/* Tilt: angle between body-frame Up (third row of R) */
		double d = Re[6] * Rm[6] + Re[7] * Rm[7] + Re[8] * Rm[8];
		d = d > 1 ? 1 : d;
		const double tilt = acos(d) * RAD2DEG;
		sumTilt += tilt; if (tilt > maxTilt) maxTilt = tilt; nCmp++;
		/* Heading: rotation about Up of D = Re Rm^T */
		double D0 = Re[0] * Rm[0] + Re[1] * Rm[1] + Re[2] * Rm[2];
		double D1 = Re[0] * Rm[3] + Re[1] * Rm[4] + Re[2] * Rm[5];
		double D3 = Re[3] * Rm[0] + Re[4] * Rm[1] + Re[5] * Rm[2];
		double D4 = Re[3] * Rm[3] + Re[4] * Rm[4] + Re[5] * Rm[5];
		const double head = atan2(D3 - D1, D0 + D4) * RAD2DEG;
		if (g_aligned) PUSH(headDiff, nHead, capHead, head);
		if (flying) courseAccumulate(1, Rm, course);
		if (g_out) fprintf(g_out, ",%.3f,%.3f", tilt, head);
	}
	if (g_out) fprintf(g_out, "\n");
}

/* ------------------------------------------------------------------------ */

static void runTask(void)
{
	/* The device re-schedules while queues are non-empty; drain fully */
	for (int i = 0; i < 64 && g_task; i++) g_task();
}

int main(int argc, char **argv)
{
	double gyroScale, a, b;
	size_t fi = 0;

	if (argc < 3)
	{
		printf("usage: %s SENSOR.CSV TRACK.CSV [gnss_lag_ms] [out.csv]\n", argv[0]);
		return 2;
	}
	if (!readSensor(argv[1], &gyroScale) || nImu < 100) { printf("cannot read %s\n", argv[1]); return 1; }
	if (!fitTime(&a, &b)) { printf("not enough $TIME lines\n"); return 1; }
	if (!readTrack(argv[2], a, b)) { printf("cannot read %s\n", argv[2]); return 1; }
	if (argc > 4) g_out = fopen(argv[4], "w");

	/* IMU rate -> configured ODR index */
	{
		double *dt = malloc((nImu - 1) * sizeof(double));
		for (size_t i = 1; i < nImu; i++) dt[i - 1] = imu[i].t - imu[i - 1].t;
		qsort(dt, nImu - 1, sizeof(double), cmpd);
		const double hz = 1.0 / dt[(nImu - 1) / 2];
		free(dt);
		g_cfg.accel_odr = 1;
		for (uint8_t k = 1; k < 11; k++)
			if (fabs(accel_odr_table[k] - hz) < fabs(accel_odr_table[g_cfg.accel_odr] - hz)) g_cfg.accel_odr = k;
		g_cfg.gyro_odr = g_cfg.accel_odr;
		printf("IMU: %zu samples, %.1f Hz (ODR index %u), gyro scale %.4f; GNSS: %zu fixes\n",
				nImu, hz, g_cfg.accel_odr, gyroScale, nFix);
	}
	g_cfg.enable_fusion = 1;
	g_cfg.enable_imu = 1;
	g_cfg.att_rate = 60;
	g_cfg.fusion_gnss_lag = (argc > 3) ? (int16_t) atoi(argv[3]) : 0;
	if (g_out) fprintf(g_out, "time,q_w,q_x,q_y,q_z,tilt_vs_fw_deg,heading_vs_fw_deg\n");

	g_now = (uint64_t) llround(imu[0].t * 1e6);
	FS_Attitude_Start();

	for (size_t i = 0; i < nImu; i++)
	{
		const double t = imu[i].t;

		/* GNSS fixes whose (simulated) delivery time has come */
		while (fi < nFix && fix[fi].epoch + GNSS_DELIVERY_DELAY_US * 1e-6 <= t)
		{
			const Fix_t *x = &fix[fi++];
			FS_GNSS_Data_t gd;
			memset(&gd, 0, sizeof(gd));
			gd.velN = (int32_t) llround(x->v[0] * 1000);
			gd.velE = (int32_t) llround(x->v[1] * 1000);
			gd.velD = (int32_t) llround(x->v[2] * 1000);
			gd.sAcc = (uint32_t) llround(x->sAcc * 1000);
			gd.numSV = (uint8_t) x->numSV;
			gd.gpsFix = 3;
			g_now = (uint64_t) llround((x->epoch + GNSS_DELIVERY_DELAY_US * 1e-6) * 1e6);
			g_epoch = (uint64_t) llround(x->epoch * 1e6);
			g_epochValid = x->epoch > imu[0].t;
			FS_Attitude_PushGnss(&gd);
			runTask();
		}

		FS_IMU_Data_t s;
		memset(&s, 0, sizeof(s));
		s.time = (uint64_t) llround(t * 1e6);
		s.wx = (int32_t) llround(imu[i].w[0] * gyroScale * 1000);
		s.wy = (int32_t) llround(imu[i].w[1] * gyroScale * 1000);
		s.wz = (int32_t) llround(imu[i].w[2] * gyroScale * 1000);
		s.ax = (int32_t) llround(imu[i].a[0] * 100000);
		s.ay = (int32_t) llround(imu[i].a[1] * 100000);
		s.az = (int32_t) llround(imu[i].a[2] * 100000);
		g_now = s.time;
		FS_Attitude_PushImu(&s);
		runTask();
		gravityTiltAccumulate(&imu[i]);
	}

	FS_Attitude_Stop();
	if (g_out) fclose(g_out);

	if (nGTilt)
	{
		double mean = 0;
		for (size_t k = 0; k < nGTilt; k++) mean += gTilt[k];
		mean /= (double) nGTilt;
		const double last = gTilt[nGTilt - 1];
		qsort(gTilt, nGTilt, sizeof(double), cmpd);
		printf("\ngravity tilt (%.0f s windows, n=%zu): mean %.2f, median %.2f, 90%% %.2f, max %.2f, last %.2f deg\n",
				GTILT_WINDOW_S, nGTilt, mean, gTilt[nGTilt / 2], gTilt[nGTilt * 9 / 10], gTilt[nGTilt - 1], last);
	}
	if (nCmp)
	{
		printf("\nvs firmware quaternion: tilt mean %.2f deg, max %.2f deg (%zu outputs)\n",
				sumTilt / nCmp, maxTilt, nCmp);
	}
	if (nHead)
	{
		qsort(headDiff, nHead, sizeof(double), cmpd);
		printf("heading difference after alignment: median %+.1f deg, 10..90%% %+.1f..%+.1f deg (%zu outputs)\n",
				headDiff[nHead / 2], headDiff[nHead / 10], headDiff[nHead * 9 / 10], nHead);
	}
	if (nCourse)
	{
		printf("course consistency while flying (> %.0f m/s, %zu outputs): circular sd of body-axis azimuth - course\n",
				COURSE_MIN_SPEED, nCourse);
		for (int w = 0; w < 2; w++)
		{
			printf("  %-9s", w ? "firmware" : "ESKF");
			for (int k = 0; k < 3; k++)
			{
				if (crsW[w][k] <= 0) { printf("  %c: -", 'x' + k); continue; }
				const double Rbar = hypot(crsC[w][k], crsS[w][k]) / crsW[w][k];
				printf("  %c: sd %5.1f deg (mean %+6.1f)", 'x' + k,
						sqrt(-2.0 * log(Rbar)) * RAD2DEG, atan2(crsS[w][k], crsC[w][k]) * RAD2DEG);
			}
			printf("\n");
		}
	}
	return 0;
}
