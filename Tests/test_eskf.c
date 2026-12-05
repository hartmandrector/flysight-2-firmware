// tests/test_eskf.c
//
// ESKF core (FlySight/eskf.c, single precision) against the TypeScript
// reference filter (double precision), via vectors from
// Tests/eskf_ref/gen_vectors.mjs, plus behavioural checks for the parts the
// reference does not have (gravity tilt update, leveling, yaw rotation).

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../FlySight/eskf.c"
#include "eskf_vectors.h"

#define DEG (3.14159265358979 / 180.0)

static int failures = 0;

#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

static void load(FS_ESKF_State_t *s, const double x[16], const double P[225])
{
	for (int i = 0; i < 3; i++)
	{
		s->p[i] = (float) x[i];
		s->v[i] = (float) x[3 + i];
		s->bg[i] = (float) x[10 + i];
		s->ba[i] = (float) x[13 + i];
	}
	for (int i = 0; i < 4; i++) s->q[i] = (float) x[6 + i];
	for (int i = 0; i < 225; i++) s->P[i] = (float) P[i];
}

/* Relative error of the nominal state and of P, each P entry scaled by
 * sqrt(Pii * Pjj) of the reference so tiny cross terms are judged fairly. */
static void compare(const char *name, int c, const FS_ESKF_State_t *s,
		const double x[16], const double P[225], double tolX, double tolP)
{
	double ex = 0, eP = 0;
	float got[16];
	memcpy(got, s->p, 12); memcpy(got + 3, s->v, 12); memcpy(got + 6, s->q, 16);
	memcpy(got + 10, s->bg, 12); memcpy(got + 13, s->ba, 12);
	for (int i = 0; i < 16; i++)
	{
		const double e = fabs(got[i] - x[i]) / fmax(fabs(x[i]), 1e-3);
		if (e > ex) ex = e;
	}
	for (int i = 0; i < 15; i++)
		for (int j = 0; j < 15; j++)
		{
			const double scale = sqrt(P[i * 15 + i] * P[j * 15 + j]);
			const double e = fabs(s->P[i * 15 + j] - P[i * 15 + j]) / scale;
			if (e > eP) eP = e;
		}
	printf("  %s case %d: max rel error state %.2e, P %.2e\n", name, c, ex, eP);
	CHECK(ex < tolX, "%s case %d state error %.2e", name, c, ex);
	CHECK(eP < tolP, "%s case %d covariance error %.2e", name, c, eP);
}

static void test_propagation_parity(void)
{
	const FS_ESKF_Noise_t noise = { ESKF_VEC_NOISE_ACCEL, ESKF_VEC_NOISE_GYRO, ESKF_VEC_NOISE_BG, ESKF_VEC_NOISE_BA };
	static FS_ESKF_State_t s;
	for (unsigned c = 0; c < sizeof(kPropCases) / sizeof(kPropCases[0]); c++)
	{
		const EskfPropCase *k = &kPropCases[c];
		float g0[3], f0[3], g1[3], f1[3];
		for (int i = 0; i < 3; i++) { g0[i] = k->g0[i]; f0[i] = k->f0[i]; g1[i] = k->g1[i]; f1[i] = k->f1[i]; }
		load(&s, k->x, k->P);
		CHECK(FS_ESKF_Propagate(&s, g0, f0, g1, f1, (float) k->dt, &noise), "propagate %u failed", c);
		compare("propagate", c, &s, k->xOut, k->POut, 1e-4, 1e-4);
	}
}

static void test_velocity_update_parity(void)
{
	static FS_ESKF_State_t s;
	for (unsigned c = 0; c < sizeof(kUpdCases) / sizeof(kUpdCases[0]); c++)
	{
		const EskfUpdCase *k = &kUpdCases[c];
		float z[3], R[9], nis = -1;
		for (int i = 0; i < 3; i++) z[i] = k->z[i];
		for (int i = 0; i < 9; i++) R[i] = k->R[i];
		load(&s, k->x, k->P);
		CHECK(FS_ESKF_UpdateVelocity(&s, z, s.v, R, 1e4f, &nis), "update %u rejected", c);
		CHECK(fabs(nis - k->nis) <= 1e-3 * fmax(k->nis, 1.0), "update %u NIS %.6f vs %.6f", c, nis, k->nis);
		compare("velocity update", c, &s, k->xOut, k->POut, 1e-4, 1e-3);
	}
}

static void rotate(const float q[4], const float v[3], float out[3])
{
	float R[9];
	FS_ESKF_QuatToMatrix(q, R);
	out[0] = R[0] * v[0] + R[1] * v[1] + R[2] * v[2];
	out[1] = R[3] * v[0] + R[4] * v[1] + R[5] * v[2];
	out[2] = R[6] * v[0] + R[7] * v[1] + R[8] * v[2];
}

static void test_level_attitude(void)
{
	/* Body z up: identity. Body x up: R x_body = Up. With yaw, Up unchanged. */
	const float fz[3] = { 0, 0, ESKF_GRAVITY }, fx[3] = { ESKF_GRAVITY, 0, 0 };
	const float fy[3] = { 0, -3, 9 };
	const float ex[3] = { 1, 0, 0 };
	float q[4], up[3], n;

	CHECK(FS_ESKF_LevelAttitude(fz, 0, q), "level z");
	CHECK(fabsf(q[0] - 1) < 1e-6f, "level z not identity (w=%f)", q[0]);

	CHECK(FS_ESKF_LevelAttitude(fx, 0, q), "level x");
	rotate(q, ex, up);
	CHECK(fabsf(up[2] - 1) < 1e-5f, "body x does not map to Up (%f)", up[2]);

	CHECK(FS_ESKF_LevelAttitude(fy, 1.0f, q), "level y");
	rotate(q, fy, up);
	n = sqrtf(fy[0] * fy[0] + fy[1] * fy[1] + fy[2] * fy[2]);
	CHECK(fabsf(up[2] / n - 1) < 1e-5f && fabsf(up[0]) < 1e-4f && fabsf(up[1]) < 1e-4f,
			"specific force not rotated to Up (%f %f %f)", up[0], up[1], up[2]);
}

static void test_gravity_update_converges(void)
{
	/* True attitude tilted 8 deg about x and 5 deg about y; filter starts
	 * level. Static IMU, gravity updates at 50 Hz for 10 s. */
	static FS_ESKF_State_t s;
	const FS_ESKF_Noise_t noise = { 2e-3f, 2e-4f, 2e-5f, 2e-4f };
	const float rv[3] = { 8 * DEG, 5 * DEG, 0 };
	float qt[4], Rt[9], f[3], zero[3] = { 0, 0, 0 }, err[4], conj[4], nis;

	FS_ESKF_QuatExp(rv, qt);
	FS_ESKF_QuatToMatrix(qt, Rt);
	f[0] = Rt[6] * ESKF_GRAVITY; f[1] = Rt[7] * ESKF_GRAVITY; f[2] = Rt[8] * ESKF_GRAVITY;

	memset(&s, 0, sizeof(s));
	s.q[0] = 1;
	{
		const float sig[15] = { 1, 1, 1, 0.1f, 0.1f, 0.1f, 0.2f, 0.2f, 0.2f, 0.01f, 0.01f, 0.01f, 0.05f, 0.05f, 0.05f };
		for (int i = 0; i < 15; i++) s.P[i * 15 + i] = sig[i] * sig[i];
	}

	for (int k = 0; k < 2000; k++)
	{
		CHECK(FS_ESKF_Propagate(&s, zero, f, zero, f, 0.005f, &noise), "propagate %d", k);
		if (k % 4 == 0) FS_ESKF_UpdateGravity(&s, f, 0.5f, 1e4f, &nis);
		/* AHRS mode: velocity/position are unobserved, hold them */
		memset(s.p, 0, sizeof(s.p));
		memset(s.v, 0, sizeof(s.v));
	}

	conj[0] = s.q[0]; conj[1] = -s.q[1]; conj[2] = -s.q[2]; conj[3] = -s.q[3];
	FS_ESKF_QuatMultiply(conj, qt, err);
	{
		/* Tilt error only (yaw is unobservable from gravity) */
		float up_est[3], up_true[3];
		const float ez[3] = { 0, 0, 1 };
		float Rinv[9];
		FS_ESKF_QuatToMatrix(s.q, Rinv);
		up_est[0] = Rinv[6]; up_est[1] = Rinv[7]; up_est[2] = Rinv[8];
		up_true[0] = Rt[6]; up_true[1] = Rt[7]; up_true[2] = Rt[8];
		(void) ez;
		const float d = up_est[0] * up_true[0] + up_est[1] * up_true[1] + up_est[2] * up_true[2];
		const float tiltErrDeg = acosf(fminf(1.0f, d)) / (float) DEG;
		printf("  gravity update: tilt error after 10 s %.3f deg\n", tiltErrDeg);
		CHECK(tiltErrDeg < 0.5f, "tilt did not converge (%.2f deg)", tiltErrDeg);
	}
	CHECK(FS_ESKF_CovarianceHealthy(&s), "covariance not positive definite");
}

static void test_rotate_yaw(void)
{
	static FS_ESKF_State_t s;
	const float ex[3] = { 1, 0, 0 };
	float v[3];
	memset(&s, 0, sizeof(s));
	s.q[0] = 1;
	FS_ESKF_RotateYaw(&s, (float) (90 * DEG));
	rotate(s.q, ex, v);
	/* NWU: body x (North) rotated +90 deg about Up points West (+y) */
	CHECK(fabsf(v[1] - 1) < 1e-6f && fabsf(v[0]) < 1e-6f, "yaw rotation wrong (%f %f)", v[0], v[1]);
}

int main(void)
{
	printf("ESKF parity and behaviour tests\n");
	test_propagation_parity();
	test_velocity_update_parity();
	test_level_attitude();
	test_gravity_update_converges();
	test_rotate_yaw();
	if (failures)
	{
		printf("\n%d check(s) FAILED\n", failures);
		return 1;
	}
	printf("\nAll tests passed!\n");
	return 0;
}
