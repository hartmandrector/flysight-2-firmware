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

#include <math.h>
#include <string.h>

#include "eskf.h"

/* This file runs every IMU sample; keep it optimized even in Debug builds
 * (at -O0 one propagation took ~8 ms on the device). Zeroing loops must not
 * become memset calls: newlib-nano's memset writes one byte at a time. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2", "no-tree-loop-distribute-patterns")
#endif

#define N ESKF_N

/* Work matrices are static: the main stack is only 1 KB. Not reentrant. */
static float s_A[N * N];
static float s_B[N * N];
static float s_C[N * N];
static float s_Q[N * N];
static float s_T[N * N];

/* ------------------------------------------------------------------------
 * Small vector / matrix helpers
 * ------------------------------------------------------------------------ */

static void skew(const float v[3], float m[9])
{
	m[0] = 0;     m[1] = -v[2]; m[2] = v[1];
	m[3] = v[2];  m[4] = 0;     m[5] = -v[0];
	m[6] = -v[1]; m[7] = v[0];  m[8] = 0;
}

static void mul33(const float a[9], const float b[9], float out[9])
{
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			out[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
}

static void mul33v(const float m[9], const float v[3], float out[3])
{
	out[0] = m[0] * v[0] + m[1] * v[1] + m[2] * v[2];
	out[1] = m[3] * v[0] + m[4] * v[1] + m[5] * v[2];
	out[2] = m[6] * v[0] + m[7] * v[1] + m[8] * v[2];
}

static void setBlock(float *m, int cols, int row, int col, const float b[9], float scale)
{
	for (int r = 0; r < 3; r++)
		for (int c = 0; c < 3; c++)
			m[(row + r) * cols + col + c] = b[r * 3 + c] * scale;
}

static void setIdentityBlock(float *m, int cols, int row, int col, float scale)
{
	for (int r = 0; r < 3; r++)
		for (int c = 0; c < 3; c++)
			m[(row + r) * cols + col + c] = (r == c) ? scale : 0.0f;
}

static void zeroN(float *m, int n)
{
	for (int i = 0; i < n; i++) m[i] = 0.0f;
}

static void identity(float *m)
{
	zeroN(m, N * N);
	for (int i = 0; i < N; i++) m[i * N + i] = 1.0f;
}

/* out = a (N x N) * b (N x N), skipping zero entries of a. out must not alias. */
static void matMul(const float *a, const float *b, float *out)
{
	for (int i = 0; i < N; i++)
	{
		float row[N];
		for (int j = 0; j < N; j++) row[j] = 0.0f;
		for (int k = 0; k < N; k++)
		{
			const float aik = a[i * N + k];
			if (aik == 0.0f) continue;
			const float *bk = &b[k * N];
			for (int j = 0; j < N; j++) row[j] += aik * bk[j];
		}
		for (int j = 0; j < N; j++) out[i * N + j] = row[j];
	}
}

static void transposeInPlace(float *m)
{
	for (int i = 0; i < N; i++)
	{
		for (int j = i + 1; j < N; j++)
		{
			const float t = m[i * N + j];
			m[i * N + j] = m[j * N + i];
			m[j * N + i] = t;
		}
	}
}

/* out = A M A^T for symmetric M, as A (A M)^T so both products skip the
 * zeros of the (sparse) A. out may alias M but not A; uses s_T. */
static void sandwich(const float *A, const float *M, float *out)
{
	matMul(A, M, s_T);
	transposeInPlace(s_T);
	matMul(A, s_T, out);
}

static void symmetrize(float *m)
{
	for (int i = 0; i < N; i++)
	{
		for (int j = i + 1; j < N; j++)
		{
			const float v = 0.5f * (m[i * N + j] + m[j * N + i]);
			m[i * N + j] = v;
			m[j * N + i] = v;
		}
	}
}

static bool finiteN(const float *v, int n)
{
	for (int i = 0; i < n; i++)
		if (!isfinite(v[i])) return false;
	return true;
}

/* Cholesky of a symmetric 3x3; returns false if not positive definite. */
static bool chol3(const float S[9], float L[9])
{
	memset(L, 0, sizeof(float) * 9);
	for (int i = 0; i < 3; i++)
	{
		for (int j = 0; j <= i; j++)
		{
			float sum = 0.5f * (S[i * 3 + j] + S[j * 3 + i]);
			for (int k = 0; k < j; k++) sum -= L[i * 3 + k] * L[j * 3 + k];
			if (i == j)
			{
				if (!(sum > 0.0f)) return false;
				L[i * 3 + i] = sqrtf(sum);
			}
			else
			{
				L[i * 3 + j] = sum / L[j * 3 + j];
			}
		}
	}
	return true;
}

/* Solves S x = b in place for one 3-vector, given L with S = L L^T. */
static void chol3Solve(const float L[9], float x[3])
{
	for (int i = 0; i < 3; i++)
	{
		float s = x[i];
		for (int k = 0; k < i; k++) s -= L[i * 3 + k] * x[k];
		x[i] = s / L[i * 3 + i];
	}
	for (int i = 2; i >= 0; i--)
	{
		float s = x[i];
		for (int k = i + 1; k < 3; k++) s -= L[k * 3 + i] * x[k];
		x[i] = s / L[i * 3 + i];
	}
}

/* ------------------------------------------------------------------------
 * Quaternions
 * ------------------------------------------------------------------------ */

void FS_ESKF_QuatMultiply(const float a[4], const float b[4], float out[4])
{
	const float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	const float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	const float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
	const float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
	out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

void FS_ESKF_QuatExp(const float phi[3], float out[4])
{
	const float angle = sqrtf(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2]);
	const float half = 0.5f * angle;
	const float k = (angle < 1e-4f) ? (0.5f - angle * angle / 48.0f) : (sinf(half) / angle);
	out[0] = cosf(half);
	out[1] = phi[0] * k;
	out[2] = phi[1] * k;
	out[3] = phi[2] * k;
}

bool FS_ESKF_QuatNormalize(float q[4])
{
	const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
	if (!isfinite(n) || n < 1e-12f) return false;
	for (int i = 0; i < 4; i++) q[i] /= n;
	return true;
}

void FS_ESKF_QuatToMatrix(const float q[4], float R[9])
{
	const float w = q[0], x = q[1], y = q[2], z = q[3];
	R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z);     R[2] = 2 * (x * z + w * y);
	R[3] = 2 * (x * y + w * z);     R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x);
	R[6] = 2 * (x * z - w * y);     R[7] = 2 * (y * z + w * x);     R[8] = 1 - 2 * (x * x + y * y);
}

static void quatRotateByExp(const float q[4], const float phi[3], float out[4])
{
	float e[4];
	FS_ESKF_QuatExp(phi, e);
	FS_ESKF_QuatMultiply(q, e, out);
	FS_ESKF_QuatNormalize(out);
}

bool FS_ESKF_LevelAttitude(const float f[3], float yaw, float q[4])
{
	const float n = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
	float tilt[4], qYaw[4];

	if (!(n > 0.0f) || !finiteN(f, 3)) return false;

	/* Shortest rotation taking body f-hat to navigation Up */
	const float u0 = f[0] / n, u1 = f[1] / n, u2 = f[2] / n;
	const float w = 1.0f + u2;
	if (w < 1e-6f)
	{
		tilt[0] = 0; tilt[1] = 1; tilt[2] = 0; tilt[3] = 0;
	}
	else
	{
		tilt[0] = w; tilt[1] = u1; tilt[2] = -u0; tilt[3] = 0;
		FS_ESKF_QuatNormalize(tilt);
	}

	qYaw[0] = cosf(0.5f * yaw); qYaw[1] = 0; qYaw[2] = 0; qYaw[3] = sinf(0.5f * yaw);
	FS_ESKF_QuatMultiply(qYaw, tilt, q);
	return FS_ESKF_QuatNormalize(q);
}

void FS_ESKF_RotateYaw(FS_ESKF_State_t *s, float yaw)
{
	const float qYaw[4] = { cosf(0.5f * yaw), 0, 0, sinf(0.5f * yaw) };
	float q[4];
	FS_ESKF_QuatMultiply(qYaw, s->q, q);
	FS_ESKF_QuatNormalize(q);
	memcpy(s->q, q, sizeof(q));
}

/* ------------------------------------------------------------------------
 * Propagation
 * ------------------------------------------------------------------------ */

void FS_ESKF_CovWindowReset(const FS_ESKF_State_t *s, FS_ESKF_CovWindow_t *w)
{
	memcpy(w->q0, s->q, sizeof(w->q0));
	w->w[0] = w->w[1] = w->w[2] = 0.0f;
	w->f[0] = w->f[1] = w->f[2] = 0.0f;
	w->dt = 0.0f;
}

bool FS_ESKF_PropagateNominal(FS_ESKF_State_t *s,
		const float g0[3], const float f0[3],
		const float g1[3], const float f1[3],
		float dt, FS_ESKF_CovWindow_t *w)
{
	float gyroAvg[3], fs[3], fe[3], step[3];
	float q1[4], R0[9], R1[9], a0[3], a1[3];

	if (!(dt > 0.0f) || !isfinite(dt)) return false;

	for (int i = 0; i < 3; i++)
	{
		gyroAvg[i] = 0.5f * ((g0[i] - s->bg[i]) + (g1[i] - s->bg[i]));
		fs[i] = f0[i] - s->ba[i];
		fe[i] = f1[i] - s->ba[i];
		step[i] = gyroAvg[i] * dt;
		w->w[i] += step[i];
		w->f[i] += 0.5f * (fs[i] + fe[i]) * dt;
	}
	w->dt += dt;

	/* Attitude by mean rate, trapezoidal navigation acceleration */
	quatRotateByExp(s->q, step, q1);
	FS_ESKF_QuatToMatrix(s->q, R0);
	FS_ESKF_QuatToMatrix(q1, R1);
	mul33v(R0, fs, a0);
	mul33v(R1, fe, a1);
	a0[2] -= ESKF_GRAVITY;
	a1[2] -= ESKF_GRAVITY;
	for (int i = 0; i < 3; i++)
	{
		const float a = 0.5f * (a0[i] + a1[i]);
		s->p[i] += s->v[i] * dt + 0.5f * a * dt * dt;
		s->v[i] += a * dt;
	}
	memcpy(s->q, q1, sizeof(q1));

	return finiteN(s->p, 3) && finiteN(s->v, 3) && finiteN(s->q, 4);
}

bool FS_ESKF_PropagateCovariance(FS_ESKF_State_t *s, FS_ESKF_CovWindow_t *w,
		const FS_ESKF_Noise_t *noise)
{
	const float dt = w->dt;
	float gyroAvg[3], fm[3], half[3];
	float qMid[4], RMid[9], Sk[9], RS[9];

	if (!(dt > 0.0f))
	{
		FS_ESKF_CovWindowReset(s, w);
		return true;
	}

	for (int i = 0; i < 3; i++)
	{
		gyroAvg[i] = w->w[i] / dt;
		fm[i] = w->f[i] / dt;
		half[i] = 0.5f * w->w[i];
	}

	/* Linearize at the window midpoint */
	quatRotateByExp(w->q0, half, qMid);
	FS_ESKF_QuatToMatrix(qMid, RMid);

	/* F*dt (s_A):
	 *   dp' = dv
	 *   dv' = -R [f]x dtheta - R db_a
	 *   dtheta' = -[w]x dtheta - db_g */
	zeroN(s_A, N * N);
	setIdentityBlock(s_A, N, ESKF_IDX_P, ESKF_IDX_V, dt);
	skew(fm, Sk);
	mul33(RMid, Sk, RS);
	setBlock(s_A, N, ESKF_IDX_V, ESKF_IDX_TH, RS, -dt);
	setBlock(s_A, N, ESKF_IDX_V, ESKF_IDX_BA, RMid, -dt);
	skew(gyroAvg, Sk);
	setBlock(s_A, N, ESKF_IDX_TH, ESKF_IDX_TH, Sk, -dt);
	setIdentityBlock(s_A, N, ESKF_IDX_TH, ESKF_IDX_BG, -dt);

	/* Phi = I + F dt + 1/2 (F dt)^2 (s_B) */
	matMul(s_A, s_A, s_B);
	for (int i = 0; i < N * N; i++) s_B[i] = s_A[i] + 0.5f * s_B[i];
	for (int i = 0; i < N; i++) s_B[i * N + i] += 1.0f;

	/* G Qc G^T (s_C): block diagonal since G's blocks occupy distinct rows */
	{
		const float na2 = noise->accelNoise * noise->accelNoise;
		float RRt[9];
		zeroN(s_C, N * N);
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				RRt[i * 3 + j] = RMid[i * 3] * RMid[j * 3] + RMid[i * 3 + 1] * RMid[j * 3 + 1] + RMid[i * 3 + 2] * RMid[j * 3 + 2];
		setBlock(s_C, N, ESKF_IDX_V, ESKF_IDX_V, RRt, na2);
		setIdentityBlock(s_C, N, ESKF_IDX_TH, ESKF_IDX_TH, noise->gyroNoise * noise->gyroNoise);
		setIdentityBlock(s_C, N, ESKF_IDX_BG, ESKF_IDX_BG, noise->gyroBiasWalk * noise->gyroBiasWalk);
		setIdentityBlock(s_C, N, ESKF_IDX_BA, ESKF_IDX_BA, noise->accelBiasWalk * noise->accelBiasWalk);
	}

	/* Qd = sym(Phi * GQGt) * dt (s_Q) */
	matMul(s_B, s_C, s_Q);
	symmetrize(s_Q);
	for (int i = 0; i < N * N; i++) s_Q[i] *= dt;

	/* P = sym(Phi P Phi^T + Qd) */
	sandwich(s_B, s->P, s_A);
	for (int i = 0; i < N * N; i++) s->P[i] = s_A[i] + s_Q[i];
	symmetrize(s->P);

	FS_ESKF_CovWindowReset(s, w);
	return finiteN(s->P, N * N);
}

bool FS_ESKF_Propagate(FS_ESKF_State_t *s,
		const float g0[3], const float f0[3],
		const float g1[3], const float f1[3],
		float dt, const FS_ESKF_Noise_t *noise)
{
	FS_ESKF_CovWindow_t w;

	FS_ESKF_CovWindowReset(s, &w);
	if (!FS_ESKF_PropagateNominal(s, g0, f0, g1, f1, dt, &w)) return false;
	return FS_ESKF_PropagateCovariance(s, &w, noise);
}

/* ------------------------------------------------------------------------
 * Measurement update (3-dimensional)
 * ------------------------------------------------------------------------ */

/* Covariance reset after injecting dtheta (exact SO(3) right Jacobian). */
static void resetJacobian(const float dth[3], float *G)
{
	const float theta = sqrtf(dth[0] * dth[0] + dth[1] * dth[1] + dth[2] * dth[2]);
	const float t2 = theta * theta;
	const float a = (theta < 1e-2f) ? (0.5f - t2 / 24.0f) : ((1.0f - cosf(theta)) / t2);
	const float b = (theta < 1e-2f) ? (1.0f / 6.0f - t2 / 120.0f) : ((theta - sinf(theta)) / (t2 * theta));
	float K[9], K2[9], blk[9];

	skew(dth, K);
	mul33(K, K, K2);
	for (int i = 0; i < 9; i++) blk[i] = ((i % 4) == 0 ? 1.0f : 0.0f) - a * K[i] + b * K2[i];
	identity(G);
	setBlock(G, N, ESKF_IDX_TH, ESKF_IDX_TH, blk, 1.0f);
}

/*
 * Applies a 3-dimensional measurement with Jacobian H (3 x N, row-major),
 * innovation r and covariance R. Joseph-form covariance and attitude reset.
 */
static bool update3(FS_ESKF_State_t *s, const float H[3 * N], const float r[3],
		const float R[9], float nisGate, float *nisOut)
{
	static float PHt[N * 3];   // P H^T
	static float K[N * 3];
	static float dx[N];
	float S[9], L[9], y[3], nis;

	/* PHt = P H^T; S = H P H^T + R */
	for (int i = 0; i < N; i++)
		for (int j = 0; j < 3; j++)
		{
			float acc = 0.0f;
			for (int k = 0; k < N; k++) acc += s->P[i * N + k] * H[j * N + k];
			PHt[i * 3 + j] = acc;
		}
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
		{
			float acc = R[i * 3 + j];
			for (int k = 0; k < N; k++) acc += H[i * N + k] * PHt[k * 3 + j];
			S[i * 3 + j] = acc;
		}

	if (!finiteN(r, 3) || !finiteN(R, 9) || !chol3(S, L)) return false;

	y[0] = r[0]; y[1] = r[1]; y[2] = r[2];
	chol3Solve(L, y);
	nis = r[0] * y[0] + r[1] * y[1] + r[2] * y[2];
	if (nisOut) *nisOut = nis;
	if (!isfinite(nis) || nis > nisGate) return false;

	/* K = P H^T S^-1 (row by row, S symmetric) */
	for (int i = 0; i < N; i++)
	{
		float row[3] = { PHt[i * 3], PHt[i * 3 + 1], PHt[i * 3 + 2] };
		chol3Solve(L, row);
		K[i * 3] = row[0]; K[i * 3 + 1] = row[1]; K[i * 3 + 2] = row[2];
		dx[i] = row[0] * r[0] + row[1] * r[1] + row[2] * r[2];
	}

	/* IKH = I - K H (s_A); Joseph: IKH P IKH^T + K R K^T (s_C) */
	identity(s_A);
	for (int i = 0; i < N; i++)
		for (int j = 0; j < N; j++)
			s_A[i * N + j] -= K[i * 3] * H[j] + K[i * 3 + 1] * H[N + j] + K[i * 3 + 2] * H[2 * N + j];
	sandwich(s_A, s->P, s_C);
	for (int i = 0; i < N; i++)
	{
		float KR[3];
		for (int j = 0; j < 3; j++)
			KR[j] = K[i * 3] * R[j] + K[i * 3 + 1] * R[3 + j] + K[i * 3 + 2] * R[6 + j];
		for (int j = 0; j < N; j++)
			s_C[i * N + j] += KR[0] * K[j * 3] + KR[1] * K[j * 3 + 1] + KR[2] * K[j * 3 + 2];
	}

	/* P = sym(G Joseph G^T) */
	resetJacobian(&dx[ESKF_IDX_TH], s_A);
	sandwich(s_A, s_C, s_C);
	symmetrize(s_C);
	if (!finiteN(s_C, N * N)) return false;

	/* Inject the error state */
	{
		float q[4];
		quatRotateByExp(s->q, &dx[ESKF_IDX_TH], q);
		if (!finiteN(q, 4)) return false;
		for (int i = 0; i < 3; i++)
		{
			s->p[i] += dx[ESKF_IDX_P + i];
			s->v[i] += dx[ESKF_IDX_V + i];
			s->bg[i] += dx[ESKF_IDX_BG + i];
			s->ba[i] += dx[ESKF_IDX_BA + i];
		}
		memcpy(s->q, q, sizeof(q));
		memcpy(s->P, s_C, sizeof(s_C));
	}

	return finiteN(s->p, 3) && finiteN(s->v, 3);
}

bool FS_ESKF_UpdateVelocity(FS_ESKF_State_t *s, const float z[3],
		const float vRef[3], const float R[9], float nisGate, float *nis)
{
	static float H[3 * N];
	float r[3];

	zeroN(H, 3 * N);
	for (int i = 0; i < 3; i++)
	{
		H[i * N + ESKF_IDX_V + i] = 1.0f;
		r[i] = z[i] - vRef[i];
	}
	return update3(s, H, r, R, nisGate, nis);
}

bool FS_ESKF_UpdateGravity(FS_ESKF_State_t *s, const float f[3], float sigma,
		float nisGate, float *nis)
{
	static float H[3 * N];
	float Rq[9], h0[3], Sk[9], r[3], Rm[9];
	const float sig2 = sigma * sigma;

	/* Predicted specific force at rest: h0 = R^T [0 0 g] (third row of R) */
	FS_ESKF_QuatToMatrix(s->q, Rq);
	h0[0] = Rq[6] * ESKF_GRAVITY;
	h0[1] = Rq[7] * ESKF_GRAVITY;
	h0[2] = Rq[8] * ESKF_GRAVITY;

	/* h(q Exp(dtheta)) ~ h0 + [h0]x dtheta; h is also offset by b_a */
	zeroN(H, 3 * N);
	skew(h0, Sk);
	for (int i = 0; i < 3; i++)
	{
		for (int j = 0; j < 3; j++) H[i * N + ESKF_IDX_TH + j] = Sk[i * 3 + j];
		H[i * N + ESKF_IDX_BA + i] = 1.0f;
		r[i] = f[i] - (h0[i] + s->ba[i]);
	}

	memset(Rm, 0, sizeof(Rm));
	Rm[0] = sig2; Rm[4] = sig2; Rm[8] = sig2;
	return update3(s, H, r, Rm, nisGate, nis);
}

bool FS_ESKF_CovarianceHealthy(const FS_ESKF_State_t *s)
{
	/* Full Cholesky in s_A as scratch */
	zeroN(s_A, N * N);
	for (int i = 0; i < N; i++)
	{
		for (int j = 0; j <= i; j++)
		{
			float sum = s->P[i * N + j];
			for (int k = 0; k < j; k++) sum -= s_A[i * N + k] * s_A[j * N + k];
			if (i == j)
			{
				if (!(sum > 0.0f) || !isfinite(sum)) return false;
				s_A[i * N + i] = sqrtf(sum);
			}
			else
			{
				s_A[i * N + j] = sum / s_A[j * N + j];
			}
		}
	}
	return true;
}
