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
 * Error-state Kalman filter core (no HAL; host-testable).
 *
 * Port of the GPS-velocity-aided ESKF in sensor_fusion_viewer
 * (fusion_viewer/src/eskf: propagation.ts, update.ts, errorState.ts),
 * in single precision. Conventions:
 *  - Navigation frame N: local North-West-Up (NWU).
 *  - Body frame B: firmware IMU axes ($IMU wx..az).
 *  - Quaternions: Hamilton, scalar first [w, x, y, z], body-to-navigation.
 *  - Attitude error: right-multiplicative, q_true = q (x) Exp(dtheta).
 *  - Error state order [dp, dv, dtheta, db_g, db_a], SI units.
 */

#ifndef ESKF_H_
#define ESKF_H_

#include <stdbool.h>

#define ESKF_N        15
#define ESKF_IDX_P    0
#define ESKF_IDX_V    3
#define ESKF_IDX_TH   6
#define ESKF_IDX_BG   9
#define ESKF_IDX_BA   12

#define ESKF_GRAVITY  9.80665f

typedef struct
{
	float p[3];     // Relative position, NWU (m)
	float v[3];     // Velocity, NWU (m/s)
	float q[4];     // Body-to-NWU attitude
	float bg[3];    // Gyro bias, body (rad/s)
	float ba[3];    // Accelerometer bias, body (m/s^2)
	float P[ESKF_N * ESKF_N];  // Error covariance, row-major
} FS_ESKF_State_t;

typedef struct
{
	float accelNoise;     // m/s^2/sqrt(Hz)
	float gyroNoise;      // rad/s/sqrt(Hz)
	float gyroBiasWalk;   // rad/s^2/sqrt(Hz)
	float accelBiasWalk;  // m/s^3/sqrt(Hz)
} FS_ESKF_Noise_t;

/* Quaternion helpers */
void FS_ESKF_QuatMultiply(const float a[4], const float b[4], float out[4]);
void FS_ESKF_QuatExp(const float phi[3], float out[4]);
bool FS_ESKF_QuatNormalize(float q[4]);
void FS_ESKF_QuatToMatrix(const float q[4], float R[9]);

/* Roll/pitch from a static specific force, then yaw (rad) about Up. */
bool FS_ESKF_LevelAttitude(const float f[3], float yaw, float q[4]);

/* Rotates the attitude by yaw (rad) about navigation Up. */
void FS_ESKF_RotateYaw(FS_ESKF_State_t *s, float yaw);

/*
 * One prediction step over dt from bias-uncorrected IMU samples at both ends
 * (gyro rad/s, specific force m/s^2). Returns false if the result is not
 * finite. Equivalent to PropagateNominal + PropagateCovariance over a
 * one-sample window.
 */
bool FS_ESKF_Propagate(FS_ESKF_State_t *s,
		const float g0[3], const float f0[3],
		const float g1[3], const float f1[3],
		float dt, const FS_ESKF_Noise_t *noise);

/*
 * Split propagation: the nominal state every IMU sample, the covariance
 * over a window of samples (linearized at the window midpoint with the
 * window's mean bias-corrected rate and specific force). The covariance must
 * be brought up to date (PropagateCovariance) before any update.
 */
typedef struct
{
	float q0[4];   // Attitude at the window start
	float w[3];    // Sum of bias-corrected rate * dt (rad)
	float f[3];    // Sum of bias-corrected specific force * dt (m/s)
	float dt;      // Window length (s)
} FS_ESKF_CovWindow_t;

void FS_ESKF_CovWindowReset(const FS_ESKF_State_t *s, FS_ESKF_CovWindow_t *w);
bool FS_ESKF_PropagateNominal(FS_ESKF_State_t *s,
		const float g0[3], const float f0[3],
		const float g1[3], const float f1[3],
		float dt, FS_ESKF_CovWindow_t *w);
bool FS_ESKF_PropagateCovariance(FS_ESKF_State_t *s, FS_ESKF_CovWindow_t *w,
		const FS_ESKF_Noise_t *noise);

/*
 * Velocity measurement z (NWU m/s) with covariance R (3x3). The innovation is
 * z - vRef, where vRef is the predicted velocity at the measurement epoch
 * (the current state velocity unless the measurement is delayed). Returns
 * true if accepted. nis receives the normalized innovation squared.
 */
bool FS_ESKF_UpdateVelocity(FS_ESKF_State_t *s, const float z[3],
		const float vRef[3], const float R[9], float nisGate, float *nis);

/*
 * Tilt pseudo-measurement: a static specific force f (body, m/s^2) observes
 * gravity, h(x) = R(q)^T [0 0 g] + b_a. sigma is the per-axis measurement
 * sigma (m/s^2). Returns true if accepted.
 */
bool FS_ESKF_UpdateGravity(FS_ESKF_State_t *s, const float f[3], float sigma,
		float nisGate, float *nis);

/* Positive definiteness check of the covariance (Cholesky). */
bool FS_ESKF_CovarianceHealthy(const FS_ESKF_State_t *s);

#endif /* ESKF_H_ */
