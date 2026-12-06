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
 * Labels a PPS edge with its UTC second from the receiver's own navigation
 * solution (TIME-SYNC.md, Part B2), instead of pairing it with whichever
 * UBX-TIM-TP message arrived last.
 *
 * The time pulse is aligned to the top of each UTC second. Given the UTC time
 * of a NAV-PVT epoch and the sensor time at which that message was parsed,
 * the UTC time of an edge is estimated as
 *
 *     utc(edge) ~= utc(PVT) + (t_edge - t_parse)
 *
 * which underestimates by the PVT delivery latency (tens to a few hundred
 * ms). Rounding to the nearest second is unambiguous as long as that latency
 * stays well below 0.5 s; estimates too far from a whole second are rejected.
 *
 * Times are kept on the same UTC-based time-of-week convention TIM-TP reports
 * with the UTC time-pulse grid: seconds since 1980-01-06 00:00 UTC, with no
 * leap-second correction.
 *
 * Header-only so host tests can include it without the HAL.
 */

#ifndef PPS_LABEL_H_
#define PPS_LABEL_H_

#include <stdbool.h>
#include <stdint.h>

#include "time.h"

#define PPS_GPS_EPOCH_FROM_2000_S  630720000LL  // 2000-01-01 minus 1980-01-06
#define PPS_SECONDS_PER_WEEK       604800LL

#define PPS_PVT_MAX_AGE_US         1500000LL    // PVT must be this close to the edge

/* The PVT is parsed after its epoch, so the estimate can only be early by the
 * delivery latency. Accept up to 400 ms early; a late estimate beyond a small
 * tolerance means latency exceeded 0.5 s and rounding picked the wrong second. */
#define PPS_MAX_EARLY_MS           400LL
#define PPS_MAX_LATE_MS            50LL

/* Before the receiver has GNSS time it still outputs a time pulse, but from
 * its free-running clock at an arbitrary phase, while NAV-PVT may already
 * report valid (RTC) time. That offset is indistinguishable from delivery
 * latency above. The receiver only outputs TIM-TP once the pulse is locked.
 * Each TIM-TP describes the next pulse and is sent just after the current
 * one, so an edge is labelled only if a TIM-TP was parsed before it, within
 * this age. The first TIM-TP follows the last unlocked edge. */
#define PPS_TP_MAX_AGE_US          2500000LL

/* Consecutive labelled edges must be as far apart in sensor time as their
 * labels say: 1 ms plus 200 ppm of the interval covers both clocks. */
#define PPS_CHAIN_TOL_US           1000LL
#define PPS_CHAIN_TOL_PPM          200LL

typedef enum
{
	PPS_LABEL_OK = 0,
	PPS_LABEL_STALE,       // PVT parsed too long before/after the edge
	PPS_LABEL_OFF_GRID     // Estimate not within the accepted window around a second
} FS_PPS_LabelResult_t;

/* UTC date/time + signed nanoseconds -> ms since 1980-01-06 (UTC based) */
static inline int64_t FS_PPS_UtcMs(uint16_t year, uint8_t month, uint8_t day,
		uint8_t hour, uint8_t min, uint8_t sec, int32_t nano)
{
	int64_t s = (int64_t) mk_gmtime(year, month, day, hour, min, sec) + PPS_GPS_EPOCH_FROM_2000_S;
	return s * 1000 + nano / 1000000;
}

static inline FS_PPS_LabelResult_t FS_PPS_Label(int64_t pvtUtcMs, uint64_t pvtTicks,
		uint64_t edgeTicks, uint32_t *towMS, uint16_t *week)
{
	int64_t ageUs = (int64_t) (edgeTicks - pvtTicks);
	int64_t estMs, sec, offMs;

	if ((ageUs > PPS_PVT_MAX_AGE_US) || (ageUs < -PPS_PVT_MAX_AGE_US))
	{
		return PPS_LABEL_STALE;
	}

	estMs = pvtUtcMs + ageUs / 1000;
	sec = (estMs + 500) / 1000;
	offMs = estMs - sec * 1000;

	if ((offMs > PPS_MAX_LATE_MS) || (offMs < -PPS_MAX_EARLY_MS))
	{
		return PPS_LABEL_OFF_GRID;
	}

	*week = (uint16_t) (sec / PPS_SECONDS_PER_WEEK);
	*towMS = (uint32_t) ((sec % PPS_SECONDS_PER_WEEK) * 1000);

	return PPS_LABEL_OK;
}

/* Time pulse locked: one of the last two TIM-TP messages (tpCount received
 * so far, newest first) was parsed before the edge, recently enough. Two are
 * kept because the next TIM-TP may be parsed before this edge is labelled. */
static inline bool FS_PPS_Locked(uint32_t tpCount, const uint64_t tpTicks[2], uint64_t edgeTicks)
{
	for (uint32_t i = 0; (i < 2) && (i < tpCount); i++)
	{
		int64_t ageUs = (int64_t) (edgeTicks - tpTicks[i]);
		if ((ageUs >= 0) && (ageUs <= PPS_TP_MAX_AGE_US)) return true;
	}
	return false;
}

/* Label consistent with the previous labelled edge (catches phase jumps) */
static inline bool FS_PPS_Consistent(int64_t prevUtcMs, uint64_t prevTicks,
		int64_t utcMs, uint64_t edgeTicks)
{
	int64_t labelUs = (utcMs - prevUtcMs) * 1000;
	int64_t errUs = (int64_t) (edgeTicks - prevTicks) - labelUs;
	int64_t tolUs = PPS_CHAIN_TOL_US + (labelUs > 0 ? labelUs : -labelUs) / 1000000 * PPS_CHAIN_TOL_PPM;

	return (labelUs > 0) && (errUs <= tolUs) && (errUs >= -tolUs);
}

#endif /* PPS_LABEL_H_ */
