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
 * Time marks (Docs/TIME-SYNC.md, Part A).
 *
 * Once per period the MCU raises GNSS_EXTINT, reading the sensor clock just
 * before and after with interrupts disabled. The receiver timestamps the same
 * rising edge and reports it in UBX-TIM-TM2. Both clocks therefore describe
 * one physical edge, independent of interrupt or message latency.
 *
 * Only one mark is outstanding at a time. A TIM-TM2 report is paired with it
 * only if its rising-edge counter advanced by exactly the number of marks
 * raised since the last paired mark; otherwise the record is skipped and the
 * counter base resynchronized, so a doubtful pair is dropped, never logged.
 */

#include <stdbool.h>

#include "main.h"
#include "app_common.h"
#include "gnss.h"
#include "log.h"
#include "sensor_time.h"
#include "time_mark.h"

#define TIME_MARK_MSEC       1000
#define TIME_MARK_TICKS      (TIME_MARK_MSEC*1000/CFG_TS_TICK_VAL)
#define TIME_MARK_TIMEOUT    2       // Timer periods to wait for TIM-TM2

#define TM2_FLAG_TIME_VALID  0x40
#define TM2_FLAG_NEW_RISING  0x80

static uint8_t timer_id;
static bool running = false;

// Shared between the timer (RTC wakeup ISR) and the TIM-TM2 callback (task)
static volatile bool outstanding;
static volatile bool pinHigh;
static uint64_t markTicks;
static uint16_t markSeq;         // Sequence number of the next mark
static uint16_t outstandingSeq;  // Sequence number of the outstanding mark
static uint32_t waitPeriods;

// Pairing state (task context only)
static bool     havePair;
static uint16_t lastSeq;
static uint16_t lastCount;

static uint32_t marksRaised;
static uint32_t marksLogged;
static uint32_t marksTimedOut;
static uint32_t marksNoTime;
static uint32_t marksMismatch;
static uint32_t reportsUnexpected;
static uint32_t maxRaiseUs;

static void FS_TimeMark_LowerPin(void)
{
	GNSS_EXTINT_GPIO_Port->BRR = GNSS_EXTINT_Pin;
	pinHigh = false;
}

static void FS_TimeMark_Timer(void)
{
	uint32_t primask_bit;
	uint64_t t0, t1;

	if (outstanding)
	{
		if (++waitPeriods >= TIME_MARK_TIMEOUT)
		{
			// No TIM-TM2 (e.g. no valid time yet); retry next period
			FS_TimeMark_LowerPin();
			outstanding = false;
			++marksTimedOut;
		}
		return;
	}

	if (pinHigh)
	{
		// Need a falling edge before the next rising edge
		FS_TimeMark_LowerPin();
		return;
	}

	primask_bit = __get_PRIMASK();
	__disable_irq();
	t0 = FS_SensorTime_GetTicks();
	GNSS_EXTINT_GPIO_Port->BSRR = GNSS_EXTINT_Pin;
	t1 = FS_SensorTime_GetTicks();
	__set_PRIMASK(primask_bit);

	markTicks = t0;
	pinHigh = true;
	outstandingSeq = markSeq++;
	waitPeriods = 0;
	outstanding = true;

	++marksRaised;
	maxRaiseUs = MAX(maxRaiseUs, (uint32_t) (t1 - t0));
}

static void FS_TimeMark_IntReady(void)
{
	const FS_GNSS_Int_t *tm2 = FS_GNSS_GetInt();
	FS_TimeMark_Data_t rec;
	uint32_t primask_bit;
	bool hadMark;
	uint16_t seq;
	uint64_t ticks;

	if (!(tm2->flags & TM2_FLAG_NEW_RISING))
	{
		return;
	}

	primask_bit = __get_PRIMASK();
	__disable_irq();
	hadMark = outstanding;
	seq = outstandingSeq;
	ticks = markTicks;
	outstanding = false;
	FS_TimeMark_LowerPin();
	__set_PRIMASK(primask_bit);

	if (!hadMark)
	{
		++reportsUnexpected;
		return;
	}

	if (havePair && ((uint16_t) (tm2->count - lastCount) != (uint16_t) (seq - lastSeq)))
	{
		++marksMismatch;
		lastSeq = seq;
		lastCount = tm2->count;
		return;
	}

	havePair = true;
	lastSeq = seq;
	lastCount = tm2->count;

	if (!(tm2->flags & TM2_FLAG_TIME_VALID))
	{
		++marksNoTime;
		return;
	}

	rec.time = ticks;
	rec.towMS = tm2->towMS;
	rec.towSubNS = tm2->towSubNS;
	rec.week = tm2->week;
	rec.count = tm2->count;
	rec.accEst = tm2->accEst;
	rec.flags = tm2->flags;

	FS_Log_WriteTimeMark(&rec);
	++marksLogged;
}

void FS_TimeMark_Start(void)
{
	FS_TimeMark_LowerPin();

	outstanding = false;
	markSeq = 0;
	waitPeriods = 0;
	havePair = false;

	marksRaised = 0;
	marksLogged = 0;
	marksTimedOut = 0;
	marksNoTime = 0;
	marksMismatch = 0;
	reportsUnexpected = 0;
	maxRaiseUs = 0;

	FS_GNSS_IntReady_SetCallback(FS_TimeMark_IntReady);

	HW_TS_Create(CFG_TIM_PROC_ID_ISR, &timer_id, hw_ts_Repeated, FS_TimeMark_Timer);
	HW_TS_Start(timer_id, TIME_MARK_TICKS);

	running = true;
}

void FS_TimeMark_Stop(void)
{
	if (!running) return;
	running = false;

	HW_TS_Delete(timer_id);
	FS_GNSS_IntReady_SetCallback(NULL);
	FS_TimeMark_LowerPin();
	outstanding = false;

	FS_Log_WriteEvent("----------");
	FS_Log_WriteEvent("%lu/%lu time marks logged", marksLogged, marksRaised);
	FS_Log_WriteEvent("%lu time marks timed out", marksTimedOut);
	FS_Log_WriteEvent("%lu time marks without valid receiver time", marksNoTime);
	FS_Log_WriteEvent("%lu time marks skipped: counter mismatch", marksMismatch);
	FS_Log_WriteEvent("%lu unexpected TIM-TM2 rising edge reports", reportsUnexpected);
	FS_Log_WriteEvent("%lu us maximum time to raise a time mark", maxRaiseUs);
}
