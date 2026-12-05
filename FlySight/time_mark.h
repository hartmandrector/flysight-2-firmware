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

#ifndef TIME_MARK_H_
#define TIME_MARK_H_

#include <stdint.h>

/* One $TMRK record: an EXTINT edge raised by the MCU, timestamped by both the
 * sensor clock and the GNSS receiver (UBX-TIM-TM2). See Docs/TIME-SYNC.md,
 * Part A. */
typedef struct
{
	uint64_t time;      // Sensor time of the rising edge     (us)
	uint32_t towMS;     // Receiver time of week of the edge  (ms)
	uint32_t towSubNS;  // Sub-millisecond part of towMS      (ns)
	uint16_t week;      // Receiver week number
	uint16_t count;     // TIM-TM2 rising edge counter
	uint32_t accEst;    // TIM-TM2 accuracy estimate          (ns)
	uint8_t  flags;     // TIM-TM2 flags
} FS_TimeMark_Data_t;

void FS_TimeMark_Start(void);
void FS_TimeMark_Stop(void);

#endif /* TIME_MARK_H_ */
