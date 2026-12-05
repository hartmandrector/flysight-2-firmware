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

#ifndef ATTITUDE_H_
#define ATTITUDE_H_

#include <stdint.h>

#include "gnss.h"
#include "imu.h"

/* One $ATT record: body-to-NWU attitude at the time of an IMU sample. */
typedef struct
{
	uint64_t time;   // Sensor time of the IMU sample (us)
	int32_t  q[4];   // Quaternion w, x, y, z * 100000
} FS_Attitude_Data_t;

void FS_Attitude_Start(void);
void FS_Attitude_Stop(void);

/* Producers. PushImu is called from the IMU DMA-complete ISR; PushGnss from
 * the GNSS task (after a complete NAV-PVT/VELNED epoch). */
void FS_Attitude_PushImu(const FS_IMU_Data_t *imu);
void FS_Attitude_PushGnss(const FS_GNSS_Data_t *gnss);

/* Called for each attitude output (weak; implemented by the mode controller). */
void FS_Attitude_DataReady_Callback(const FS_Attitude_Data_t *att);

#endif /* ATTITUDE_H_ */
