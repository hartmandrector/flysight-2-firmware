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

#ifndef ATT_BLE_H_
#define ATT_BLE_H_

#include <stdint.h>
#include "attitude.h"

/* ------------------------------------------------------------------ */
/* Packet layout control                                              */
/* ------------------------------------------------------------------ */
#define ATT_BLE_MAX_LEN            13u

/* Bit-layout of mask byte (MSB first) */
#define ATT_BLE_BIT_TIME           0x80u
#define ATT_BLE_BIT_QUATERNION     0x40u

/* Default mask: all fields enabled */
#define ATT_BLE_DEFAULT_MASK       0xC0u

/* ------------------------------------------------------------------ */
/* Public API                                                         */
/* ------------------------------------------------------------------ */
void     ATT_BLE_Init(void);
uint8_t  ATT_BLE_GetMask(void);
void     ATT_BLE_SetMask(uint8_t mask);
uint16_t ATT_BLE_GetDivider(void);
void     ATT_BLE_SetDivider(uint16_t divider);
uint8_t  ATT_BLE_Build(const FS_Attitude_Data_t *src, uint8_t *dst);

#endif /* ATT_BLE_H_ */
