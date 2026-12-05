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

#include <string.h>

#include "att_ble.h"

static uint8_t  s_mask = ATT_BLE_DEFAULT_MASK;
static uint16_t s_divider = 1u;  /* 1 = every output, 2 = every 2nd output, etc. */

void ATT_BLE_Init(void)
{
    s_mask    = ATT_BLE_DEFAULT_MASK;
    s_divider = 1u;
}

uint8_t ATT_BLE_GetMask(void)
{
    return s_mask;
}

void ATT_BLE_SetMask(uint8_t mask)
{
    s_mask = mask;
}

uint16_t ATT_BLE_GetDivider(void)
{
    return s_divider;
}

void ATT_BLE_SetDivider(uint16_t divider)
{
    if (divider == 0) divider = 1;  /* Minimum divider is 1 */
    s_divider = divider;
}

uint8_t ATT_BLE_Build(const FS_Attitude_Data_t *src, uint8_t *dst)
{
    uint8_t *p = dst;
    uint32_t time_ms;

    *p++ = s_mask;                                          /* byte 0 : mask        */

    if (s_mask & ATT_BLE_BIT_TIME) {                        /* time (ms)            */
        time_ms = (uint32_t)(src->time / 1000ULL);
        memcpy(p, &time_ms, sizeof(time_ms));             p += sizeof(time_ms);
    }

    if (s_mask & ATT_BLE_BIT_QUATERNION) {                  /* q w,x,y,z * 10000    */
        for (int i = 0; i < 4; i++) {
            /* $ATT keeps * 100000; round to * 10000 for the packet */
            const int32_t v = src->q[i];
            const int16_t q = (int16_t)((v >= 0) ? (v + 5) / 10 : (v - 5) / 10);
            memcpy(p, &q, sizeof(q));                     p += sizeof(q);
        }
    }

    return (uint8_t)(p - dst);                              /* total payload length */
}
