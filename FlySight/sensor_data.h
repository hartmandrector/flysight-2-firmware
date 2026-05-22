/***************************************************************************
**                                                                        **
**  FlySight 2 firmware                                                   **
**  Copyright 2025 Bionic Avionics Inc.                                   **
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

#ifndef SENSOR_DATA_H_
#define SENSOR_DATA_H_

#include <stdint.h>

// --- Sensor Data (SD) Control Point Command Opcodes (Owned by this module) ---
#define SD_CMD_SET_GNSS_BLE_MASK   0x01 // Payload: [new_mask (1 byte)]
#define SD_CMD_GET_GNSS_BLE_MASK   0x02 // Payload: (none)
                                        // Response Data: [current_mask (1 byte)]
#define SD_CMD_SET_BLE_DIVIDER     0x10 // Payload: [sensor_id (1 byte)] [divider_low (1 byte)] [divider_high (1 byte)]
                                        // sensor_id: 0=Baro, 1=Hum, 2=Accel, 3=Gyro, 4=Mag
                                        // divider: 1-65535 (little-endian uint16_t, 0 reserved for auto)
#define SD_CMD_GET_BLE_DIVIDER     0x11 // Payload: [sensor_id (1 byte)]
                                        // Response Data: [sensor_id (1 byte)] [divider_low (1 byte)] [divider_high (1 byte)]
#define SD_CMD_SET_GNSS_MODEL      0x12 // Payload: [model (1 byte)]
                                        // model: 0,2,3,4,5,6,7,8 (u-blox dynModel)
#define SD_CMD_SET_GNSS_RATE       0x13 // Payload: [rate_low (1 byte)] [rate_high (1 byte)]
                                        // rate: 40-1000 ms (little-endian uint16_t)

// --- Current-config single-packet queries (replace old multi-packet 0x30) ---
#define SD_CMD_GET_SENSOR_ODRS     0x31 // Payload: (none)
                                        // Response data (10 bytes): per-sensor ODR index + source
                                        //   [baro_idx][baro_src][hum_idx][hum_src]
                                        //   [accel_idx][accel_src][gyro_idx][gyro_src]
                                        //   [mag_idx][mag_src]
#define SD_CMD_GET_RATES           0x32 // Payload: (none)
                                        // Response data (11 bytes): GNSS rate + AL rate + al_enabled
                                        //   [gnss_req(u16 LE)][gnss_eff(u16 LE)][gnss_src]
                                        //   [al_req(u16 LE)][al_eff(u16 LE)][al_src]
                                        //   [al_enabled]
#define SD_CMD_GET_BLE_BUDGET      0x33 // Payload: (none)
                                        // Response data (17 bytes): BLE bandwidth summary + warnings
                                        //   [est_bps(u32 LE)][sensor_bps(u32 LE)][al_bps(u32 LE)]
                                        //   [budget_ok][warning_flags(u32 LE)]
#define SD_CMD_GET_MAG_CAL         0x34 // Payload: (none)
                                        // Response data (7 bytes): hard-iron calibration + quality
                                        //   [hx(i16 LE)][hy(i16 LE)][hz(i16 LE)][quality]
                                        //   Hard iron in milligauss, ENU body frame
                                        //   quality: 0=UNKNOWN, 1=POOR, 2=OK, 3=GOOD
                                        //   Hard iron values are zero when quality == UNKNOWN

// Fusion AHRS magnetometer calibration (runtime override)
#define SD_CMD_SET_FUSION_MAG_HARD 0x20 // Payload: [x_lsb x_msb y_lsb y_msb z_lsb z_msb] (3 × int16_t milligauss, little-endian)
#define SD_CMD_SET_FUSION_MAG_SOFT 0x21 // Payload: [m0_lsb ...m0_msb m1... m8_msb] (9 × int32_t scaled by 1000000, little-endian)
#define SD_CMD_RESET_MAG_CAL       0x22 // Payload: (none) — clears hard iron, deletes MAGCAL.BIN, restarts calibration
// ... other future SD specific commands, e.g., for enabling/disabling other sensor streams over BLE ...

/**
 * @brief Handles commands written to the Sensor Data (SD) Control Point characteristic.
 *
 * @param payload Pointer to the incoming command payload (first byte is cmd_opcode).
 * @param length Length of the payload.
 * @param conn_handle Connection handle (currently unused by this handler but passed for consistency).
 * @param notification_enabled_flag Flag indicating if notifications are enabled for the SD Control Point.
 */
void SensorData_Handle_SD_ControlPointWrite(const uint8_t *payload, uint8_t length,
                                            uint16_t conn_handle, uint8_t notification_enabled_flag);

/**
 * @brief Initializes the Sensor Data service module.
 */
void SensorData_Init(void); // If any specific init is needed for this service layer

#endif /* SENSOR_DATA_H_ */
