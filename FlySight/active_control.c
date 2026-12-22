/***************************************************************************
**                                                                        **
**  FlySight 2 firmware                                                   **
**  Copyright 2023 Bionic Avionics Inc.                                   **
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

#include <stdbool.h>

#include "main.h"
#include "activelook.h"
#include "app_common.h"
#include "audio_control.h"
#include "baro.h"
#include "charge.h"
#include "config.h"
#include "custom_app.h"
#include "gnss.h"
#include "hum.h"
#include "imu.h"
#include "led.h"
#include "log.h"
#include "mag.h"
#include "state.h"
#include "rtc_util.h"
#include "time.h"
#include "vbat.h"
#include "baro_ble.h"
#include "hum_ble.h"
#include "accel_ble.h"
#include "gyro_ble.h"
#include "mag_ble.h"
#include "fusion_integration.h"
#include "mag_cal.h"
#include "sensor_time.h"
#include "stm32_seq.h"

#define LED_BLINK_MSEC      900
#define LED_BLINK_TICKS     (LED_BLINK_MSEC*1000/CFG_TS_TICK_VAL)

static uint8_t led_timer_id;

static volatile bool hasFix;
static volatile bool rtcUpdated;

static volatile enum {
	FS_CONTROL_INACTIVE = 0,
	FS_CONTROL_ACTIVE
} state = FS_CONTROL_INACTIVE;

static FS_GNSS_Time_t savedTime;

/* IMU samples handed from the SPI DMA ISR to the processing task, so
 * MotionFX (up to ~2 ms per update) doesn't run at interrupt priority 1.
 * Single producer (ISR), single consumer (task). */
#define IMU_QUEUE_LEN      32
#define IMU_TASK_BATCH     8

static FS_IMU_Data_t     imuQueue[IMU_QUEUE_LEN];
static volatile uint32_t imuQueueWr, imuQueueRd;
static volatile uint32_t imuQueueOverflow;
static uint32_t          imuQueueMax;
static uint32_t          imuTaskMaxUs;

static void FS_ActiveControl_ImuTask(void);
static void FS_ActiveControl_ProcessImu(FS_IMU_Data_t *sample);

void FS_ActiveControl_DataReady_Callback(void);
void FS_ActiveControl_TimeReady_Callback(bool validTime);
void FS_ActiveControl_RawReady_Callback(void);

static void FS_ActiveControl_LED_Timer(void)
{
	// Turn on LED
	FS_LED_On();
}

void FS_ActiveControl_Init(void)
{
	// Set callback functions
	FS_GNSS_DataReady_SetCallback(FS_ActiveControl_DataReady_Callback);
	FS_GNSS_TimeReady_SetCallback(FS_ActiveControl_TimeReady_Callback);
	FS_GNSS_RawReady_SetCallback(FS_ActiveControl_RawReady_Callback);
	FS_GNSS_IntReady_SetCallback(NULL);

	// Initialize LEDs
	FS_LED_SetColour(FS_LED_GREEN);
	FS_LED_On();

	// Enable charging
	FS_Charge_SetCurrent(FS_State_Get()->charge_current);

	// Initialize LED timer
	HW_TS_Create(CFG_TIM_PROC_ID_ISR, &led_timer_id, hw_ts_SingleShot, FS_ActiveControl_LED_Timer);

	// Initialize state
	hasFix = false;
	rtcUpdated = false;
	state = FS_CONTROL_ACTIVE;

	// Initialize saved GNSS time
	memset(&savedTime, 0, sizeof(FS_GNSS_Time_t));

	// IMU processing task (registered before samples can arrive)
	imuQueueWr = imuQueueRd = 0;
	imuQueueOverflow = 0;
	imuQueueMax = 0;
	imuTaskMaxUs = 0;
	UTIL_SEQ_RegTask(1<<CFG_TASK_FS_IMU_PROCESS_ID, UTIL_SEQ_RFU, FS_ActiveControl_ImuTask);
	
	// Initialize BLE sensor modules
	BARO_BLE_Init();
	HUM_BLE_Init();
	ACCEL_BLE_Init();
	GYRO_BLE_Init();
	MAG_BLE_Init();
}

void FS_ActiveControl_StartFusion(void)
{
	// Must run after the configuration has been read: FS_Fusion_Init latches
	// Enable_Fusion. Called earlier, a freshly reset device saw the zeroed
	// config, left fusion disabled, and logged all-zero quaternions.
	FS_Fusion_Init();

	// Start sensor fusion before MagCal so that MotionFX_setKnobs (called
	// inside FS_Fusion_Start) cannot clobber the MotionFX MagCal global
	// state that MagCal_Init / MagCal_StartAlgorithm writes next.
	FS_Fusion_Start();

	// Initialize magnetometer hard iron calibration (must run AFTER
	// FS_Fusion_Start so MagCal_StartAlgorithm runs last and its
	// state+0x48=1 / MotionFX_MagCal_init settings are not overwritten).
	MagCal_Init();
}

void FS_ActiveControl_DeInit(void)
{
	// Update state
	state = FS_CONTROL_INACTIVE;

	FS_Log_WriteEvent("----------");
	FS_Log_WriteEvent("%lu IMU samples dropped: processing queue full", imuQueueOverflow);
	FS_Log_WriteEvent("%lu/%u slots used in IMU processing queue", imuQueueMax, IMU_QUEUE_LEN);
	FS_Log_WriteEvent("%lu us maximum time spent in IMU processing task", imuTaskMaxUs);

	FS_Log_WriteEvent("----------");
	MagCal_LogSummary();

	// Stop sensor fusion
	FS_Fusion_Stop();

	// Delete timer
	HW_TS_Delete(led_timer_id);

	// Disable charging
	FS_Charge_SetCurrent(FS_CHARGE_DISABLE);

	// Turn off LEDs
	FS_LED_Off();

	// Clear callback functions
	FS_GNSS_DataReady_SetCallback(NULL);
	FS_GNSS_TimeReady_SetCallback(NULL);
	FS_GNSS_RawReady_SetCallback(NULL);
	FS_GNSS_IntReady_SetCallback(NULL);
}

void FS_Baro_DataReady_Callback(void)
{
	const FS_Baro_Data_t *data = FS_Baro_GetData();

	if (state != FS_CONTROL_ACTIVE) return;

	if (FS_Config_Get()->enable_logging)
	{
		// Save to log file
		FS_Log_WriteBaroData(data);
	}

	// Update BLE characteristic
	Custom_BARO_Update(data);
}

void FS_Hum_DataReady_Callback(void)
{
	const FS_Hum_Data_t *data = FS_Hum_GetData();
	
	if (state != FS_CONTROL_ACTIVE) return;

	if (FS_Config_Get()->enable_logging)
	{
		// Save to log file
		FS_Log_WriteHumData(data);
	}
	
	// Update BLE characteristic
	Custom_HUM_Update(data);
}

void FS_Mag_DataReady_Callback(void)
{
	const FS_Mag_Data_t *data = FS_Mag_GetData();

	if (state != FS_CONTROL_ACTIVE) return;

	if (FS_Config_Get()->enable_logging)
	{
		// Save to log file
		FS_Log_WriteMagData(data);
	}
	
	// Update magnetometer hard iron calibration (raw sensor-frame values)
	MagCal_Update(data->x, data->y, data->z);

	// Update sensor fusion
	FS_Fusion_UpdateMag(data->x, data->y, data->z);

	// Update BLE characteristic
	Custom_MAG_Update(data);
}

void FS_ActiveControl_DataReady_Callback(void)
{
	const FS_GNSS_Data_t *data = FS_GNSS_GetData();

	if (state != FS_CONTROL_ACTIVE) return;

	if (FS_Config_Get()->enable_audio)
	{
		// Update audio
		FS_AudioControl_UpdateGNSS(data);
	}

	if (FS_Config_Get()->al_mode != 0)
	{
		// Update ActiveLook measurement filters
		FS_ActiveLook_UpdateGNSS(data);
	}

	if (FS_Config_Get()->enable_logging)
	{
		// Save to log file
		FS_Log_WriteGNSSData(data);
	}

	// Update BLE characteristic
	Custom_GNSS_Update(data);

	hasFix = (data->gpsFix == 3);
}

void FS_ActiveControl_TimeReady_Callback(bool validTime)
{
	const FS_GNSS_Time_t *gnssTime;

	if (state != FS_CONTROL_ACTIVE) return;

	if (hasFix)
	{
		// Turn off LED
		FS_LED_Off();
		HW_TS_Start(led_timer_id, LED_BLINK_TICKS);
	}

	if (validTime)
	{
		gnssTime = FS_GNSS_GetTime();

		if (FS_Config_Get()->enable_logging)
		{
			// Save to log file
			FS_Log_WriteGNSSTime(gnssTime);
		}

		// Update saved GNSS time
		memcpy(&savedTime, gnssTime, sizeof(FS_GNSS_Time_t));

		// Set RTC on first valid time with 3D fix
		if (hasFix && !rtcUpdated)
		{
			FS_RTC_SetFromGNSS(&savedTime);
			rtcUpdated = true;
		}
	}
}

void FS_ActiveControl_RawReady_Callback(void)
{
	if (state != FS_CONTROL_ACTIVE) return;

	if (FS_Config_Get()->enable_logging)
	{
		// Save to log file
		FS_Log_WriteGNSSRaw(FS_GNSS_GetRaw());
	}
}

void FS_IMU_DataReady_Callback(void)
{
	uint32_t used;

	if (state != FS_CONTROL_ACTIVE) return;

	used = imuQueueWr - imuQueueRd;
	if (used >= IMU_QUEUE_LEN)
	{
		++imuQueueOverflow;
		return;
	}

	imuQueue[imuQueueWr % IMU_QUEUE_LEN] = *FS_IMU_GetData();
	++imuQueueWr;
	if (used + 1 > imuQueueMax) imuQueueMax = used + 1;

	UTIL_SEQ_SetTask(1<<CFG_TASK_FS_IMU_PROCESS_ID, CFG_SCH_PRIO_1);
}

static void FS_ActiveControl_ImuTask(void)
{
	const uint64_t start = FS_SensorTime_GetTicks();
	uint32_t n;

	for (n = 0; (n < IMU_TASK_BATCH) && (imuQueueRd != imuQueueWr); n++)
	{
		FS_IMU_Data_t imu_data = imuQueue[imuQueueRd % IMU_QUEUE_LEN];
		++imuQueueRd;

		if (state == FS_CONTROL_ACTIVE)
		{
			FS_ActiveControl_ProcessImu(&imu_data);
		}
	}

	// Yield between batches so other tasks keep running
	if (imuQueueRd != imuQueueWr)
	{
		UTIL_SEQ_SetTask(1<<CFG_TASK_FS_IMU_PROCESS_ID, CFG_SCH_PRIO_1);
	}

	const uint32_t us = (uint32_t) (FS_SensorTime_GetTicks() - start);
	if (us > imuTaskMaxUs) imuTaskMaxUs = us;
}

static void FS_ActiveControl_ProcessImu(FS_IMU_Data_t *sample)
{
	FS_IMU_Data_t imu_data = *sample;

	// Update sensor fusion (imu_data.time is in µs; function expects ms)
	FS_Fusion_UpdateIMU((uint32_t)(imu_data.time / 1000U),
	                    imu_data.wx, imu_data.wy, imu_data.wz,
	                    imu_data.ax, imu_data.ay, imu_data.az);

	// Get Fusion output and populate quaternion fields
	if (FS_Config_Get()->enable_fusion)
	{
		float q[4];
		FS_Fusion_GetQuaternion(q);
		
		imu_data.q_w = (int16_t)(q[0] * 10000.0f);
		imu_data.q_x = (int16_t)(q[1] * 10000.0f);
		imu_data.q_y = (int16_t)(q[2] * 10000.0f);
		imu_data.q_z = (int16_t)(q[3] * 10000.0f);
	}
	else
	{
		// No Fusion data, set quaternion to identity (w=1, x=y=z=0)
		imu_data.q_w = 10000;
		imu_data.q_x = 0;
		imu_data.q_y = 0;
		imu_data.q_z = 0;
	}

	// Save to log file (quaternion now populated)
	if (FS_Config_Get()->enable_logging)
	{
		FS_Log_WriteIMUData(&imu_data);
	}

	// Update BLE characteristics
	Custom_ACCEL_Update(&imu_data);
	Custom_GYRO_Update(&imu_data);
}

void FS_VBAT_ValueReady_Callback(void)
{
	if (state != FS_CONTROL_ACTIVE) return;

	const FS_VBAT_Data_t *vbat_data = FS_VBAT_GetData();

	// Save to log file
	FS_Log_WriteVBATData(vbat_data);

	// Update BLE characteristic
	Custom_VBAT_Update(vbat_data);
}

void FS_ActiveControl_SetHealthStatus(bool isSystemHealthy)
{
	if (state != FS_CONTROL_ACTIVE) return;

	// Set LED color based on system health from initialization
	FS_LED_SetColour(isSystemHealthy ? FS_LED_GREEN : FS_LED_RED);
}
