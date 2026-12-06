# FlySight 2 BLE Interface Developer Documentation

## Overview

This document describes the Bluetooth Low Energy (BLE) interface for the FlySight 2 device. This interface allows applications to interact with the FlySight 2 for file access (reading, writing, deleting files and directories), accessing real-time sensor data, and managing device state.

The interface utilizes standard BLE GATT services where applicable, but primarily relies on custom services for its core functionality. Familiarity with BLE concepts (GATT, Services, Characteristics, UUIDs, Notifications, Writes, Bonding, Security Modes) is recommended.

**Note:** This interface is under active development. Details may change in future firmware versions. This documentation reflects the current code in this repository's `develop` branch.

## Prerequisites

*   **Firmware:** A FlySight 2 unit running a recent firmware build from this repository's `develop` branch (or newer) is recommended to ensure compatibility with the features described here. Firmware updates can be performed via the [online tool](https://flysight.ca/firmware/?include_beta=true). Note that different hardware batches (B1-B5, identifiable via `flysight.txt` or serial number) require specific firmware builds.
*   **BLE Client:** A BLE central device (e.g., smartphone, computer) with a compatible BLE stack and application, supporting secure connections (pairing/bonding) and configurable MTU.

## Core Concepts

### Pairing, Bonding, and Security

FlySight 2 employs BLE security features (bonding and whitelisting) to prevent unauthorized access.

1.  **Pairing Request Mode:**
    *   To initiate pairing with a *new* central device, the FlySight 2 must be put into "Pairing Request Mode".
    *   **Activation:** While the unit is off (Idle Mode, LED is off), perform **two short presses** of the power button.
    *   **Indication:** The **green LED** will pulse slowly (2-second period).
    *   **Advertising:** In this mode, the FlySight advertises as "limited discoverable" and includes specific manufacturer data indicating pairing mode is active (`0xDB0901`, see Advertising section).
    *   **Duration:** Pairing request mode lasts for 30 seconds, or until a BLE connection is established, or until the button is pressed again (which cancels it and returns to Idle).
    *   **Functionality:** While in this mode, *any* central device can connect and initiate pairing/bonding. The whitelist filter is temporarily disabled.

2.  **Whitelisting (Filter Accept List):**
    *   FlySight 2 uses the BLE "filter accept list" (based on the bonded device list). Outside of Pairing Request Mode, it only accepts connections from devices on this list (i.e., devices it has previously bonded with).
    *   **Adding Devices:** When a central device successfully completes the bonding process initiated during Pairing Request Mode, its address/identity is added to the FlySight's internal bonded device list, effectively whitelisting it for future connections.
    *   **Storage:** The bonded device list (including security keys like IRK/ERK) is stored persistently in the FlySight 2's non-volatile memory.

3.  **Bonding Process:**
    *   **Initiation:** After connecting to a FlySight 2 in Pairing Request Mode, the central device *must* initiate bonding to establish a secure, encrypted link and be added to the whitelist.
    *   **Security:** FlySight 2 requests **Security Mode 1, Level 2** (Authenticated pairing with encryption, No MITM protection). It uses the **Just Works** association model (as it has NoInput/NoOutput capabilities).
    *   **Triggering Pairing:** Since the peripheral (FlySight) cannot force pairing, the central device must trigger it. A reliable method is to attempt to **read a secure characteristic** (e.g., `FT_Packet_In` UUID `00000002-8e22-4541-9d4c-21edae82ed19`) immediately after connecting. FlySight 2 requires encryption for accessing user data characteristics. This read attempt will fail with an "insufficient authentication/encryption" error from the FlySight's BLE stack, which typically prompts the central device's OS/BLE stack to initiate the pairing/bonding procedure (often showing a system dialog to the user like "Pair with FlySight?").
    *   **Completion:** Once pairing is complete, the central device should store the bonding information (keys) provided by the BLE stack for future use. The FlySight stores the central's identity.

4.  **Reconnecting:**
    *   Once a central device is bonded and whitelisted, it can reconnect to the FlySight 2 even when the FlySight is *not* in Pairing Request Mode (e.g., when the LED is off or solid green), provided the FlySight is advertising (typically in slow advertising mode).
    *   The connection attempt will use the stored security keys to establish an encrypted link automatically. No user interaction (like button presses on the FlySight) is needed for reconnection.

5.  **Resetting BLE Security:**
    *   **Purpose:** To clear existing bonds if connection issues arise or if the user wants to remove access for previously paired devices.
    *   **FlySight Side:**
        *   Connect the FlySight 2 via USB.
        *   Edit the `FLYSIGHT.TXT` file and set `Reset_BLE = 1`. Save the file.
        *   Eject and unplug the FlySight. The BLE bond list and keys (IRK/ERK) are cleared when the device restarts after unplugging. The `Reset_BLE` value will be automatically set back to `0` in `FLYSIGHT.TXT`.
        *   Alternatively, deleting `flysight.txt` entirely will cause it to be recreated with defaults, including `Reset_BLE = 1`, triggering a reset on the next boot.
    *   **Central Device Side:** Crucially, you must also **"forget" or "unpair"** the FlySight device in the central device's system Bluetooth settings. This clears the stored keys on the central side. Simply clearing app cache or restarting Bluetooth may not be sufficient.
    *   **Hardware Reset (10s Hold):** This forces a processor reset but does *not* clear the BLE bonding information on its own. It's useful for recovering from a stuck state but should be used *in conjunction* with the `Reset_BLE` flag method for a full security reset.

6.  **Connection Timeout & Ping:**
    *   **Timeout:** FlySight 2 implements a **30-second** inactivity timeout (`TIMEOUT_MSEC`). If no BLE *write* activity occurs on the `FT_Packet_In` characteristic for this duration, the FlySight will terminate the connection (disconnect reason `0x13`, Remote User Terminated Connection).
    *   **Keep-Alive:** To maintain a connection during periods of inactivity (e.g., user browsing files in the app, waiting between commands), the central application **must** send a command to the `FT_Packet_In` characteristic at least once every 30 seconds.
    *   **Ping Command:** A dedicated "ping" command (`0xfe`) can be used for this. Writing `0xfe` to `FT_Packet_In` resets the timer and elicits an ACK (`0xf1 fe`) response on `FT_Packet_Out`. A recommended interval is every 15 seconds.
    *   **Implicit Reset:** *Any* successful write to `FT_Packet_In` (including file transfer commands) also resets the 30-second timeout timer.

### Device States and BLE Availability

The FlySight 2's operational mode affects BLE service availability, primarily due to resource contention (SD card access). BLE connection itself is generally possible in most states if the device is whitelisted and advertising. The current device mode can be read (and indicated) via the `DS_Mode` characteristic in the `Device_State` service.

*   **Idle Mode (LED Off):** Default low-power state. BLE is active (slow advertising). Full BLE functionality (File Transfer, Real-time Data subscription, State Control) is available. This is the **required** mode for file system operations via BLE.
*   **Active Mode (Green LED):** GNSS active, logging, audio feedback. Entered via a ~1s power button press from Idle.
    *   Real-time data (`SD_GNSS_Measurement`) notifications are available if subscribed.
    *   **File Transfer (File_Transfer service) is UNAVAILABLE** due to potential SD card conflicts with logging. Commands will likely return NAK (`0xf0`).
*   **Config Selection Mode (Orange LED):** Entered via short press then long press from Idle. BLE connection may be possible, but file transfer is unavailable.
*   **USB Mode (Red/Green LED):** Mass Storage Device mode. BLE connection may be possible, but **File Transfer (File_Transfer service) is UNAVAILABLE** due to USB using the file system.
    *   BLE does not initiate USB attach/detach. Device State reset, firmware-install, and mode-control commands are rejected while USB mode is active.
*   **Firmware Update Mode (Orange LED when plugged in):** Bootloader mode. BLE is inactive.
*   **Pairing Request Mode (Pulsing Green LED):** Temporary mode (30s) entered via double-press from Idle. Allows connection from *any* device to initiate pairing. File transfer might be available after pairing is complete *within* this mode, but it's generally expected the app will proceed after pairing without extensive file ops immediately.
*   **Start Mode (Orange LED):** Special mode for synchronized start timing. Entered via a ~1s power button press from Idle if `Active_Mode` in `flysight.txt` is set to `1`.
    *   Real-time data (`SD_GNSS_Measurement`) notifications are available if subscribed.
    *   **File Transfer (File_Transfer service) is UNAVAILABLE.**
    *   Starter Pistol service (`SP_Control_Point`, `SP_Result`) is active.

### Advertising Details

*   **Modes:** Fast advertising (100ms interval for 30s after reset/button press), then Slow advertising (2.5s interval). Uses Limited Discoverable in Pairing Request Mode, Undirected Connectable otherwise.
*   **Address:** Uses Random Private Resolvable Addresses (RPA). Central devices should support RPAs. Issues were observed when a central tried using Random Static Address after pairing.
*   **Manufacturer Specific Data (Adv. Packet Payload):**
    *   Format: `[Length: 0x04] [Type: 0xFF] [Manuf. ID LSB: 0xDB] [Manuf. ID MSB: 0x09] [Status Byte: 0x00 or 0x01]`
    *   Manufacturer ID: `0x09DB` (Bionic Avionics Inc.)
    *   **Status Byte:**
        *   `0x00`: Normal operation (not in pairing request mode).
        *   `0x01`: **In Pairing Request Mode.**
    *   Use this data to filter scans specifically for FlySight 2 devices and identify those ready for initial pairing.

## BLE Services and Characteristics

### Control Point Protocol (Common for SD, SP, DS Control Points)

Control Point characteristics in the Sensor_Data, Starter_Pistol, and Device_State services follow a common request/response pattern.

*   **Request (Central to FlySight):**
    *   Write to the respective Control Point characteristic.
    *   Format: `[Command Opcode (uint8)] [Optional Parameters...]`
*   **Response (FlySight to Central):**
    *   Sent via an **Indication** on the same Control Point characteristic when the client has enabled indications and a response is expected.
    *   Device State terminal/mode commands may also be written blind. If indications are disabled and the command is accepted, FlySight schedules the requested action without sending a response.
    *   Format: `[Response ID (0xF0)] [Request Opcode (echoed)] [Status (uint8)] [Optional Response Data...]`
    *   **Status Codes (`CP_STATUS_*`):**
        *   `0x01`: Success (`CP_STATUS_SUCCESS`)
        *   `0x02`: Command Not Supported (`CP_STATUS_CMD_NOT_SUPPORTED`)
        *   `0x03`: Invalid Parameter (`CP_STATUS_INVALID_PARAMETER`)
        *   `0x04`: Operation Failed (`CP_STATUS_OPERATION_FAILED`)
        *   `0x05`: Operation Not Permitted (`CP_STATUS_OPERATION_NOT_PERMITTED`)
        *   `0x06`: Busy (`CP_STATUS_BUSY`)
        *   Other values: Error Unknown or specific error.
    *   Max length of `Optional Response Data` is 17 bytes (`MAX_CP_OPTIONAL_RESPONSE_DATA_LEN`).

### 1. File_Transfer Service

Provides serial-like file system operations. Requires bonding. File operations only functional in Idle Mode.

*   **Service UUID:** `00000000-cc7a-482a-984a-7f2ed5b3e58f`
*   **Characteristics:**

    *   **`FT_Packet_Out` (Transmit from FlySight)**
        *   UUID: `00000001-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Notify**
        *   Permissions: Encrypted Read/Write required for CCCD (Client Characteristic Configuration Descriptor) to enable notifications.
        *   Usage: Sends data packets (`0x10`), file info packets (`0x11`), and ACK/NAK responses (`0xf1`/`0xf0`, `0x12`) *from* FlySight *to* the central device via notifications. Central must enable notifications on this characteristic after connecting and bonding.
        *   Max Length: 244 bytes (`SizeFt_Packet_Out`) - Note: Effective length depends on negotiated MTU.

    *   **`FT_Packet_In` (Receive by FlySight)**
        *   UUID: `00000002-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **WriteWithoutResponse, Read**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Receives commands and file data *from* the central device *to* the FlySight.
            *   Uses WriteWithoutResponse for speed. Reliability via application-layer ACKs and GBN ARQ.
            *   Reading this characteristic can be used to trigger the pairing process after initial connection in Pairing Request Mode.
            *   *Any* write to this characteristic resets the 30s connection inactivity timer.
        *   Max Length: 244 bytes (`SizeFt_Packet_In`) - Note: Effective length depends on negotiated MTU.

#### File Transfer Command Protocol

Packets sent over `FT_Packet_In` (WriteWithoutResponse) and received via notifications on `FT_Packet_Out`.

**Packet Format:** `[Command Byte (uint8)] [Payload...]`

**Commands from Central to FlySight (Write to `FT_Packet_In`):**

| Opcode | Command Name         | Payload Format                                                        | Notes                                                                              |
| :----- | :------------------- | :-------------------------------------------------------------------- | :--------------------------------------------------------------------------------- |
| `0x01` | Delete File/Dir    | `Path (null-terminated string)`                                       |                                                                                    |
| `0x02` | Read File            | `Offset_multiplier (uint32_t), Stride_minus_1_multiplier (uint32_t), Path (null-terminated string)` | Opens file for reading. `Offset = Offset_multiplier * FRAME_LENGTH`. `Stride = (Stride_minus_1_multiplier + 1) * FRAME_LENGTH`. Path follows stride. |
| `0x03` | Write File (Open)    | `Path (null-terminated string)`                                       | Opens/Creates (overwrites) file for writing. FlySight will be ready to receive file data chunks via `0x10` command. |
| `0x04` | Create Directory     | `Path (null-terminated string)`                                       |                                                                                    |
| `0x05` | List Directory       | `Path (null-terminated string)`                                       |                                                                                    |
| `0x10` | File Data (Write Chunk)| `PacketCounter (uint8), DataBytes (...)`                              | Chunk of file data sent by Central to FS during write. Max data length = MTU - 3. Requires `0x12` ACK from FS. |
| `0x12` | ACK File Data Packet | `PacketCounter (uint8)`                                               | Acknowledges receipt of packet `0x10` (during read from FS).                       |
| `0xfe` | Ping                 | (None)                                                                | Keeps connection alive. Resets 30s timeout.                                        |
| `0xff` | Cancel Transfer      | (None)                                                                | Cancels ongoing Read/Write/List operation.                                         |

*Deprecated Commands (since ~v2024.09.29):*
*   `0x00`: Create File. Use Write File (`0x03` with path) instead; it now creates/overwrites. Sending `0x00` may return NAK.

**Responses/Data from FlySight to Central (Notify on `FT_Packet_Out`):**

| Opcode | Response Name         | Payload Format                                                            | Notes                                                                                    |
| :----- | :-------------------- | :------------------------------------------------------------------------ | :--------------------------------------------------------------------------------------- |
| `0x10` | File Data (Read Chunk)| `PacketCounter (uint8), DataBytes (...)`                                  | Chunk of file data sent by FS *to* Central during read. Max data length = MTU - 3. Zero-length data signals EOF. Requires `0x12` ACK from Central. |
| `0x11` | File Info             | `PacketCounter (uint8), Size (uint32_t), Date (uint16), Time (uint16), Attributes (uint8), Name (13 bytes, null-padded)` | One packet per dir entry. `Name[0]==0` signals end of list. Date/Time format per FATFS standard. |
| `0x12` | ACK File Data Packet  | `PacketCounter (uint8)`                                                   | Acknowledges receipt of packet `0x10` (during write to FS).                               |
| `0xf0` | NAK                   | `OriginalCommand (uint8)`                                                 | Command failed (e.g., file busy, not found, invalid).                                      |
| `0xf1` | ACK                   | `OriginalCommand (uint8)`                                                 | Command initiation successful (e.g., file opened, ping received, dir opened, delete OK). |

*(Note: All multi-byte integers are Little Endian unless specified otherwise. `FRAME_LENGTH` is 242 from `crs.c`)*

#### Go-Back-N ARQ for Reliable File Transfer

*   **Purpose:** Ensure reliable transfer over unreliable `WriteWithoutResponse` and `Notify`.
*   **Applies To:**
    *   Reading from FlySight: Central sends `0x02` (Read File), FlySight sends `0x10` (File Data Read Chunk) packets.
    *   Writing to FlySight: Central sends initial `0x03` (Write File Open), then Central sends `0x10` (File Data Write Chunk) packets.
*   **Window Size:** 8 packets (`FS_CRS_WINDOW_LENGTH`). The sender can send up to 8 data packets before needing an ACK for the first one.
*   **Packet Counter:** A **1-byte** counter included in each `0x10` data packet (both directions). Increments modulo 256 (wraps 0xff -> 0x00).
*   **Acknowledgement (`0x12`):** The **receiver** of `0x10` data packets sends an `0x12` ACK (containing the received packet's counter) back to the **sender** for *each* `0x10` data packet successfully received *in the expected sequence*.
*   **Timeout & Retransmission:**
    *   The **sender** of `0x10` data packets uses a timeout (`TX_TIMEOUT_MSEC` = 200ms for reads from FS; `RX_TIMEOUT_MSEC` = 10000ms for FS waiting for data from central during a write).
    *   If the sender doesn't receive the expected `0x12` ACK within its timeout, it assumes the data packet or its ACK was lost.
    *   It **goes back** and retransmits all packets starting from the first unacknowledged one.
    *   The receiver discards any duplicate or out-of-order packets based on the packet counter.
*   **End of Transfer:**
    *   **Reading from FS:** FlySight signals EOF by sending a final `0x10` data packet with a payload containing only the packet counter (data length of 1).
    *   **Writing to FS:** Central signals EOF by sending a final `0x10` data packet with a payload containing only the packet counter (data length of 1, indicating zero actual data bytes).
    *   The receiver still ACKs this final zero-data-length packet.
*   **Cancel:** Sending `0xff` to `FT_Packet_In` aborts the current transfer state on FlySight.

**Revised Flow (Writing to FlySight):**
1.  Central sends `0x03 [Path]` to `FT_Packet_In` to open/create the file.
2.  FlySight, if successful, sends `0xf1 03` (ACK) on `FT_Packet_Out`. FlySight is now ready to receive file data chunks.
3.  Central sends a window of `0x10 [PacketCounter] [DataBytes]` packets to `FT_Packet_In`.
4.  FlySight receives `0x10` packets. For each valid sequential packet, it writes data and sends `0x12 [PacketCounter]` ACK on `FT_Packet_Out`.
5.  Repeat until entire file is sent, ending with a `0x10 [PacketCounter]` (zero data bytes) packet.

### 2. Sensor_Data Service

Provides live GNSS and IMU data when FlySight is in Active Mode or Start Mode. Requires bonding.

Timestamp semantics:
- `SD_GNSS_Measurement` time uses GNSS `iTOW` (ms).
- Sensor stream time fields (`SD_BARO_Measurement`, `SD_HUM_Measurement`, `SD_ACCEL_Measurement`, `SD_GYRO_Measurement`, `SD_MAG_Measurement`) use the local monotonic sensor timer in milliseconds (uint32), derived from a microsecond counter started when Active Mode starts.
- Sensor stream timestamps are not UTC and not GNSS week/TOW.

*   **Service UUID:** `00000001-cc7a-482a-984a-7f2ed5b3e58f`
*   **Characteristics:**

    *   **`SD_GNSS_Measurement` (Position/Velocity/etc.)**
        *   UUID: `00000000-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams selected GNSS data fields. Updates at rate set in `config.txt` *only when FlySight is in Active Mode or Start Mode*. Central must enable notifications. Reading can trigger pairing. The specific fields included are controlled by a bitmask set via `SD_Control_Point`.
        *   Max Length: 44 bytes (`SizeSd_Gnss_Measurement`). Actual length depends on the fields enabled by the mask.
        *   **Data Format (Variable Length, Little Endian):**
            *   Byte 0: `current_mask` (uint8). A bitmask indicating which fields are *actually present* in this specific notification packet. This mask is a subset of or equal to the mask set by `SD_Control_Point`.
                *   `0x80` (`GNSS_BLE_BIT_TOW`): Time of Week included.
                *   `0x40` (`GNSS_BLE_BIT_WEEK`): Week Number included (Not yet implemented in firmware).
                *   `0x20` (`GNSS_BLE_BIT_POSITION`): Position (Lon, Lat, HAE) included.
                *   `0x10` (`GNSS_BLE_BIT_VELOCITY`): Velocity (VelN, VelE, VelD) included.
                *   `0x08` (`GNSS_BLE_BIT_ACCURACY`): Accuracy (HAcc, VAcc, SAcc) included.
                *   `0x04` (`GNSS_BLE_BIT_NUM_SV`): Number of Satellites included.
            *   **Following Bytes (order matters if present, based on `current_mask`):**
                *   If `GNSS_BLE_BIT_TOW` is set: `iTOW` (uint32_t). GNSS Time of Week (ms). (4 bytes)
                *   If `GNSS_BLE_BIT_WEEK` is set: (Data for week number - TBD)
                *   If `GNSS_BLE_BIT_POSITION` is set:
                    *   `Longitude` (int32_t). Degrees * 1e7. (4 bytes)
                    *   `Latitude` (int32_t). Degrees * 1e7. (4 bytes)
                    *   `hMSL` (int32_t). Height above Mean Sea Level (mm). (4 bytes)
                *   If `GNSS_BLE_BIT_VELOCITY` is set:
                    *   `velN` (int32_t). Velocity North (mm/s). (4 bytes)
                    *   `velE` (int32_t). Velocity East (mm/s). (4 bytes)
                    *   `velD` (int32_t). Velocity Down (mm/s). (4 bytes)
                *   If `GNSS_BLE_BIT_ACCURACY` is set:
                    *   `hAcc` (uint32_t). Horizontal Accuracy Estimate (mm). (4 bytes)
                    *   `vAcc` (uint32_t). Vertical Accuracy Estimate (mm). (4 bytes)
                    *   `sAcc` (uint32_t). Speed Accuracy Estimate (mm/s). (4 bytes)
                *   If `GNSS_BLE_BIT_NUM_SV` is set:
                    *   `numSV` (uint8_t). Number of satellites in solution. (1 byte)
        *   Default Mask: `0xB0` (iTOW, Position, Velocity).

    *   **`SD_Control_Point`**
        *   UUID: `00000006-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Write, Indicate**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Used to control sensor data streaming settings, including data field masks and BLE transmission dividers. Central enables indications if responses are desired.
        *   Max Length: 20 bytes (`SizeSd_Control_Point`). Variable length.
        *   **Write Operations (Central to FlySight):**
            *   Byte 0: Opcode
                *   `0x01` (`SD_CMD_SET_GNSS_BLE_MASK`): Set the data mask for `SD_GNSS_Measurement`.
                    *   Payload: `[new_mask (uint8)]`. (Total length: 2 bytes)
                *   `0x02` (`SD_CMD_GET_GNSS_BLE_MASK`): Request the current data mask.
                    *   Payload: (None). (Total length: 1 byte)
                *   `0x10` (`SD_CMD_SET_BLE_DIVIDER`): Set BLE transmission divider for a sensor (runtime override).
                    *   Payload: `[sensor_id (uint8)] [divider_low (uint8)] [divider_high (uint8)]`. (Total length: 4 bytes)
                    *   `sensor_id`: 0=Baro, 1=Humidity, 2=Accel, 3=Gyro, 4=Mag, 5=Attitude
                    *   `divider`: 1-65535 (little-endian uint16_t). Decimation factor: 1=every sample, 2=every 2nd sample, etc.
                    *   Note: Value 0 triggers auto-calculation using current sensor ODR and BLE budget limits. GPS divider is not configurable (use GNSS rate setting instead).
                    *   Changes are temporary until reboot. Use config.txt for persistent settings.
                *   `0x11` (`SD_CMD_GET_BLE_DIVIDER`): Request the current BLE transmission divider for a sensor.
                    *   Payload: `[sensor_id (uint8)]`. (Total length: 2 bytes)
                *   `0x12` (`SD_CMD_SET_GNSS_MODEL`): Set u-blox dynamic platform model at runtime.
                    *   Payload: `[model (uint8)]`. (Total length: 2 bytes)
                    *   Allowed values: 0 (Portable), 2 (Stationary), 3 (Pedestrian), 4 (Automotive), 5 (Sea), 6 (Airborne 1G), 7 (Airborne 2G), 8 (Airborne 4G).
                    *   Applied immediately via UBX-CFG-NAV5 with `mask=0x0001`. Not persisted to `config.txt`.
                *   `0x13` (`SD_CMD_SET_GNSS_RATE`): Set GNSS measurement interval at runtime.
                    *   Payload: `[rate_low (uint8)] [rate_high (uint8)]`. (Total length: 3 bytes)
                    *   `rate_ms`: 40-1000 ms (little-endian uint16_t).
                    *   Applied immediately via UBX-CFG-RATE. Not persisted to `config.txt`.
                *   `0x20`, `0x21`, `0x22`, `0x34`: **Retired** (MotionFX magnetometer calibration was removed). These opcodes return `CP_STATUS_CMD_NOT_SUPPORTED` and must not be reused.
                *   `0x31` (`SD_CMD_GET_SENSOR_ODRS`): Query the effective ODR index and configuration source for all five sensors (baro, humidity, accel, gyro, mag).
                    *   Payload: (none). (Total length: 1 byte)
                    *   Works in **any connected mode** (Idle, Active, or Start).
                *   `0x32` (`SD_CMD_GET_RATES`): Query the effective GNSS measurement rate, ActiveLook update rate, and AL enabled state.
                    *   Payload: (none). (Total length: 1 byte)
                    *   Works in **any connected mode**.
                *   `0x33` (`SD_CMD_GET_BLE_BUDGET`): Query the computed BLE bandwidth budget — estimated bytes/sec broken down by subsystem (GPS, sensors, ActiveLook), a budget-OK flag, and a bitmask of warning conditions.
                    *   Payload: (none). (Total length: 1 byte)
                    *   Works in **any connected mode**. Useful for verifying that the current ODR/divider/rate combination fits within the safe 1500 B/s BLE limit.
                    *   See [CURRENT_CONFIG_QUICK_REFERENCE.md](CURRENT_CONFIG_QUICK_REFERENCE.md) for full response layouts, ODR index tables, source values, warning flag definitions, and Python decode snippets.
        *   **Indication Responses (FlySight to Central, if indications enabled):**
            *   Format: `[0xF0 (CP_RESPONSE_ID)] [Request Opcode] [Status] [Optional Data]`
            *   For `SD_CMD_SET_GNSS_BLE_MASK (0x01)`:
                *   Success: `[0xF0] [0x01] [0x01 (CP_STATUS_SUCCESS)]`
                *   Invalid Param: `[0xF0] [0x01] [0x03 (CP_STATUS_INVALID_PARAMETER)]`
            *   For `SD_CMD_GET_GNSS_BLE_MASK (0x02)`:
                *   Success: `[0xF0] [0x02] [0x01 (CP_STATUS_SUCCESS)] [current_mask (uint8)]`
                *   Invalid Param: `[0xF0] [0x02] [0x03 (CP_STATUS_INVALID_PARAMETER)]`
            *   For `SD_CMD_SET_BLE_DIVIDER (0x10)`:
                *   Success: `[0xF0] [0x10] [0x01 (CP_STATUS_SUCCESS)]`
                *   Invalid Param: `[0xF0] [0x10] [0x03 (CP_STATUS_INVALID_PARAMETER)]` (invalid sensor_id or bandwidth validation failed)
            *   For `SD_CMD_GET_BLE_DIVIDER (0x11)`:
                *   Success: `[0xF0] [0x11] [0x01 (CP_STATUS_SUCCESS)] [sensor_id (uint8)] [divider_low (uint8)] [divider_high (uint8)]`
                *   Invalid Param: `[0xF0] [0x11] [0x03 (CP_STATUS_INVALID_PARAMETER)]` (invalid sensor_id)
            *   For `SD_CMD_SET_GNSS_MODEL (0x12)`:
                *   Success: `[0xF0] [0x12] [0x01 (CP_STATUS_SUCCESS)]`
                *   Invalid Param: `[0xF0] [0x12] [0x03 (CP_STATUS_INVALID_PARAMETER)]` (invalid model value)
                *   Operation Failed: `[0xF0] [0x12] [0x04 (CP_STATUS_OPERATION_FAILED)]` (GNSS command did not ACK)
            *   For `SD_CMD_SET_GNSS_RATE (0x13)`:
                *   Success: `[0xF0] [0x13] [0x01 (CP_STATUS_SUCCESS)]`
                *   Invalid Param: `[0xF0] [0x13] [0x03 (CP_STATUS_INVALID_PARAMETER)]` (rate outside 40-1000 ms)
                *   Operation Failed: `[0xF0] [0x13] [0x04 (CP_STATUS_OPERATION_FAILED)]` (GNSS command did not ACK)
            *   For `SD_CMD_GET_SENSOR_ODRS (0x31)`:
                *   Success: `[0xF0] [0x31] [0x01] [baro_idx] [baro_src] [hum_idx] [hum_src] [accel_idx] [accel_src] [gyro_idx] [gyro_src] [mag_idx] [mag_src]` (13 bytes total)
                *   Invalid Param: `[0xF0] [0x31] [0x03]` (non-empty payload)
            *   For `SD_CMD_GET_RATES (0x32)`:
                *   Success: `[0xF0] [0x32] [0x01] [gnss_req (u16 LE)] [gnss_eff (u16 LE)] [gnss_src] [al_req (u16 LE)] [al_eff (u16 LE)] [al_src] [al_enabled]` (14 bytes total)
                *   Invalid Param: `[0xF0] [0x32] [0x03]` (non-empty payload)
            *   For `SD_CMD_GET_BLE_BUDGET (0x33)`:
                *   Success: `[0xF0] [0x33] [0x01] [est_bps (u32 LE)] [sensor_bps (u32 LE)] [al_bps (u32 LE)] [budget_ok] [warning_flags (u32 LE)]` (20 bytes total)
                *   Invalid Param: `[0xF0] [0x33] [0x03]` (non-empty payload)
                *   See [CURRENT_CONFIG_QUICK_REFERENCE.md](CURRENT_CONFIG_QUICK_REFERENCE.md) for ODR index tables, source value meanings, warning flag bitmask, and Python decode examples.
            *   For unknown command:
                *   `[0xF0] [Received Opcode] [0x02 (CP_STATUS_CMD_NOT_SUPPORTED)]`

    *   **`SD_BARO_Measurement` (Barometric Pressure/Altitude)**
        *   UUID: `00000008-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams barometric sensor data. Updates only when FlySight is in Active Mode. Central must enable notifications.
        *   Max Length: 12 bytes (`SizeSd_Baro_Measurement`). Variable length.
        *   **Data Format (Little Endian):**
            *   Byte 0: `mask` (uint8). Bitmask indicating which fields are present.
                *   `0x80` (`BARO_BLE_BIT_TIME`): Timestamp included.
                *   `0x40` (`BARO_BLE_BIT_PRESSURE`): Pressure included.
                *   `0x20` (`BARO_BLE_BIT_TEMPERATURE`): Temperature included.
            *   If `BARO_BLE_BIT_TIME` set: `time` (uint32_t). Timestamp in ms. (4 bytes)
            *   If `BARO_BLE_BIT_PRESSURE` set: `pressure` (int32_t). Pressure in Pa * 100. (4 bytes)
            *   If `BARO_BLE_BIT_TEMPERATURE` set: `temperature` (int16_t). Temperature in 0.01°C. (2 bytes)

    *   **`SD_HUM_Measurement` (Humidity)**
        *   UUID: `0000000C-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams humidity sensor data. Updates only when FlySight is in Active Mode. Central must enable notifications.
        *   Max Length: 12 bytes (`SizeSd_Hum_Measurement`). Variable length.
        *   **Data Format (Little Endian):**
            *   Byte 0: `mask` (uint8). Bitmask indicating which fields are present.
                *   `0x80` (`HUM_BLE_BIT_TIME`): Timestamp included.
                *   `0x40` (`HUM_BLE_BIT_HUMIDITY`): Humidity included.
                *   `0x20` (`HUM_BLE_BIT_TEMPERATURE`): Temperature included.
            *   If `HUM_BLE_BIT_TIME` set: `time` (uint32_t). Timestamp in ms. (4 bytes)
            *   If `HUM_BLE_BIT_HUMIDITY` set: `humidity` (uint16_t). Relative humidity in 0.1%. (2 bytes)
            *   If `HUM_BLE_BIT_TEMPERATURE` set: `temperature` (int16_t). Temperature in 0.1°C. (2 bytes)
        *   Default Mask: `0xE0` (all fields enabled).

    *   **`SD_ACCEL_Measurement` (Accelerometer)**
        *   UUID: `00000009-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams accelerometer data from IMU. Updates only when FlySight is in Active Mode. Central must enable notifications. **Note:** Both accelerometer and gyroscope are read from the same IMU chip simultaneously, but transmitted as separate BLE characteristics with independent dividers.
        *   Max Length: 20 bytes (`SizeSd_Accel_Measurement`). Variable length.
        *   **Data Format (Little Endian):**
            *   Byte 0: `mask` (uint8). Bitmask indicating which fields are present.
                *   `0x80` (`ACCEL_BLE_BIT_TIME`): Timestamp included.
                *   `0x40` (`ACCEL_BLE_BIT_ACCEL`): Acceleration data included.
                *   `0x20` (`ACCEL_BLE_BIT_TEMPERATURE`): Temperature included.
            *   If `ACCEL_BLE_BIT_TIME` set: `time` (uint32_t). Timestamp in ms. (4 bytes)
            *   If `ACCEL_BLE_BIT_ACCEL` set:
                *   `ax` (int32_t). X-axis acceleration in g × 100000. (4 bytes)
                *   `ay` (int32_t). Y-axis acceleration in g × 100000. (4 bytes)
                *   `az` (int32_t). Z-axis acceleration in g × 100000. (4 bytes)
                *   **Note:** To convert to g: `accel_g = ax / 100000.0`. To convert to m/s²: `accel_ms2 = (ax / 100000.0) * 9.80665`.
            *   If `ACCEL_BLE_BIT_TEMPERATURE` set: `temperature` (int16_t). Temperature in 0.01°C. (2 bytes)
        *   Default Mask: `0xE0` (all fields enabled).
        *   **Transmission Order:** When IMU data is available, accelerometer packets are transmitted **first**, followed by gyroscope packets.

    *   **`SD_GYRO_Measurement` (Gyroscope)**
        *   UUID: `0000000A-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams gyroscope data from IMU. Updates only when FlySight is in Active Mode. Central must enable notifications. Attitude is streamed separately (see the attitude characteristic). **Note:** Both accelerometer and gyroscope are read from the same IMU chip simultaneously, but transmitted as separate BLE characteristics with independent dividers.
        *   Max Length: 20 bytes (`GYRO_BLE_MAX_LEN`). Variable length.
        *   **Data Format (Little Endian):**
            *   Byte 0: `mask` (uint8). Bitmask indicating which fields are present.
                *   `0x80` (`GYRO_BLE_BIT_TIME`): Timestamp included.
                *   `0x40` (`GYRO_BLE_BIT_GYRO`): Gyroscope data included.
                *   `0x20` (`GYRO_BLE_BIT_TEMPERATURE`): Temperature included.
                *   `0x10`: Reserved (was the quaternion; never set).
            *   If `GYRO_BLE_BIT_TIME` set: `time` (uint32_t). Timestamp in ms. (4 bytes)
            *   If `GYRO_BLE_BIT_GYRO` set:
                *   `wx` (int32_t). X-axis angular rate in deg/s × 1000 (millidegrees/sec). (4 bytes)
                *   `wy` (int32_t). Y-axis angular rate in deg/s × 1000 (millidegrees/sec). (4 bytes)
                *   `wz` (int32_t). Z-axis angular rate in deg/s × 1000 (millidegrees/sec). (4 bytes)
                *   **Note:** To convert to deg/s: `gyro_dps = wx / 1000.0`. To convert to rad/s: `gyro_rads = (wx / 1000.0) * (π / 180.0)`.
            *   If `GYRO_BLE_BIT_TEMPERATURE` set: `temperature` (int16_t). Temperature in 0.01°C. (2 bytes)
        *   Default Mask: `0xE0` (all fields enabled).
        *   **Transmission Order:** When IMU data is available, accelerometer packets are transmitted **first**, followed by gyroscope packets.

    *   **`SD_MAG_Measurement` (Magnetometer)**
        *   UUID: `0000000B-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams magnetometer data. Updates only when FlySight is in Active Mode. Central must enable notifications.
        *   Max Length: 14 bytes (`SizeSd_Mag_Measurement`). Variable length.
        *   **Data Format (Little Endian):**
            *   Byte 0: `mask` (uint8). Bitmask indicating which fields are present.
                *   `0x80` (`MAG_BLE_BIT_TIME`): Timestamp included.
                *   `0x40` (`MAG_BLE_BIT_MAG`): Magnetometer data included.
                *   `0x20` (`MAG_BLE_BIT_TEMPERATURE`): Temperature included.
            *   If `MAG_BLE_BIT_TIME` set: `time` (uint32_t). Timestamp in ms. (4 bytes)
            *   If `MAG_BLE_BIT_MAG` set:
                *   `mx` (int16_t). X-axis magnetic field in mGauss. (2 bytes)
                *   `my` (int16_t). Y-axis magnetic field in mGauss. (2 bytes)
                *   `mz` (int16_t). Z-axis magnetic field in mGauss. (2 bytes)
            *   If `MAG_BLE_BIT_TEMPERATURE` set: `temperature` (int16_t). Temperature in 0.1°C. (2 bytes)
        *   Default Mask: `0xE0` (all fields enabled).

    *   **`SD_ATT_Measurement` (Attitude)**
        *   UUID: `0000000D-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Notify**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Streams the on-device ESKF attitude (the same outputs as the `$ATT` records in SENSOR.CSV, at `Att_Rate` Hz divided by `BLE_Att_Divider`). Updates only in Active Mode with `Enable_Fusion: 1` and `Enable_IMU: 1`. With fusion off, no attitude packets are sent (unlike the old gyro-packet quaternion, which sent identity). A read returns the latest output.
        *   Max Length: 13 bytes (`SizeSd_Att_Measurement`). Variable length.
        *   **Data Format (Little Endian):**
            *   Byte 0: `mask` (uint8). Bitmask indicating which fields are present.
                *   `0x80` (`ATT_BLE_BIT_TIME`): Timestamp included.
                *   `0x40` (`ATT_BLE_BIT_QUATERNION`): Quaternion included.
            *   If `ATT_BLE_BIT_TIME` set: `time` (uint32_t). Sensor time in ms of the IMU sample the attitude belongs to: the same time base as the `time` field of the accel/gyro packets, so attitude can be matched to IMU samples. (4 bytes)
            *   If `ATT_BLE_BIT_QUATERNION` set: `q_w`, `q_x`, `q_y`, `q_z` (int16_t each). Quaternion component × 10000, rounded (`$ATT` keeps × 100000). Divide by 10000 and renormalize; `q` and `-q` are the same attitude. (8 bytes)
        *   **Frame:** `q` rotates body-frame vectors into the navigation frame: `v_nav = q ⊗ v_body ⊗ q*`. The navigation frame is **North-West-Up (NWU)**. The body frame is the IMU axes of `$IMU` and the accel/gyro packets. Identity (1, 0, 0, 0) means body x points North, y West and z Up.
            *   Example: lying flat, face up, with the light edge (+y) pointing North. Body x is then East, so q = (√½, 0, 0, −√½), a −90° yaw. In ENU this pose is identity. Identity in NWU is the same flat pose with the light edge pointing West.
        *   **Heading:**
            *   Until the ESKF aligns heading from GNSS, heading is relative: tilt (roll/pitch) is absolute, but yaw starts at an arbitrary value at power-on and drifts slowly with gyro bias. No magnetometer is used.
            *   Alignment needs about 20 s of real GNSS-measured acceleration, which in practice happens during the climb to exit or at exit.
            *   On alignment, yaw **steps once** to true heading. The step is logged in EVENT.CSV as "ESKF: heading aligned, rotated N deg".
            *   After 10 s without GNSS updates the filter falls back to relative heading. It can step again when it re-aligns.
            *   Clients that render a view (VR) should tolerate a single yaw step, or re-center on it.
        *   **Rate and bandwidth:**
            *   Outputs are produced at `Att_Rate` Hz (default 60) and decimated by the attitude divider (`sensor_id` 5).
            *   `BLE_Att_Divider: 0` (default) auto-calculates the divider within the shared ~1500 B/s budget, alongside the other sensors at 13 bytes per packet. With GNSS at high rates this can leave only a few Hz for attitude.
            *   For VR use, set `BLE_Att_Divider: 1` in config.txt or with `SD_CMD_SET_BLE_DIVIDER`. Use `SD_CMD_GET_BLE_DIVIDER` / `SD_CMD_GET_BLE_BUDGET` to confirm the result.
        *   Default Mask: `0xC0` (all fields enabled). Not configurable over BLE.
        *   **Migrating from the old gyro-packet quaternion** (firmware with MotionFX, `GYRO_BLE_BIT_QUATERNION` `0x10`):
            *   Subscribe to this characteristic instead of reading the quaternion from `SD_GYRO_Measurement`. The gyro packet no longer carries it, and its max length is now 20 bytes.
            *   The int16 × 10000 encoding is unchanged, and so is the body frame (IMU axes). The navigation frame changed from ENU to NWU.
            *   To keep ENU, pre-multiply by a +90° rotation about Up: `q_enu = (√½, 0, 0, √½) ⊗ q_nwu`.
            *   The heading reference changed from magnetic (MotionFX) to GNSS-aligned or relative, as described above.

### 3. Starter_Pistol Service

Used for synchronized start timing in specific scenarios (e.g., BASE race). Only active in Start Mode. Requires bonding.

*   **Service UUID:** `00000002-cc7a-482a-984a-7f2ed5b3e58f`
*   **Characteristics:**

    *   **`SP_Control_Point`**
        *   UUID: `00000003-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Write, Indicate**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Sends control commands to the start pistol feature. Indications provide feedback.
        *   Max Length: 20 bytes (`SizeSp_Control_Point`). Variable length.
        *   **Write Operations (Central to FlySight):**
            *   Byte 0: Opcode
                *   `0x01` (`SP_CMD_START_COUNTDOWN`): Initiate the start sequence (countdown and tone).
                    *   Payload: (None). (Total length: 1 byte)
                *   `0x02` (`SP_CMD_CANCEL_COUNTDOWN`): Cancel an ongoing start sequence.
                    *   Payload: (None). (Total length: 1 byte)
        *   **Indication Responses (FlySight to Central, if indications enabled):**
            *   Format: `[0xF0 (CP_RESPONSE_ID)] [Request Opcode] [Status]` (No optional data for these commands)
            *   For `SP_CMD_START_COUNTDOWN (0x01)`:
                *   Success: `[0xF0] [0x01] [0x01 (CP_STATUS_SUCCESS)]`
                *   Busy: `[0xF0] [0x01] [0x06 (CP_STATUS_BUSY)]`
                *   Not Permitted: `[0xF0] [0x01] [0x05 (CP_STATUS_OPERATION_NOT_PERMITTED)]`
                *   Invalid Param (if payload was not empty): `[0xF0] [0x01] [0x03 (CP_STATUS_INVALID_PARAMETER)]`
            *   For `SP_CMD_CANCEL_COUNTDOWN (0x02)`:
                *   Success: `[0xF0] [0x02] [0x01 (CP_STATUS_SUCCESS)]`
                *   Not Permitted: `[0xF0] [0x02] [0x05 (CP_STATUS_OPERATION_NOT_PERMITTED)]`
                *   Invalid Param (if payload was not empty): `[0xF0] [0x02] [0x03 (CP_STATUS_INVALID_PARAMETER)]`
            *   For unknown command:
                *   `[0xF0] [Received Opcode] [0x02 (CP_STATUS_CMD_NOT_SUPPORTED)]`

    *   **`SP_Result`**
        *   UUID: `00000004-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Indicate**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Provides results from the start pistol function (e.g., precise start time captured by GNSS EXTINT).
        *   Length: 9 bytes (`SizeSp_Result`). Data format (from `Custom_Start_Update`): `Year (u16), Month (u8), Day (u8), Hour (u8), Min (u8), Sec (u8), ms (u16)`. All Little Endian.

### 4. Device_State Service

Provides information about the device's current operational state and allows for state control. Requires bonding.

*   **Service UUID:** `00000003-cc7a-482a-984a-7f2ed5b3e58f`
*   **Characteristics:**

    *   **`DS_Mode`**
        *   UUID: `00000005-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Read, Indicate**
        *   Permissions: Encrypted Read required.
        *   Usage: Exposes the current operational mode of the FlySight 2. Central can read this or subscribe to indications to be informed of mode changes.
        *   Length: 1 byte (`SizeDs_Mode`).
        *   **Mode Values (corresponds to `FS_Mode_State_t` enum):**
            | Value | Mode Name        | Description                                     |
            | :---- | :--------------- | :---------------------------------------------- |
            | `0x00`| SLEEP            | Idle, low power. File access available.         |
            | `0x01`| ACTIVE           | GNSS logging, audio feedback. No file access.   |
            | `0x02`| CONFIG           | Configuration selection mode. No file access.   |
            | `0x03`| USB              | USB Mass Storage mode. No file access.          |
            | `0x04`| PAIRING          | BLE pairing request mode.                       |
            | `0x05`| START            | Starter pistol mode. No file access.            |

    *   **`DS_Control_Point`**
        *   UUID: `00000007-8e22-4541-9d4c-21edae82ed19`
        *   Properties: **Write, Indicate**
        *   Permissions: Encrypted Read/Write required.
        *   Usage: Device-state queries, reset/install requests, and mode requests. Central enables indications if it wants an accepted/rejected response. Terminal and mode requests do not require indications; they may be written blind.
        *   Max Length: 20 bytes (`SizeDs_Control_Point`). Variable length.
        *   **Write Operations (Central to FlySight):**
            *   `0x01` (`DS_CMD_GET_FW_VERSION`): Get firmware version string. Payload: none.
            *   `0x02` (`DS_CMD_REBOOT_DEVICE`): Gracefully return to sleep, then reset. Payload: none.
            *   `0x03` (`DS_CMD_GET_DEVICE_ID`): Get device ID. Payload: none.
            *   `0x04` (`DS_CMD_INSTALL_UPLOADED_FIRMWARE`): Gracefully return to sleep, write `STANDALONE_LOADER_DWL_REQ` to the bootloader mailbox, then reset. Payload: none.
            *   `0x10` (`DS_CMD_REQUEST_SLEEP`): Request sleep mode. Accepted from active, start, config, pairing, or sleep. Rejected from USB.
            *   `0x11` (`DS_CMD_REQUEST_ACTIVE`): Request active mode. Accepted only from sleep.
            *   `0x12` (`DS_CMD_REQUEST_START`): Request start mode. Accepted only from sleep.
            *   `0x13` (`DS_CMD_REQUEST_CONFIG`): Request config mode. Accepted only from sleep.
            *   `0x14` (`DS_CMD_REQUEST_PAIRING`): Request pairing mode. Accepted only from sleep.
            *   `0x15` (`DS_CMD_SET_EXT_SYNC`): Set external synchronization timestamp used in CSV headers.
                *   Payload: `[ext_sync (uint32_t, little-endian)]`. (Total length: 5 bytes)
                *   Stores `$VAR,EXT_SYNC,<value>` for log headers written by `FS_Log_WriteCommonHeader` (currently GNSS and Event logs).
            *   USB mode is not requestable over BLE. USB entry/exit remains controlled by VBUS and the USB host.
        *   **Indication Responses (FlySight to Central, if indications enabled):**
            *   Format: `[0xF0 (CP_RESPONSE_ID)] [Request Opcode] [Status] [Optional Data]`
            *   Query commands return optional data on success.
            *   Reset/install/mode requests return `CP_STATUS_SUCCESS` when the request is accepted. The action is started after response progress or a short fallback timeout.
            *   `DS_CMD_SET_EXT_SYNC` returns `CP_STATUS_SUCCESS` when payload length is valid and timestamp is stored.
            *   `CP_STATUS_BUSY`: another Device State terminal/mode request is pending.
            *   `CP_STATUS_OPERATION_NOT_PERMITTED`: the request is not allowed from the current mode or by policy, including all such requests while USB mode is active.
            *   `CP_STATUS_INVALID_PARAMETER`: payload length is invalid.
            *   `CP_STATUS_CMD_NOT_SUPPORTED`: opcode is unknown.

### 5. Standard BLE Services

FlySight 2 also implements standard BLE services:

*   **Device Information Service (DIS - 0x180A):** Provides Manufacturer Name ("Bionic Avionics Inc."), Model Number ("FlySight 2"), Firmware Revision (`GIT_TAG`), etc.
*   **Battery Service (BAS - UUID `0x180F`):**
    *   FlySight 2 exposes its own battery level through this standard service.
    *   **Battery Level Characteristic (UUID `0x2A19`):**
        *   **Properties:** Read, Notify.
        *   **Permissions:** Encrypted Read.
        *   **Format:** `uint8` representing the battery level as a percentage (0-100%).
        *   **Usage:** Client applications can read this characteristic to get the current battery level of the FlySight 2. Notifications can be enabled on this characteristic to receive updates once per second.

## Implementation Notes & Best Practices

*   **Error Handling:** Expect NAKs (`0xf0`) for commands sent when the FlySight is in an incompatible state (e.g., file transfer during Active mode or USB connection). Handle timeouts appropriately, especially for the GBN ARQ.
*   **State Awareness:** Be mindful of the FlySight's operational mode (Idle, Active, USB), which can be obtained via the `DS_Mode` characteristic. File transfer is generally only reliable in Idle mode. Real-time data (`SD_GNSS_Measurement`) is only sent in Active or Start mode.
*   **MTU Negotiation:** Request a larger MTU (e.g., 247 bytes) after connection for efficient file transfer. Handle potential failures where the MTU remains small (e.g., 23 bytes with BLE 4.0/4.1 devices), potentially by fragmenting File Transfer data packets if necessary (though the current File Transfer implementation seems to assume MTU is large enough for its framing).
*   **Pairing Flow:** Implement the connect-then-read-secure-characteristic flow to reliably trigger pairing, especially if developing a cross-platform application.
*   **GATT Cache After Firmware Updates:** Attribute handles are assigned in registration order, so adding a characteristic shifts the handles of everything registered after it. For example, `SD_ATT_Measurement` moved all Starter_Pistol and Device_State handles by +3.
    *   The firmware does not send a Service Changed indication. Android (including Quest) and iOS reuse the cached handle table for bonded devices, even when the app looks characteristics up by UUID.
    *   Symptom: some commands silently stop working (for example `DS_Control_Point` mode changes) while earlier characteristics still work, and new characteristics are missing.
    *   Fix: forget/unpair the FlySight and pair again. On Android, the app can call the hidden `BluetoothGatt.refresh()` (via reflection) before `discoverServices()`.
*   **Connection Management:** Use the ping command (`0xfe` on `FT_Packet_In`) to keep connections alive during inactivity. Handle disconnects gracefully. Be aware of the Android system pairing behavior possibly leaving connections open.
*   **Sensor Data Streaming:**
    *   **Separate Characteristics:** Each sensor streams data on its own BLE characteristic, allowing selective subscription. Subscribe only to the sensors you need to conserve bandwidth and power.
    *   **Independent Dividers:** Each sensor can have its own transmission divider (decimation factor), configurable via `SD_Control_Point` or `config.txt`. This allows different update rates per sensor.
    *   **Bandwidth Management:** Total BLE bandwidth is limited to ~1500 bytes/sec sustained. Use dividers to stay within this limit, especially at high sensor ODRs. The firmware includes auto-calculation of dividers (set divider=0 in config.txt).
    *   **IMU Data Architecture:** Accelerometer and gyroscope are read simultaneously from the same LSM6DSO chip on each data-ready interrupt, but transmitted as separate characteristics. Both packets share the same timestamp when read together. Gyro packets are transmitted immediately after accel packets for the same data-ready event.
    *   **Timestamps:** All sensor packets include a millisecond timestamp (`time`) field when the time bit is set in the mask. Use these for synchronization and data fusion across sensors.
    *   **Default Masks:** Most sensors enable all fields by default (time, sensor data, temperature).
*   **Coordinate Frames:**
    *   **IMU (Accelerometer/Gyroscope):** Uses the device's physical coordinate system. Refer to hardware documentation for axis orientation.
    *   **Attitude (`SD_ATT_Measurement`):** body (IMU axes) to North-West-Up. See the characteristic for heading behaviour and ENU conversion.
    *   **GNSS:** Standard WGS84 coordinate system (latitude/longitude in degrees × 10⁷, altitude in mm).
*   **Data Type Precision:**
    *   **Accelerometer:** int32_t, g × 100000 (e.g., 1g = 100000, 9.81m/s² = 100000)
    *   **Gyroscope:** int32_t, deg/s × 1000 (e.g., 90°/s = 90000)
    *   **Magnetometer:** int16_t, mGauss (milligauss)
    *   **Barometer:** int32_t, Pa × 100
    *   **Humidity:** uint16_t, % × 10 (e.g., 45.3% = 453)
    *   **Attitude quaternion:** int16_t, component × 10000 (1.0 = 10000)
    *   **Temperature:** int16_t, sensor-dependent scaling
    *   **Temperature (Baro/Accel/Gyro):** °C × 100 (e.g., 25.5°C = 2550)
    *   **Temperature (Hum/Mag):** °C × 10 (e.g., 25.5°C = 255)
    *   **GPS Position:** int32_t, degrees × 10⁷ or mm
    *   **GPS Velocity:** int32_t, mm/s
*   **Code Examples:** Refer extensively to the provided Python, iOS, and Android examples for practical implementation details, especially for the GBN ARQ logic.

## Appendix

### Known UUIDs

| Feature                 | Characteristic Name       | UUID                                         | Service            | Properties             | Max Length (Bytes) |
| :---------------------- | :------------------------ | :------------------------------------------- | :----------------- | :--------------------- | :----------------- |
| File Transfer Service   |                           | `00000000-cc7a-482a-984a-7f2ed5b3e58f`       | File_Transfer      |                        | N/A                |
| File Transfer TX        | `FT_Packet_Out`           | `00000001-8e22-4541-9d4c-21edae82ed19`       | File_Transfer      | Notify                 | 244 (Var)          |
| File Transfer RX        | `FT_Packet_In`            | `00000002-8e22-4541-9d4c-21edae82ed19`       | File_Transfer      | WriteWithoutResponse, Read | 244 (Var)          |
| Sensor Data Service     |                           | `00000001-cc7a-482a-984a-7f2ed5b3e58f`       | Sensor_Data        |                        | N/A                |
| GNSS Measurement        | `SD_GNSS_Measurement`     | `00000000-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 44 (Var)           |
| Sensor Data Control     | `SD_Control_Point`        | `00000006-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Write, Indicate        | 20 (Var)           |
| Baro Measurement        | `SD_BARO_Measurement`     | `00000008-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 12 (Var)           |
| Humidity Measurement    | `SD_HUM_Measurement`      | `0000000C-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 12 (Var)           |
| Accel Measurement       | `SD_ACCEL_Measurement`    | `00000009-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 20 (Var)           |
| Gyro Measurement        | `SD_GYRO_Measurement`     | `0000000A-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 20 (Var)           |
| Mag Measurement         | `SD_MAG_Measurement`      | `0000000B-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 14 (Var)           |
| Attitude Measurement    | `SD_ATT_Measurement`      | `0000000D-8e22-4541-9d4c-21edae82ed19`       | Sensor_Data        | Read, Notify           | 13 (Var)           |
| Starter Pistol Service  |                           | `00000002-cc7a-482a-984a-7f2ed5b3e58f`       | Starter_Pistol     |                        | N/A                |
| Starter Pistol Control  | `SP_Control_Point`        | `00000003-8e22-4541-9d4c-21edae82ed19`       | Starter_Pistol     | Write, Indicate        | 20 (Var)           |
| Starter Pistol Result   | `SP_Result`               | `00000004-8e22-4541-9d4c-21edae82ed19`       | Starter_Pistol     | Read, Indicate         | 9 (Const)          |
| Device State Service    |                           | `00000003-cc7a-482a-984a-7f2ed5b3e58f`       | Device_State       |                        | N/A                |
| Device Mode             | `DS_Mode`                 | `00000005-8e22-4541-9d4c-21edae82ed19`       | Device_State       | Read, Indicate         | 1 (Const)          |
| Device State Control    | `DS_Control_Point`        | `00000007-8e22-4541-9d4c-21edae82ed19`       | Device_State       | Write, Indicate        | 20 (Var)           |
| Battery Service         |                           | `0x180F`                                     | Battery            |                        | N/A                |
| Battery Level           | `Battery_Level`           | `0x2A19`                                     | Battery            | Read, Notify           | 1 (Const)          |

*(Note: "Var" indicates variable length up to the specified maximum. "Const" indicates fixed length.)*

### File Transfer Command Opcodes

| Opcode | Command Name           | Direction      | Payload Description                            | Response (on `FT_Packet_Out`)                      |
| :----- | :--------------------- | :------------- | :--------------------------------------------- | :------------------------------------------------- |
| `0x01` | Delete File/Dir      | Central -> FS  | `[Path]`                                       | `0xf1 01` (ACK) / `0xf0 01` (NAK)                  |
| `0x02` | Read File              | Central -> FS  | `[Offset_mult (u32)] [Stride-1_mult (u32)] [Path]` | `0xf1 02` (ACK) / `0xf0 02` (NAK), then `0x10` data packets |
| `0x03` | Write File (Open)      | Central -> FS  | `[Path]`                                       | `0xf1 03` (ACK) / `0xf0 03` (NAK)                  |
| `0x04` | Create Directory       | Central -> FS  | `[Path]`                                       | `0xf1 04` (ACK) / `0xf0 04` (NAK)                  |
| `0x05` | List Directory         | Central -> FS  | `[Path]`                                       | `0xf1 05` (ACK) / `0xf0 05` (NAK), then `0x11` info packets |
| `0x10` | File Data (Chunk)      | Bidirectional  | `[Counter (u8)] [Data...]`                     | Receiver sends `0x12 [Counter]` ACK                |
| `0x11` | File Info              | FS -> Central  | `[Counter (u8)] [Size] [Date] [Time] [Attr] [Name]` | N/A                                                |
| `0x12` | ACK File Data Packet   | Receiver -> Sender | `[Counter (u8)]`                           | N/A                                                |
| `0xf0` | NAK                    | FS -> Central  | `[Original Command (u8)]`                    | N/A                                                |
| `0xf1` | ACK                    | FS -> Central  | `[Original Command (u8)]`                    | N/A                                                |
| `0xfe` | Ping                   | Central -> FS  | (None)                                         | `0xf1 fe` (ACK)                                    |
| `0xff` | Cancel Transfer        | Central -> FS  | (None)                                         | (None expected, state just resets)                 |

*(Note: Path is a null-terminated string. `0x10` is used by Central to send data chunks to FS (via `FT_Packet_In`) during a write operation (after `0x03` has opened the file), and by FS to send data chunks to Central (via `FT_Packet_Out`) during a read operation. `FRAME_LENGTH` is 242.)*
