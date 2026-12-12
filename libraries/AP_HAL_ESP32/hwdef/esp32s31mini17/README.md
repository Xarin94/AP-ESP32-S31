# MINI AHRS V1.7

The V1.7 has the pinout of the V1.4 and V1.5 (see the [V1.4 README](../esp32s31mini14/README.md#pinout)) and runs the same software. It differs from the V1.5 by:
- the u-blox DAN-F10N GPS on the board, on S3 (SERIAL3, IO3/IO4), as on the V1.4;
- the IMU, a SCH16T-K01 (±300 °/s, ±8 g) instead of the K10.

`hwdef.dat` includes the V1.5 hwdef (`include ../esp32s31mini/hwdef.dat`) and changes only the board name and `HAL_SCH16T_VARIANT` (1, the K01). A software change to the V1.5 hwdef applies to the V1.7 too.

## ArduPilot mapping

| Port / device | Hardware | Default |
|---|---|---|
| SERIAL0 | USB Serial/JTAG | MAVLink; ESP-IDF console text only during the start-up |
| SERIAL1 | Wi-Fi access point `ardupilot-s31`, password `ardupilot1` | MAVLink, UDP 192.168.4.1:14550 |
| SERIAL2 | connector S2 (net UART2) | MAVLink2 at 230400, LTE telemetry |
| SERIAL3 | S3: DAN-F10N on the board (IO3/IO4) | GPS1, auto-configured |
| SERIAL4 | connector S1 (net UART1) | rangefinder at 115200 (`SERIAL4_PROTOCOL 9`; a TFmini needs `RNGFND1_TYPE 20`) |
| IMU | SCH16T-K01 on SPI bus 1 | `ROTATION_ROLL_180` |
| Baros | 2x BMP581 on SPI bus 2 | |
| Compass | RM3100 on SPI bus 2, CS IO2 | `ROTATION_ROLL_180`, EKF3 yaw from the compass |
| Airspeed | ELVH on SPI bus 2, CS IO38 | ArduPlane only (`ARSPD_TYPE 21`) |
| SD card | SPI bus 2, CS IO39 | logs in `/SDCARD/APM/LOGS` |
| Battery voltage | divider 220k / 10k on IO48 | `BATT_MONITOR 3`, `BATT_VOLT_MULT 23` |
| CAN1 | TWAI on the MCP2542FD (TX IO57, RX IO56) | DroneCAN, 1 Mbit/s |

`defaults.parm` sets the board up for an ArduCopter tricopter, as on the V1.4: `FRAME_CLASS 7` (motors on SERVO1, SERVO2 and SERVO4, tail servo on SERVO7), a 400 Hz main loop, the DAN-F10N with GPS + SBAS + Galileo at 10 Hz and the L5 signals (`GPS_DRV_OPTIONS 32`, see the [V1.4 README](../esp32s31mini14/README.md#dan-f10n-on-the-v14)). The compass is on: a board without the RM3100 mounted needs `COMPASS_ENABLE 0` and `EK3_SRC1_YAW 8` (yaw from the GSF, aligned only after moving with a GPS fix). `EK3_GBIAS_P_NSE` and `EK3_ABIAS_P_NSE` are the values computed for the K10.

The stream rates of the Wi-Fi link are the `MAV2_*` parameters (`MAV1_*` is the USB). ArduCopter leaves them at 0 and the ground station sets them when it connects, without saving them; with `MAV2_OPTIONS` 4 (bit 2, reboot) the board keeps its own rates.

## Remote ID

The Wi-Fi of the board can broadcast Remote ID (ASTM F3411-22a / ASD-STAN EN 4709-002: Wi-Fi Beacon and Wi-Fi NAN on channel 6, all the messages in one message pack once a second) in place of an external transmitter:

| Parameter | Use |
|---|---|
| `DID_ENABLE` | 1 enables Remote ID; arming cannot then be disabled (`ARMING_REQUIRE`) |
| `DID_WIFI_MODE` | 0 telemetry only (as without Remote ID), 1 Remote ID only (access point `RID-xxxxxx` nobody can join, no Wi-Fi telemetry), 2 both (the `ardupilot-s31` access point moves to channel 6). Reboot after a change |
| `DID_WIFI_TX` | bitmask: 1 Wi-Fi NAN, 2 Wi-Fi Beacon (default 3) |
| `DID_WIFI_PWR` | Wi-Fi power in dBm with modes 1 and 2 (default 17); the EU limit is 20 dBm EIRP, antenna gain included |
| `DID_EU_CAT`, `DID_EU_CLASS` | EU category (1 open, 2 specific, 3 certified) and class (0 undeclared, 1-7 = C0-C6) of the System message |
| `DID_OPL_TYPE` | operator location: 0 from the ground station, 1 takeoff point (the position at arming), for flights without a ground station |
| `DID_OPTIONS` | bit 0 blocks arming while Remote ID is not complete, bit 2 locks the UAS ID at its first reception, bit 3 removes the stored IDs |

Nothing personal is built into the firmware. The UAS ID (serial number), the operator ID (the 16 public characters of the registration number, never the 3 secret ones) and the self ID come from the ground station as `OPEN_DRONE_ID_*` MAVLink messages (QGroundControl Remote ID page, Mission Planner), over any link. The board stores them in the NVS partition: they survive a reboot, a firmware update and a parameter reset, and an empty value from the ground station does not replace them. They can be read back with MAVFTP in `@SYS/persistent.parm`. A UAS ID locked with `DID_OPTIONS` bit 2 is removed only by erasing the NVS partition.

## Prebuilt firmware

[`firmware/copter`](firmware/copter), [`firmware/heli`](firmware/heli), [`firmware/plane`](firmware/plane) and [`firmware/rover`](firmware/rover) hold the ready-to-flash images of release 0.0.5 (tag `v0.0.5`, [GitHub release](https://github.com/Xarin94/AP-ESP32-S31/releases/tag/v0.0.5), ArduCopter / ArduCopter heli / ArduPlane / ArduRover V4.8.0-dev with Remote ID, ESP-IDF v6.1, flash in QIO), built for the V1.7: `bootloader.bin` at 0x2000, `partition-table.bin` at 0x10000, `ardupilot.bin` at 0x20000, and their `SHA256SUMS`. Flash them as in the [V1.5 README](../esp32s31mini/README.md#flashing), from inside the directory and with the file names without their build subdirectories. Remote ID was checked on the board with an ArduCopter build of the same code; these images were not started on the board. They are not rebuilt automatically: a later commit may change the code without changing them. They are built for the SCH16T-K01: the V1.4 and V1.5 (K10) have their own boards. `defaults.parm` is written for a tricopter (`FRAME_CLASS 7`): with the heli image, set `FRAME_CLASS` to 6 (single heli), 11 (dual heli) or 13 (heli quad) and configure the swashplate and the rotor speed controller.

## Build

```sh
./waf configure --board esp32s31mini17
./waf copter
```

## Status

Checked on 2026-12-04 with ArduCopter, at rest and indoors:
- SCH16T-K01 detected (`INS_GYR_ID` 0x450002), 1 g on Z at rest;
- both BMP581, about 0.1 hPa apart;
- DAN-F10N (EXT SPGL1L5 6.00) detected and configured at 230400, 3D fix with 5-8 satellites;
- RM3100 detected, field about 490 mG with Z down, EKF3 yaw aligned on the compass;
- battery voltage read (8.35 V), not compared with a meter;
- SD card: logs written at 20 MHz, 30 minutes at rest with the IMU logged at 400 Hz. A first card mounted and formatted but then failed every access: a mount and a format do not prove that a card works;
- IMU noise at rest from that log: gyro 0.31-0.45 mdeg/s/√Hz, bias instability 0.42-0.49 °/h; accelerometer 53-55 µg/√Hz;
- Wi-Fi: Mission Planner connected over the access point, with a very choppy link. The Wi-Fi driver was fixed after that (telemetry unicast to the ground station, no 2.5 kB/s cap); the fixed firmware runs on the board, but the link was not tested again.

Remote ID checked on 2026-12-12 with ArduCopter on a V1.7 without GPS, receiving the beacons with the Wi-Fi adapter of a Windows PC (scan list of the Windows Wi-Fi API):
- `DID_WIFI_MODE` 2: Remote ID beacon element of `ardupilot-s31` on channel 6, about one message pack a second, with Basic ID, Location, Self ID, System and Operator ID once these were sent over MAVLink; without GPS the position and the time are broadcast as unknown and the status as on the ground;
- `DID_WIFI_MODE` 1: access point `RID-xxxxxx` (WPA2, random password) with the same element, no `ardupilot-s31`;
- the IDs stay after a reboot and are listed in `@SYS/persistent.parm`; `DID_OPTIONS` bit 3 removes them;
- `DID_OPTIONS` 1: arming refused with "OpenDroneID: operator location must be set" (no GPS, so no takeoff point);
- the NAN frames match the reference library byte for byte, but no NAN receiver was available to check them over the air; the Wi-Fi telemetry in mode 2 and the `DID_OPTIONS` bit 2 lock were not tested.

Still to check:
1. the Wi-Fi link with the fixed driver;
2. gyro scale (a rotation), compass calibration and heading;
3. PWM signals on SERVO1-8, CAN, the LEDs, telemetry on S2, a rangefinder on S1;
4. `EK3_ABIAS_P_NSE` for the K01: the value of the K10 holds only at a stable temperature;
5. flight.
