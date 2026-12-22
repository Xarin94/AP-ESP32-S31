# MINI AHRS V2

The V2 is the final version of the board ([schematic](../../../../docs/CorvV2scheme.pdf)). It comes in two versions with the same pinout and the same firmware:
- with the u-blox DAN-F10N GPS soldered on SERIAL3 (IO3/IO4), its TIMEPULSE on IO5 (not used: the ESP32 HAL has no PPS input);
- without the GPS: SERIAL3 (IO3/IO4) is exposed, for an external GPS or any serial device.

It keeps the pinout of the V1.4, V1.5 and V1.7 (see the [pinout tables](../esp32s31mini14/README.md#pinout)) and the SCH16T-K01 of the V1.7, with two changes:

| Function | Up to the V1.7 | V2 |
|---|---|---|
| Baro #1, CS IO23 (`CSbaro1`) | BMP581 | BMP581 |
| Baro #2, CS IO24 (`CSbaro2`) | BMP581 | MS5611-01BA03 |
| CAN2 TX / RX | none | IO0 / IO1, second MCP2542FD |

`hwdef.dat` includes the V1.5 hwdef, so a software change there applies to the V2 too. Do not flash the images of the other boards on the V2: they do not read the MS5611.

## Connectors

U4, U7, U13 and U14 are JST GH 4 pin (SM04B-GHS-TB), with +5V on pin 1 and GND on pin 4:

| Connector | Port | Pin 2 | Pin 3 |
|---|---|---|---|
| U4 (S1) | SERIAL4 | TX of the board | RX of the board |
| U7 (S2) | SERIAL2 | TX of the board | RX of the board |
| U13 | CAN1 | CANH | CANL |
| U14 | CAN2 | CAN2H | CAN2L |

SERIAL3 (`rxgps` IO3, `txgps` IO4), SERVO1-8 and the battery voltage input (`Vbat`) are on pads of the PCB, not in the schematic. The logs go to a microSD card in the socket CARD1, on the second SPI bus with CS on IO39; there is no card detect line, so insert the card before powering the board.

## Barometers

| | Baro 1: BMP581 | Baro 2: MS5611 |
|---|---|---|
| Pressure range | 300-1250 hPa | 10-1200 hPa |
| Use | primary (`BARO_PRIMARY 0`) | primary above `BARO_BMP_ALTMAX`, or if the BMP581 fails |

Above `BARO_BMP_ALTMAX` the BMP581 is left out: `BARO[0].H` goes to 0 in the log, the MS5611 becomes the primary and the ground station gets `Baro 1: above altitude limit, not used`. It is used again 200 m below the limit.
- The value is a pressure altitude (standard atmosphere, 1013.25 hPa), not a height above the takeoff point. Default 8700 m, 321 hPa: a margin of about 7% on the 300 hPa of the datasheet (about 9160 m). 0 disables the limit.
- With the MS5611 healthy the barometers are still reported healthy to the ground station. If the MS5611 has failed, they are reported unhealthy above the limit and the EKF goes on with the BMP581, the only one left.
- The two sensors do not read exactly the same altitude at a low pressure: near the limit 1 hPa is about 21 m. At the switch the barometric altitude steps by their difference.
- The altitude is computed with the simple model of ArduPilot, valid up to 11 km.

To check the switch without climbing, set `BARO_BMP_ALTMAX` below the pressure altitude of the place, for example 1 at 100 m: the message must appear and the altitude must stay valid. Set it back to 8700 afterwards.

## Battery voltage

The voltage from the divider on IO48 goes through a first order low pass filter, `BATT_VLT_FILT` (cutoff in Hz, default 0.5, 0 disables it). A voltage step is followed to 63% in about 0.3 s and to 95% in about 1 s. The filter also applies to the voltage of the failsafes and of the motor voltage compensation.

## Defaults

`defaults.parm` has the settings of the V1.7 (see its [README](../esp32s31mini17/README.md)): GPS on SERIAL3 with auto-configuration, for the DAN-F10N or for a u-blox wired to SERIAL3, tricopter for ArduCopter (`FRAME_CLASS 7`), telemetry on S2, rangefinder on S1. With another device on SERIAL3 change `SERIAL3_PROTOCOL`; with no GPS set `SERIAL3_PROTOCOL` and `GPS1_TYPE` to 0.

## CAN

| | TX / RX | Transceiver | Default | Statistics |
|---|---|---|---|---|
| CAN1 | IO57 / IO56 | U3, connector U13 | DroneCAN 1 Mbit/s, driver 1 (`CAN_D1_*`) | `@SYS/can0_stats.txt` |
| CAN2 | IO0 / IO1 | U11, connector U14 | DroneCAN 1 Mbit/s, driver 2 (`CAN_D2_*`) | `@SYS/can1_stats.txt` |

Each bus has its own TWAI controller, queues and bus-off recovery, and its own DroneCAN driver: a fault on one does not stop the other. A servo or ESC on DroneCAN is added on its bus with `CAN_Dn_UC_SRV_BM` / `CAN_Dn_UC_ESC_BM`. Changes need a reboot:
- `CAN_P2_DRIVER 1`: CAN2 is the redundant bus of CAN1, for nodes with two CAN ports;
- `CAN_Pn_DRIVER 0`: the bus is off. A bus on without any node repeats its frames all the time (about 6600 bus errors a second, each an interrupt): turn off a bus that is not used.

Both buses have a 120 Ω termination on the board, so the board must be at one end of each.

## Build

```sh
./waf configure --board esp32s31mini20
./waf copter        # or: ./waf plane, ./waf rover
```

## Status

On 2026-12-22 ArduCopter and ArduPlane were built, not yet run on a V2 board. The altitude limit was checked in SITL (ArduCopter, first simulated baro handled as the BMP581, limit 1100 m): switch at 1100 m, return at 900 m, baro health never lost. With the second baro reading 30 m higher the EKF3 changed lane for a few seconds and the flight went on. The battery voltage filter was checked in SITL too: a 2 V step was followed to about 75% in 0.4 s with 0.5 Hz, at once with 0.

Still to check on the board:
1. both barometers detected and in agreement (`BARO1_DEVID`, `BARO2_DEVID`), and the switch with a low `BARO_BMP_ALTMAX`;
2. CAN1 and CAN2; the battery voltage against a meter;
3. the version with the DAN-F10N and the one with a GPS wired to SERIAL3.
