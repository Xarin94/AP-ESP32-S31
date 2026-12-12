/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdint.h>
#include "HAL_ESP32_Namespace.h"

#ifndef WIFI_MAX_CONNECTION
#define WIFI_MAX_CONNECTION 5
#endif

/*
  the Wi-Fi radio of the board, shared by the MAVLink telemetry
  (WiFiUdpDriver) and the Remote ID broadcast of AP_OpenDroneID (raw NAN
  frames and a vendor element in the access point beacons). Its use is
  DID_WIFI_MODE as read when the radio starts: a change needs a reboot
 */
class ESP32::WiFiRadio
{
public:
    // starts the radio, once
    static void init();

    // the access point carries the MAVLink telemetry
    static bool telemetry_enabled();
    // the Remote ID broadcast uses the radio
    static bool remoteid_enabled();

    static bool get_mac(uint8_t mac[6]);
    static bool send_raw_frame(const uint8_t *frame, uint16_t len);
    static bool set_beacon_vendor_ie(const uint8_t *ie, uint8_t len);

private:
    // as DID_WIFI_MODE
    enum class Use : uint8_t {
        TELEMETRY = 0,
        REMOTEID = 1,
        TELEMETRY_REMOTEID = 2,
    };
    static Use _use;
    static bool _started;

#if WIFI_STATION
    static void start_station();
#else
    static void start_access_point();
#endif
};
