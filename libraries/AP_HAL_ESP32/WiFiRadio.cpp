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

#include <AP_HAL/AP_HAL.h>

#if defined(HAL_ESP32_WIFI) && HAL_ESP32_WIFI == 2

#include <AP_HAL_ESP32/WiFiRadio.h>
#include <AP_HAL_ESP32/Util.h>
#include <AP_Math/AP_Math.h>
#include <AP_OpenDroneID/AP_OpenDroneID.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"

using namespace ESP32;

extern const AP_HAL::HAL& hal;

#ifndef WIFI_PWD
#define WIFI_PWD "ardupilot1"
#endif

// ASTM F3411 Wi-Fi NAN on 2.4 GHz is on channel 6 (2437 MHz); the beacons
// of the access point carry the Remote ID elements there too
#define WIFI_REMOTEID_CHANNEL 6

WiFiRadio::Use WiFiRadio::_use;
bool WiFiRadio::_started;

void WiFiRadio::init()
{
    // called from the main thread only: by the telemetry driver at its
    // begin, by AP_OpenDroneID at its init
    if (_started) {
        return;
    }
    _started = true;

    // the Wi-Fi keeps its calibration in the NVS partition
    if (!Util::nvs_init()) {
        hal.console->printf("WiFi: NVS init failed\n");
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

#if WIFI_STATION
    start_station();
#else
#if AP_OPENDRONEID_WIFI_ENABLED
    // parameters are loaded before the serial ports start
    const AP_OpenDroneID *odid = AP_OpenDroneID::get_singleton();
    if (odid != nullptr) {
        _use = Use(odid->wifi_mode());
    }
#endif
    start_access_point();
#endif
}

bool WiFiRadio::telemetry_enabled()
{
    return _use != Use::REMOTEID;
}

bool WiFiRadio::remoteid_enabled()
{
    return _started && _use != Use::TELEMETRY;
}

bool WiFiRadio::get_mac(uint8_t mac[6])
{
    init();
#if WIFI_STATION
    return esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK;
#else
    return esp_wifi_get_mac(WIFI_IF_AP, mac) == ESP_OK;
#endif
}

bool WiFiRadio::send_raw_frame(const uint8_t *frame, uint16_t len)
{
    if (!remoteid_enabled()) {
        return false;
    }
    // the driver sequence number: stations may be connected
    return esp_wifi_80211_tx(WIFI_IF_AP, frame, len, true) == ESP_OK;
}

bool WiFiRadio::set_beacon_vendor_ie(const uint8_t *ie, uint8_t len)
{
    if (!remoteid_enabled() || len < 6 || ie[0] != WIFI_VENDOR_IE_ELEMENT_ID || ie[1] != len - 2) {
        return false;
    }
    // an element is replaced by removing it first. The probe responses carry
    // it too: a phone or a PC that scans actively reads those
    esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_BEACON, WIFI_VND_IE_ID_0, nullptr);
    esp_wifi_set_vendor_ie(false, WIFI_VND_IE_TYPE_PROBE_RESP, WIFI_VND_IE_ID_0, nullptr);
    return esp_wifi_set_vendor_ie(true, WIFI_VND_IE_TYPE_BEACON, WIFI_VND_IE_ID_0, ie) == ESP_OK &&
           esp_wifi_set_vendor_ie(true, WIFI_VND_IE_TYPE_PROBE_RESP, WIFI_VND_IE_ID_0, ie) == ESP_OK;
}

#if !WIFI_STATION
/*
  Acting as an Access Point (softAP)
*/
#ifndef WIFI_SSID
#define WIFI_SSID "ardupilot"
#endif
#ifndef WIFI_CHANNEL
#define WIFI_CHANNEL 1
#endif

void WiFiRadio::start_access_point()
{
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config;
    memset(&wifi_config, 0, sizeof(wifi_config));

    const char *ssid = WIFI_SSID;
    const char *pwd = WIFI_PWD;
    uint8_t channel = WIFI_CHANNEL;
    uint8_t max_connection = WIFI_MAX_CONNECTION;
    uint8_t mac[6];
    char rid_ssid[11];
    char rid_pwd[17];
    if (_use != Use::TELEMETRY) {
        channel = WIFI_REMOTEID_CHANNEL;
        // a random locally administered MAC at each boot, the same for the
        // whole flight
        esp_fill_random(mac, sizeof(mac));
        mac[0] = (mac[0] | 0x02) & 0xFE;
        if (_use == Use::REMOTEID) {
            // no telemetry: the access point is there for its beacons, with
            // a random password nobody knows
            snprintf(rid_ssid, sizeof(rid_ssid), "RID-%02X%02X%02X", mac[3], mac[4], mac[5]);
            static const char chars[] = "abcdefghijklmnopqrstuvwxyz0123456789";
            uint8_t rnd[sizeof(rid_pwd) - 1];
            esp_fill_random(rnd, sizeof(rnd));
            for (uint8_t i = 0; i < sizeof(rnd); i++) {
                rid_pwd[i] = chars[rnd[i] % (sizeof(chars) - 1)];
            }
            rid_pwd[sizeof(rid_pwd) - 1] = 0;
            ssid = rid_ssid;
            pwd = rid_pwd;
            max_connection = 1;
        }
    }

    strncpy_noterm((char *)wifi_config.ap.ssid, ssid, sizeof(wifi_config.ap.ssid));
    strncpy((char *)wifi_config.ap.password, pwd, sizeof(wifi_config.ap.password) - 1);
    wifi_config.ap.ssid_len = MIN(strlen(ssid), sizeof(wifi_config.ap.ssid));
    wifi_config.ap.max_connection = max_connection;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.channel = channel;

    if (strlen(pwd) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    if (_use != Use::TELEMETRY && esp_wifi_set_mac(WIFI_IF_AP, mac) != ESP_OK) {
        hal.console->printf("WiFi: random MAC not set\n");
    }
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

#if AP_OPENDRONEID_WIFI_ENABLED
    if (_use != Use::TELEMETRY) {
        // DID_WIFI_PWR, in units of 0.25 dBm
        const AP_OpenDroneID *odid = AP_OpenDroneID::get_singleton();
        if (odid != nullptr) {
            esp_wifi_set_max_tx_power(odid->wifi_power_dbm() * 4);
        }
    }
#endif

    if (_use == Use::REMOTEID) {
        hal.console->printf("WiFi: Remote ID only, SSID: %.32s channel: %d, no telemetry\n",
                            (char *)wifi_config.ap.ssid, wifi_config.ap.channel);
    } else {
        hal.console->printf("WiFi softAP init finished. SSID: %.32s password: %s channel: %d\n",
                            (char *)wifi_config.ap.ssid, wifi_config.ap.password, wifi_config.ap.channel);
    }
}

#else // WIFI_STATION
/*
	Acting as a Station (WiFi Client)
*/
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

#ifndef ESP_STATION_MAXIMUM_RETRY
#define ESP_STATION_MAXIMUM_RETRY 10
#endif
#ifndef WIFI_SSID_STATION
#define WIFI_SSID_STATION "ardupilot"
#endif
#ifndef WIFI_HOSTNAME
#define WIFI_HOSTNAME "ArduPilotESP32"
#endif

static const char *TAG = "wifi station";
static int s_retry_num = 0;
static EventGroupHandle_t s_wifi_event_group;

static void _sta_event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < ESP_STATION_MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "retry to connect to the AP");
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        ESP_LOGI(TAG,"connect to the AP fail");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void WiFiRadio::start_station()
{
    wifi_config_t wifi_config;
    memset(&wifi_config, 0, sizeof(wifi_config));

    s_wifi_event_group = xEventGroupCreate();
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(netif, WIFI_HOSTNAME);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &_sta_event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &_sta_event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    strncpy_noterm((char *)wifi_config.sta.ssid, WIFI_SSID_STATION, sizeof(wifi_config.sta.ssid));
    strncpy_noterm((char *)wifi_config.sta.password, WIFI_PWD, sizeof(wifi_config.sta.password));
    wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
    wifi_config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config) );
    ESP_ERROR_CHECK(esp_wifi_start() );

    hal.console->printf("WiFi Station init finished. Connecting:\n");

    /* Waiting until either the connection is established (WIFI_CONNECTED_BIT) or connection failed for the maximum
     * number of re-tries (WIFI_FAIL_BIT). The bits are set by event_handler() (see above) */
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
            WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
            pdFALSE, pdFALSE, portMAX_DELAY);

    /* xEventGroupWaitBits() returns the bits before the call returned, hence we can test which event actually
     * happened. */
    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "connected to ap SSID: %.*s password: %.*s",
                 (int)sizeof(wifi_config.sta.ssid), wifi_config.sta.ssid,
                 (int)sizeof(wifi_config.sta.password), wifi_config.sta.password);
    } else if (bits & WIFI_FAIL_BIT) {
        ESP_LOGI(TAG, "Failed to connect to SSID: %.*s, password: %.*s",
                 (int)sizeof(wifi_config.sta.ssid), wifi_config.sta.ssid,
                 (int)sizeof(wifi_config.sta.password), wifi_config.sta.password);
    } else {
        ESP_LOGE(TAG, "UNEXPECTED EVENT");
    }

    /* The event will not be processed after unregister */
    ESP_ERROR_CHECK(esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, instance_got_ip));
    ESP_ERROR_CHECK(esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, instance_any_id));
    vEventGroupDelete(s_wifi_event_group);
}
#endif // WIFI_STATION

#endif // HAL_ESP32_WIFI == 2
