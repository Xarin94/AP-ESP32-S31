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
 *
 * Code by Andrew Tridgell and Siddharth Bharat Purohit and David "Buzz" Bussenschutt
 */
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

#include "Util.h"
#include "LPSupervisor.h"

#include "RCOutput.h"

#include <AP_ROMFS/AP_ROMFS.h>
#include "SdCard.h"

#include <esp_timer.h>
#include <multi_heap.h>
#include <esp_heap_caps.h>

#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include <AP_Common/ExpandingString.h>

#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "WiFiRadio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern const AP_HAL::HAL& hal;

using namespace ESP32;


/**
   how much free memory do we have in bytes.
*/
uint32_t Util::available_memory(void)
{
    return heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT);

}

/*
    Special Allocation Routines
*/

void* Util::malloc_type(size_t size, AP_HAL::Util::Memory_Type mem_type)
{

    // https://docs.espressif.com/projects/esp-idf/en/v4.0.2/api-reference/system/mem_alloc.html
    // esp32 has DRAM, IRAM and D/IRAM that can be used as either

    /*
    DRAM (Data RAM) is memory used to hold data. This is the most common kind of memory accessed as heap.

    IRAM (Instruction RAM) usually holds executable data only. If accessed as generic memory, all accesses must be 32-bit aligned.

    D/IRAM is RAM which can be used as either Instruction or Data RAM.
    */

    //The ESP-IDF malloc() implementation internally calls heap_caps_malloc(size, MALLOC_CAP_8BIT) in order to allocate DRAM that is byte-addressable.

    //For most purposes, the standard libc malloc() and free() functions can be used for heap allocation without any special consideration.
    //	return malloc(size);

    if (mem_type == AP_HAL::Util::MEM_DMA_SAFE) {
        return heap_caps_calloc(1, size, MALLOC_CAP_DMA);
        //} else if (mem_type == AP_HAL::Util::MEM_FAST) {
        //   return heap_caps_calloc(1, size, MALLOC_CAP_32BIT); //WARNING 32bit memory cannot use unless 32bit access
    } else {
        return heap_caps_calloc(1, size, MALLOC_CAP_8BIT);
    }
}

void Util::free_type(void *ptr, size_t size, AP_HAL::Util::Memory_Type mem_type)
{
    if (ptr != NULL) {
        heap_caps_free(ptr);
    }
}


/*
  get safety switch state
 */
Util::safety_state Util::safety_switch_state(void)
{

#if HAL_USE_PWM == TRUE
    return ((RCOutput *)hal.rcout)->_safety_switch_state();
#else
    return SAFETY_NONE;
#endif
}

#ifdef HAL_PWM_ALARM
struct Util::ToneAlarmPwmGroup Util::_toneAlarm_pwm_group = HAL_PWM_ALARM;

bool Util::toneAlarm_init()
{
    _toneAlarm_pwm_group.pwm_cfg.period = 1000;
    pwmStart(_toneAlarm_pwm_group.pwm_drv, &_toneAlarm_pwm_group.pwm_cfg);

    return true;
}

void Util::toneAlarm_set_buzzer_tone(float frequency, float volume, uint32_t duration_ms)
{
    if (is_zero(frequency) || is_zero(volume)) {
        pwmDisableChannel(_toneAlarm_pwm_group.pwm_drv, _toneAlarm_pwm_group.chan);
    } else {
        pwmChangePeriod(_toneAlarm_pwm_group.pwm_drv,
                        roundf(_toneAlarm_pwm_group.pwm_cfg.frequency/frequency));

        pwmEnableChannel(_toneAlarm_pwm_group.pwm_drv, _toneAlarm_pwm_group.chan, roundf(volume*_toneAlarm_pwm_group.pwm_cfg.frequency/frequency)/2);
    }
}
#endif // HAL_PWM_ALARM

/*
  set HW RTC in UTC microseconds
*/
void Util::set_hw_rtc(uint64_t time_utc_usec)
{
    //stm32_set_utc_usec(time_utc_usec);
}

/*
  get system clock in UTC microseconds
*/
uint64_t Util::get_hw_rtc() const
{
    return esp_timer_get_time();
}

#if !defined(HAL_NO_FLASH_SUPPORT) && !defined(HAL_NO_ROMFS_SUPPORT)

#if !HAL_GCS_ENABLED
#define Debug(fmt, args ...)  do { hal.console->printf(fmt, ## args); } while (0)
#else
#include <GCS_MAVLink/GCS.h>
#define Debug(fmt, args ...)  do { GCS_SEND_TEXT(MAV_SEVERITY_INFO, fmt, ## args); } while (0)
#endif

Util::FlashBootloader Util::flash_bootloader()
{
    //    ....esp32 too
    return FlashBootloader::FAIL;
}
#endif // !HAL_NO_FLASH_SUPPORT && !HAL_NO_ROMFS_SUPPORT

/*
  display system identifier - board type and serial number
 */


bool Util::get_system_id(char buf[50])
{
    //uint8_t serialid[12];
    char board_name[] = HAL_ESP32_BOARD_NAME" ";

    uint8_t base_mac_addr[6] = {0};
    esp_err_t ret = esp_efuse_mac_get_custom(base_mac_addr);
    if (ret != ESP_OK) {
        ret = esp_efuse_mac_get_default(base_mac_addr);
    }

    char board_mac[20] = "                   ";
    snprintf(board_mac,20, "%x %x %x %x %x %x",
             base_mac_addr[0], base_mac_addr[1], base_mac_addr[2], base_mac_addr[3], base_mac_addr[4], base_mac_addr[5]);

    // null terminate both
    //board_name[13] = 0;
    board_mac[19] = 0;

    // tack strings together
    snprintf(buf, 40, "%s %s", board_name, board_mac);
    // and null terminate that too..
    buf[39] = 0;
    return true;
}

bool Util::get_system_id_unformatted(uint8_t buf[], uint8_t &len)
{
    uint8_t base_mac_addr[6] = {0};
    esp_err_t ret = esp_efuse_mac_get_custom(base_mac_addr);
    if (ret != ESP_OK) {
        ret = esp_efuse_mac_get_default(base_mac_addr);
    }

    len = MIN(len, ARRAY_SIZE(base_mac_addr));
    memcpy(buf, (const void *)base_mac_addr, len);

    return true;
}

// return true if the reason for the reboot was a watchdog reset
bool Util::was_watchdog_reset() const
{
    return false;
    esp_reset_reason_t reason = esp_reset_reason();

    return reason == ESP_RST_PANIC
           || reason == ESP_RST_PANIC
           || reason == ESP_RST_TASK_WDT
           || reason == ESP_RST_WDT;
}

/*
  display stack usage as text buffer for @SYS/threads.txt
 */
// idle time of each core over the last second; the run time counters are
// in esp_timer microseconds (CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER)
void Util::update_core_load() const
{
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    const uint32_t now_us = (uint32_t)esp_timer_get_time();
    const uint32_t dt_us = now_us - _load_sample_us;
    if (_load_sample_us != 0 && dt_us < 1000000U) {
        return;
    }
    const uint8_t cores = MIN(MAX_CORES, (uint8_t)CONFIG_FREERTOS_NUMBER_OF_CORES);
    for (uint8_t c = 0; c < cores; c++) {
        const uint32_t idle_us = ulTaskGetIdleRunTimeCounterForCore(c);
        if (_load_sample_us != 0) {
            _core_load[c] = constrain_float(1.0f - (idle_us - _idle_us[c]) / (float)dt_us, 0, 1);
            _peak_load = MAX(_peak_load, _core_load[c]);
        }
        _idle_us[c] = idle_us;
    }
    _load_valid = _load_sample_us != 0;
    _load_sample_us = now_us;
#endif
}

bool Util::get_core_load(uint8_t core, float &load) const
{
    update_core_load();
    if (!_load_valid || core >= MIN(MAX_CORES, (uint8_t)CONFIG_FREERTOS_NUMBER_OF_CORES)) {
        return false;
    }
    load = _core_load[core];
    return true;
}

bool Util::get_system_load(float& avg_load, float& peak_load) const
{
    float load;
    if (!get_core_load(0, load)) {
        return false;
    }
    for (uint8_t c = 1; c < MAX_CORES; c++) {
        float l;
        if (get_core_load(c, l)) {
            load = MAX(load, l);
        }
    }
    avg_load = load;
    peak_load = _peak_load;
    return true;
}

void Util::thread_info(ExpandingString &str)
{
    // a header to allow for machine parsers to determine format
    str.printf("ThreadsV1\n");

#if HAL_ESP32_LP_SUPERVISOR
    // gaps of the HAL threads measured by the LP core
    LPSupervisor::thread_info(str);
#endif

    //    char buffer[1024];
    //    vTaskGetRunTimeStats(buffer);
    //    snprintf(buf, bufsize,"\n\n%s\n", buffer);
}



/*
  NVS partition, also used by the Wi-Fi for its calibration. Started from
  the main thread before any other thread uses it
 */
bool Util::nvs_init()
{
    static bool done;
    static bool ok;
    if (done) {
        return ok;
    }
    done = true;
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    ok = ret == ESP_OK;
    return ok;
}

/*
  persistent parameters (the Remote ID identity of AP_OpenDroneID) as
  strings in an NVS namespace, one key each: they survive a firmware update
  and a parameter reset, and go only by erasing the NVS partition. A name is
  at most 15 characters (NVS key)
 */
#define PERSISTENT_NAMESPACE "ap_persist"

bool Util::load_persistent_params(ExpandingString &str) const
{
    if (!nvs_init()) {
        return false;
    }
    nvs_handle_t handle;
    if (nvs_open(PERSISTENT_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        // nothing stored yet
        return false;
    }
    nvs_iterator_t it = nullptr;
    esp_err_t res = nvs_entry_find(NVS_DEFAULT_PART_NAME, PERSISTENT_NAMESPACE, NVS_TYPE_STR, &it);
    while (res == ESP_OK) {
        nvs_entry_info_t info;
        nvs_entry_info(it, &info);
        char value[64];
        size_t len = sizeof(value);
        if (nvs_get_str(handle, info.key, value, &len) == ESP_OK) {
            str.printf("%s=%s\n", info.key, value);
        }
        res = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    nvs_close(handle);
    return true;
}

/*
  len is the length of the value buffer, and is updated with the length of
  the value
 */
bool Util::get_persistent_param_by_name(const char *name, char* value, size_t& len) const
{
    if (len == 0 || !nvs_init()) {
        return false;
    }
    nvs_handle_t handle;
    if (nvs_open(PERSISTENT_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    size_t size = len;
    const bool ok = nvs_get_str(handle, name, value, &size) == ESP_OK;
    nvs_close(handle);
    if (!ok) {
        return false;
    }
    len = strlen(value);
    return true;
}

bool Util::set_persistent_param(const char *name, const char *value)
{
    if (strlen(name) >= NVS_KEY_NAME_MAX_SIZE || !nvs_init()) {
        return false;
    }
    nvs_handle_t handle;
    if (nvs_open(PERSISTENT_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    esp_err_t res;
    if (value[0] == 0) {
        res = nvs_erase_key(handle, name);
        if (res == ESP_ERR_NVS_NOT_FOUND) {
            res = ESP_OK;
        }
    } else {
        res = nvs_set_str(handle, name, value);
    }
    if (res == ESP_OK) {
        res = nvs_commit(handle);
    }
    nvs_close(handle);
    return res == ESP_OK;
}

#if defined(HAL_ESP32_WIFI) && HAL_ESP32_WIFI == 2
bool Util::wifi_get_mac(uint8_t mac[6])
{
    return WiFiRadio::get_mac(mac);
}

bool Util::wifi_send_raw_frame(const uint8_t *frame, uint16_t len)
{
    return WiFiRadio::send_raw_frame(frame, len);
}

bool Util::wifi_set_beacon_vendor_ie(const uint8_t *ie, uint8_t len)
{
    return WiFiRadio::set_beacon_vendor_ie(ie, len);
}
#endif
