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
#pragma once

#include <AP_HAL/AP_HAL.h>
#include "HAL_ESP32_Namespace.h"
#include "AP_HAL_ESP32.h"

class ESP32::Util : public AP_HAL::Util
{
public:
    static Util *from(AP_HAL::Util *util)
    {
        return static_cast<Util*>(util);
    }

    uint32_t available_memory() override;

    // Special Allocation Routines
    void *malloc_type(size_t size, AP_HAL::Util::Memory_Type mem_type) override;
    void free_type(void *ptr, size_t size, AP_HAL::Util::Memory_Type mem_type) override;

    /*
      return state of safety switch, if applicable
     */
    enum safety_state safety_switch_state(void) override;

    // get system ID as a string
    bool get_system_id(char buf[50]) override;
    bool get_system_id_unformatted(uint8_t buf[], uint8_t &len) override;

#ifdef HAL_PWM_ALARM
    bool toneAlarm_init() override;
    void toneAlarm_set_buzzer_tone(float frequency, float volume, uint32_t duration_ms) override;
#endif

    // return true if the reason for the reboot was a watchdog reset
    bool was_watchdog_reset() const override;

    // request information on running threads
    void thread_info(ExpandingString &str) override;

    // persistent parameters, in the NVS partition
    bool load_persistent_params(ExpandingString &str) const override;
    bool get_persistent_param_by_name(const char *name, char* value, size_t& len) const override;
    bool set_persistent_param(const char *name, const char *value) override;

#if defined(HAL_ESP32_WIFI) && HAL_ESP32_WIFI == 2
    // Remote ID broadcast on the Wi-Fi (WiFiRadio)
    bool wifi_get_mac(uint8_t mac[6]) override;
    bool wifi_send_raw_frame(const uint8_t *frame, uint16_t len) override;
    bool wifi_set_beacon_vendor_ie(const uint8_t *ie, uint8_t len) override;
#endif

    // starts the NVS partition once; false if it cannot be used
    static bool nvs_init();

private:
#ifdef HAL_PWM_ALARM
    struct ToneAlarmPwmGroup {
        pwmchannel_t chan;
        PWMConfig pwm_cfg;
        PWMDriver* pwm_drv;
    };

    static ToneAlarmPwmGroup _toneAlarm_pwm_group;
#endif

    /*
      set HW RTC in UTC microseconds
     */
    void set_hw_rtc(uint64_t time_utc_usec) override;

    /*
      get system clock in UTC microseconds
     */
    uint64_t get_hw_rtc() const override;

    // CPU load from the idle time of each core: the system load is the
    // busiest core, as many threads run outside the main loop
    bool get_system_load(float& avg_load, float& peak_load) const override;
    bool get_core_load(uint8_t core, float &load) const override;
#if !defined(HAL_NO_FLASH_SUPPORT) && !defined(HAL_NO_ROMFS_SUPPORT)
    FlashBootloader flash_bootloader() override;
#endif

    // stm32F4 and F7 have 20 total RTC backup registers. We use the first one for boot type
    // flags, so 19 available for persistent data
    static_assert(sizeof(persistent_data) <= 19*4, "watchdog persistent data too large");

private:
    // per-core idle time sampled at most once a second (main thread)
    static const uint8_t MAX_CORES = 2;
    void update_core_load() const;
    mutable uint32_t _load_sample_us;
    mutable uint32_t _idle_us[MAX_CORES];
    mutable float _core_load[MAX_CORES];
    mutable float _peak_load;
    mutable bool _load_valid;
};
