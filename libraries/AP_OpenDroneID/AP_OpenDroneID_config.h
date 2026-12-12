#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_OPENDRONEID_ENABLED
// default to off. Enabled in hwdef.dat
#define AP_OPENDRONEID_ENABLED 0
#endif

#ifndef AP_OPENDRONEID_WIFI_ENABLED
// Remote ID broadcast on the Wi-Fi of the board, through the HAL
// (AP_HAL::Util::wifi_*). Enabled in hwdef.dat
#define AP_OPENDRONEID_WIFI_ENABLED 0
#endif
