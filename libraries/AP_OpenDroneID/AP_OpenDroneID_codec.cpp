/*
  builds libopendroneid (opendroneid/opendroneid.c, Apache-2.0, unchanged)
  when the Wi-Fi broadcast needs it
 */
// the library rounds and encodes latitude and longitude in double
#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include "AP_OpenDroneID_config.h"

#if AP_OPENDRONEID_WIFI_ENABLED

#include "AP_OpenDroneID_codec.h"
#include "opendroneid/opendroneid.c"

#endif // AP_OPENDRONEID_WIFI_ENABLED
