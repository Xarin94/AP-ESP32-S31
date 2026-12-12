#pragma once

/*
  libopendroneid (opendroneid/, Apache-2.0) as built for ArduPilot: one
  authentication page (no authentication is sent), no printf helpers
 */
#define ODID_DISABLE_PRINTF
#define ODID_AUTH_MAX_PAGES 1
#include "opendroneid/opendroneid.h"
