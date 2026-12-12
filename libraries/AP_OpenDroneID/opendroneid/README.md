# libopendroneid

`opendroneid.c` and `opendroneid.h` are copied unchanged from
[opendroneid-core-c](https://github.com/opendroneid/opendroneid-core-c)
(`libopendroneid/`, commit 9af94af4f55e90636ddf6499ee20db629622e6f3),
Apache License 2.0 (see `LICENSE`, Copyright (C) 2019 Intel Corporation).

They encode the ASTM F3411 / ASD-STAN EN 4709-002 Remote ID messages for the
Wi-Fi broadcast of `AP_OpenDroneID_WiFi.cpp`. They are built only when
`AP_OPENDRONEID_WIFI_ENABLED` is set, through `AP_OpenDroneID_codec.cpp`.
