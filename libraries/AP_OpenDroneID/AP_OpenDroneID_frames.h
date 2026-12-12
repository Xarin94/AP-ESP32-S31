#pragma once

/*
  ASTM F3411 / ASD-STAN EN 4709-002 Wi-Fi frames around an encoded message
  pack, with the layout of libopendroneid wifi.c (opendroneid-core-c,
  Apache-2.0):
   - Wi-Fi NAN: a NAN synchronisation beacon and a NAN Service Discovery
     Frame (public action frame) carrying the pack
   - Wi-Fi Beacon: the vendor specific element (ASD-STAN OUI) the access
     point puts in its beacons
  Only the C library is needed: the frames can be checked on a PC against
  wifi.c. Each function returns the length written, or 0 if buf is too small
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>

// the largest frame: NAN action frame with a pack of 9 messages
#define ODID_WIFI_FRAME_MAX 300

namespace ODIDFrames {

// NAN cluster ID fixed by ASTM F3411
static inline const uint8_t *nan_cluster_id()
{
    static const uint8_t id[6] = { 0x50, 0x6F, 0x9A, 0x01, 0x00, 0xFF };
    return id;
}

// first 6 bytes of SHA-256("org.opendroneid.remoteid")
static inline const uint8_t *nan_service_id()
{
    static const uint8_t id[6] = { 0x88, 0x69, 0x19, 0x9D, 0x92, 0x09 };
    return id;
}

static inline size_t put_u8(uint8_t *buf, size_t len, uint8_t v)
{
    buf[len] = v;
    return len + 1;
}

static inline size_t put_le16(uint8_t *buf, size_t len, uint16_t v)
{
    buf[len] = v & 0xFF;
    buf[len+1] = v >> 8;
    return len + 2;
}

static inline size_t put_bytes(uint8_t *buf, size_t len, const uint8_t *data, size_t n)
{
    memcpy(&buf[len], data, n);
    return len + n;
}

// 802.11 management header: frame control, duration, DA, SA, BSSID, sequence
// (the Wi-Fi driver writes the sequence)
static inline size_t mgmt_header(uint8_t *buf, uint8_t subtype,
                                 const uint8_t da[6], const uint8_t sa[6], const uint8_t bssid[6])
{
    size_t len = 0;
    len = put_le16(buf, len, subtype);
    len = put_le16(buf, len, 0);
    len = put_bytes(buf, len, da, 6);
    len = put_bytes(buf, len, sa, 6);
    len = put_bytes(buf, len, bssid, 6);
    len = put_le16(buf, len, 0);
    return len;
}

static const uint8_t SUBTYPE_BEACON = 0x80;
static const uint8_t SUBTYPE_ACTION = 0xD0;

/*
  NAN synchronisation beacon, sent with each NAN action frame
 */
static inline size_t nan_sync_beacon(const uint8_t mac[6], uint64_t timestamp_us, uint8_t *buf, size_t buf_size)
{
    static const uint8_t broadcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    if (buf_size < 72) {
        return 0;
    }
    size_t len = mgmt_header(buf, SUBTYPE_BEACON, broadcast, mac, nan_cluster_id());
    // beacon fixed fields: timestamp, interval 512 TU, capability short
    // slot time and short preamble
    for (uint8_t i = 0; i < 8; i++) {
        len = put_u8(buf, len, (timestamp_us >> (8*i)) & 0xFF);
    }
    len = put_le16(buf, len, 0x0200);
    len = put_le16(buf, len, 0x0420);
    // vendor specific element: Wi-Fi Alliance OUI, NAN
    static const uint8_t vendor[6] = { 0xDD, 0x22, 0x50, 0x6F, 0x9A, 0x13 };
    len = put_bytes(buf, len, vendor, sizeof(vendor));
    // master indication attribute: preference 0xFE, random factor 0xEA
    static const uint8_t master[5] = { 0x00, 0x02, 0x00, 0xFE, 0xEA };
    len = put_bytes(buf, len, master, sizeof(master));
    // cluster attribute
    static const uint8_t cluster[3] = { 0x01, 0x0D, 0x00 };
    len = put_bytes(buf, len, cluster, sizeof(cluster));
    len = put_bytes(buf, len, mac, 6);
    static const uint8_t cluster_tail[7] = { 0xEA, 0xFE, 0x00, 0x00, 0x00, 0x00, 0x00 };
    len = put_bytes(buf, len, cluster_tail, sizeof(cluster_tail));
    // service ID list attribute
    static const uint8_t sid_list[3] = { 0x02, 0x06, 0x00 };
    len = put_bytes(buf, len, sid_list, sizeof(sid_list));
    len = put_bytes(buf, len, nan_service_id(), 6);
    return len;
}

/*
  NAN Service Discovery Frame carrying the message pack
 */
static inline size_t nan_action_frame(const uint8_t mac[6], uint8_t counter,
                                      const uint8_t *pack, size_t pack_len,
                                      uint8_t *buf, size_t buf_size)
{
    // NAN network ID
    static const uint8_t nan_dest[6] = { 0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00 };
    const size_t service_info_len = 1 + pack_len;
    if (pack_len > 250 || buf_size < 24 + 6 + 13 + service_info_len + 7) {
        return 0;
    }
    size_t len = mgmt_header(buf, SUBTYPE_ACTION, nan_dest, mac, nan_cluster_id());
    // public action frame, vendor specific, Wi-Fi Alliance OUI, NAN
    static const uint8_t sdf[6] = { 0x04, 0x09, 0x50, 0x6F, 0x9A, 0x13 };
    len = put_bytes(buf, len, sdf, sizeof(sdf));
    // service descriptor attribute: instance 1, publish with service info
    len = put_u8(buf, len, 0x03);
    len = put_le16(buf, len, 10 + service_info_len);
    len = put_bytes(buf, len, nan_service_id(), 6);
    len = put_u8(buf, len, 0x01);
    len = put_u8(buf, len, 0x00);
    len = put_u8(buf, len, 0x10);
    len = put_u8(buf, len, service_info_len);
    // service info: message counter and message pack
    len = put_u8(buf, len, counter);
    len = put_bytes(buf, len, pack, pack_len);
    // service descriptor extension attribute
    static const uint8_t sdea[6] = { 0x0E, 0x04, 0x00, 0x01, 0x00, 0x02 };
    len = put_bytes(buf, len, sdea, sizeof(sdea));
    len = put_u8(buf, len, counter);
    return len;
}

/*
  vendor specific element of the Wi-Fi Beacon: ASD-STAN OUI FA:0B:BC, type
  0x0D, message counter and message pack
 */
static inline size_t beacon_vendor_ie(uint8_t counter, const uint8_t *pack, size_t pack_len,
                                      uint8_t *buf, size_t buf_size)
{
    if (pack_len > 250 || buf_size < 7 + pack_len) {
        return 0;
    }
    size_t len = 0;
    len = put_u8(buf, len, 0xDD);
    len = put_u8(buf, len, 4 + 1 + pack_len);
    static const uint8_t oui[4] = { 0xFA, 0x0B, 0xBC, 0x0D };
    len = put_bytes(buf, len, oui, sizeof(oui));
    len = put_u8(buf, len, counter);
    len = put_bytes(buf, len, pack, pack_len);
    return len;
}

} // namespace ODIDFrames
