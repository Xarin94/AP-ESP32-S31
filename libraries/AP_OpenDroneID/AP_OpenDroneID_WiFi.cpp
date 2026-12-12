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
/*
  Remote ID broadcast on the Wi-Fi of the board (DID_WIFI_MODE 1 or 2),
  in place of an external transmitter: the messages AP_OpenDroneID prepares
  for a transmitter (pkt_*) are encoded with libopendroneid in one message
  pack, sent once a second as Wi-Fi NAN frames and as a vendor element of
  the access point beacons (ASTM F3411-22a, ASD-STAN EN 4709-002), on
  channel 6. The HAL sends the frames (AP_HAL::Util::wifi_*). The state of
  this transmitter becomes the ARM_STATUS an external one would send
 */

#include "AP_OpenDroneID_config.h"

#if AP_OPENDRONEID_WIFI_ENABLED

#include "AP_OpenDroneID.h"
#include "AP_OpenDroneID_codec.h"
#include "AP_OpenDroneID_frames.h"
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;

// a broadcast at least this often; with a position, at each new one
#define ODID_WIFI_PERIOD_MS 1000
// a position older than this is broadcast as unknown
#define ODID_WIFI_LOCATION_TIMEOUT_MS 1500

struct AP_OpenDroneID::WiFiTx {
    ODID_UAS_Data uas;
    uint8_t pack[sizeof(ODID_MessagePack_encoded)];
    uint8_t frame[ODID_WIFI_FRAME_MAX];
    uint8_t mac[6];
    bool have_mac;
    uint8_t counter_nan;
    uint8_t counter_beacon;
    uint32_t last_send_ms;
};

void AP_OpenDroneID::wifi_init()
{
    if (wifi_mode() == 0) {
        return;
    }
    _wifi = NEW_NOTHROW WiFiTx;
    if (_wifi == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "ODID: no memory for Wi-Fi");
        return;
    }
    // also starts the Wi-Fi when the telemetry does not use it
    _wifi->have_mac = hal.util->wifi_get_mac(_wifi->mac);
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ODID: Wi-Fi Remote ID%s%s%s",
                  (_wifi_tx & uint8_t(WiFiTransport::WIFI_NAN)) ? " NAN" : "",
                  (_wifi_tx & uint8_t(WiFiTransport::WIFI_BEACON)) ? " Beacon" : "",
                  wifi_mode() == 1 ? ", no telemetry" : "");
}

/*
  all the valid messages in one encoded message pack, in the order of
  libopendroneid odid_message_build_pack(). Returns the length, 0 if none
 */
static size_t build_message_pack(const ODID_UAS_Data &uas, uint8_t *buf, size_t buf_size)
{
    ODID_MessagePack_data pack {};
    pack.SingleMessageSize = ODID_MESSAGE_SIZE;
    for (uint8_t i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (uas.BasicIDValid[i] &&
            encodeBasicIDMessage(&pack.Messages[pack.MsgPackSize].basicId, &uas.BasicID[i]) == ODID_SUCCESS) {
            pack.MsgPackSize++;
        }
    }
    if (uas.LocationValid &&
        encodeLocationMessage(&pack.Messages[pack.MsgPackSize].location, &uas.Location) == ODID_SUCCESS) {
        pack.MsgPackSize++;
    }
    if (uas.SelfIDValid &&
        encodeSelfIDMessage(&pack.Messages[pack.MsgPackSize].selfId, &uas.SelfID) == ODID_SUCCESS) {
        pack.MsgPackSize++;
    }
    if (uas.SystemValid &&
        encodeSystemMessage(&pack.Messages[pack.MsgPackSize].system, &uas.System) == ODID_SUCCESS) {
        pack.MsgPackSize++;
    }
    if (uas.OperatorIDValid &&
        encodeOperatorIDMessage(&pack.Messages[pack.MsgPackSize].operatorId, &uas.OperatorID) == ODID_SUCCESS) {
        pack.MsgPackSize++;
    }
    if (pack.MsgPackSize == 0) {
        return 0;
    }
    const size_t len = sizeof(ODID_MessagePack_encoded) - (ODID_PACK_MAX_MESSAGES - pack.MsgPackSize) * ODID_MESSAGE_SIZE;
    if (len > buf_size ||
        encodeMessagePack((ODID_MessagePack_encoded *)buf, &pack) != ODID_SUCCESS) {
        return 0;
    }
    return len;
}

// IO thread
void AP_OpenDroneID::wifi_update()
{
    if (_wifi == nullptr) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    const bool location_live = now_ms - last_location_ms < ODID_WIFI_LOCATION_TIMEOUT_MS;
    // a new position goes out at once; without one, once a second
    if (!need_send_wifi && (location_live || now_ms - _wifi->last_send_ms < ODID_WIFI_PERIOD_MS)) {
        return;
    }
    need_send_wifi = false;
    _wifi->last_send_ms = now_ms;

    const bool armed = hal.util->get_soft_armed();
    bool have_basic_id;
    bool need_operator_id;
    bool have_operator_id;
    ODID_UAS_Data &uas = _wifi->uas;
    odid_initUasData(&uas);
    {
        WITH_SEMAPHORE(_sem);

        have_basic_id = pkt_basic_id.id_type != MAV_ODID_ID_TYPE_NONE;
        if (have_basic_id) {
            uas.BasicID[0].UAType = ODID_uatype_t(pkt_basic_id.ua_type);
            uas.BasicID[0].IDType = ODID_idtype_t(pkt_basic_id.id_type);
            memcpy(uas.BasicID[0].UASID, pkt_basic_id.uas_id, sizeof(pkt_basic_id.uas_id));
            uas.BasicIDValid[0] = 1;
        }

        // degE7 to degrees in double: -fsingle-precision-constant makes a
        // 1.0e-7 constant a float
        ODID_Location_data &loc = uas.Location;
        if (location_live) {
            loc.Status = ODID_status_t(pkt_location.status);
            loc.Direction = pkt_location.direction * 0.01f;
            loc.SpeedHorizontal = pkt_location.speed_horizontal * 0.01f;
            loc.SpeedVertical = pkt_location.speed_vertical * 0.01f;
            loc.Latitude = double(pkt_location.latitude) / 10000000;
            loc.Longitude = double(pkt_location.longitude) / 10000000;
            loc.AltitudeBaro = pkt_location.altitude_barometric;
            loc.AltitudeGeo = pkt_location.altitude_geodetic;
            loc.HeightType = ODID_Height_reference_t(pkt_location.height_reference);
            loc.Height = pkt_location.height;
            loc.HorizAccuracy = ODID_Horizontal_accuracy_t(pkt_location.horizontal_accuracy);
            loc.VertAccuracy = ODID_Vertical_accuracy_t(pkt_location.vertical_accuracy);
            loc.BaroAccuracy = ODID_Vertical_accuracy_t(pkt_location.barometer_accuracy);
            loc.SpeedAccuracy = ODID_Speed_accuracy_t(pkt_location.speed_accuracy);
            loc.TSAccuracy = ODID_Timestamp_accuracy_t(pkt_location.timestamp_accuracy);
            loc.TimeStamp = pkt_location.timestamp;
        } else {
            // no position: every field unknown, the status as
            // send_location_message() would give it without a GPS fix
            loc.TimeStamp = INV_TIMESTAMP;
            if (!armed) {
                loc.Status = ODID_STATUS_GROUND;
            } else if (option_enabled(Options::AllowNonGPSPosition)) {
                loc.Status = ODID_STATUS_AIRBORNE;
            } else {
                loc.Status = ODID_STATUS_EMERGENCY;
            }
        }
        uas.LocationValid = 1;

        if (pkt_self_id.description[0] != 0) {
            uas.SelfID.DescType = ODID_desctype_t(pkt_self_id.description_type);
            memcpy(uas.SelfID.Desc, pkt_self_id.description, sizeof(pkt_self_id.description));
            uas.SelfIDValid = 1;
        }

        if (last_system_ms != 0) {
            ODID_System_data &sys = uas.System;
            sys.OperatorLocationType = ODID_operator_location_type_t(pkt_system.operator_location_type);
            sys.ClassificationType = ODID_classification_type_t(pkt_system.classification_type);
            sys.OperatorLatitude = double(pkt_system.operator_latitude) / 10000000;
            sys.OperatorLongitude = double(pkt_system.operator_longitude) / 10000000;
            sys.AreaCount = MAX(pkt_system.area_count, 1);
            sys.AreaRadius = pkt_system.area_radius;
            sys.AreaCeiling = pkt_system.area_ceiling;
            sys.AreaFloor = pkt_system.area_floor;
            sys.CategoryEU = ODID_category_EU_t(pkt_system.category_eu);
            sys.ClassEU = ODID_class_EU_t(pkt_system.class_eu);
            sys.OperatorAltitudeGeo = pkt_system.operator_altitude_geo;
            sys.Timestamp = pkt_system.timestamp;
            uas.SystemValid = 1;
        }
        need_operator_id = pkt_system.classification_type == MAV_ODID_CLASSIFICATION_TYPE_EU;

        have_operator_id = pkt_operator_id.operator_id[0] != 0;
        if (have_operator_id) {
            uas.OperatorID.OperatorIdType = ODID_operatorIdType_t(pkt_operator_id.operator_id_type);
            memcpy(uas.OperatorID.OperatorId, pkt_operator_id.operator_id, sizeof(pkt_operator_id.operator_id));
            uas.OperatorIDValid = 1;
        }
    }

    const size_t pack_len = build_message_pack(uas, _wifi->pack, sizeof(_wifi->pack));
    const uint8_t transports = _wifi_tx;
    bool tx_ok = pack_len > 0 && _wifi->have_mac && (transports & 3) != 0;
    if (tx_ok && (transports & uint8_t(WiFiTransport::WIFI_NAN))) {
        size_t len = ODIDFrames::nan_sync_beacon(_wifi->mac, AP_HAL::micros64(), _wifi->frame, sizeof(_wifi->frame));
        tx_ok &= len > 0 && hal.util->wifi_send_raw_frame(_wifi->frame, len);
        len = ODIDFrames::nan_action_frame(_wifi->mac, ++_wifi->counter_nan, _wifi->pack, pack_len,
                                           _wifi->frame, sizeof(_wifi->frame));
        tx_ok &= len > 0 && hal.util->wifi_send_raw_frame(_wifi->frame, len);
    }
    if (tx_ok && (transports & uint8_t(WiFiTransport::WIFI_BEACON))) {
        const size_t len = ODIDFrames::beacon_vendor_ie(++_wifi->counter_beacon, _wifi->pack, pack_len,
                                                        _wifi->frame, sizeof(_wifi->frame));
        tx_ok &= len > 0 && hal.util->wifi_set_beacon_vendor_ie(_wifi->frame, len);
    }

    // the state of this transmitter, for the pre-arm check and the
    // "lost transmitter" notice
    WITH_SEMAPHORE(_sem);
    const char *error = nullptr;
    if ((transports & 3) == 0) {
        error = "DID_WIFI_TX has no transport";
    } else if (!tx_ok) {
        error = "Wi-Fi transmit failed";
    } else if (!have_basic_id) {
        error = "UAS ID not set";
    } else if (need_operator_id && !have_operator_id) {
        error = "operator ID not set";
    } else if (!location_live && !option_enabled(Options::AllowNonGPSPosition)) {
        error = "no position";
    }
    arm_status.status = error == nullptr ? MAV_ODID_ARM_STATUS_GOOD_TO_ARM : MAV_ODID_ARM_STATUS_PRE_ARM_FAIL_GENERIC;
    strncpy_noterm(arm_status.error, error == nullptr ? "" : error, sizeof(arm_status.error));
    last_arm_status_ms = now_ms;
}

#endif // AP_OPENDRONEID_WIFI_ENABLED
