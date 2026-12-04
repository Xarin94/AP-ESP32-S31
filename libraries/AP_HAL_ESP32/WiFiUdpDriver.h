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

#include <AP_HAL/UARTDriver.h>
#include <AP_HAL/utility/RingBuffer.h>
#include <AP_HAL_ESP32/AP_HAL_ESP32.h>
#include <AP_HAL_ESP32/Semaphores.h>
#include "lwip/sockets.h"
#include "esp_event.h"

#ifndef WIFI_MAX_CONNECTION
#define WIFI_MAX_CONNECTION 5
#endif

class ESP32::WiFiUdpDriver : public AP_HAL::UARTDriver
{
public:
    WiFiUdpDriver();

    bool is_initialized() override;
    bool tx_pending() override;

    uint32_t txspace() override;


    uint32_t bw_in_bytes_per_second() const override
    {
        return 1000*1024;
    }


private:
    enum ConnectionState {
        NOT_INITIALIZED,
        INITIALIZED,
        CONNECTED
    };
    const size_t TX_BUF_SIZE = 2048;
    const size_t RX_BUF_SIZE = 1024;
    // one datagram: a received datagram longer than this is cut, and a
    // MAVLink2 packet is up to 280 bytes
    uint8_t _buffer[512];
    // ground stations heard from: the telemetry goes to them
    struct {
        struct sockaddr_in addr;
        uint32_t last_ms;
    } _clients[WIFI_MAX_CONNECTION];
    ByteBuffer _readbuf{0};
    ByteBuffer _writebuf{0};
    Semaphore _write_mutex;
    Semaphore _read_mutex;
    ConnectionState _state;

    int accept_socket;

    tskTaskControlBlock* _wifi_task_handle;
    void initialize_wifi();
    bool read_all();
    void add_client(const struct sockaddr_in &addr);
    bool write_data();
    bool start_listen();
    bool try_accept();
    static void _wifi_thread2(void* arg);

protected:
    void _begin(uint32_t b, uint16_t rxS, uint16_t txS) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buf, uint16_t count) override;
    uint32_t _available() override;
    bool _discard_input() override;
    void _end() override;
    void _flush() override;
};
