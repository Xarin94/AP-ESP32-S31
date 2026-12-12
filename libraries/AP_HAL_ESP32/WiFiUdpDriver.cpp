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

#include <AP_HAL_ESP32/WiFiUdpDriver.h>
#include <AP_HAL_ESP32/WiFiRadio.h>
#include <AP_Math/AP_Math.h>
#include <AP_HAL_ESP32/Scheduler.h>

#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"

#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "lwip/netdb.h"

#include "freertos/idf_additions.h"

using namespace ESP32;

extern const AP_HAL::HAL& hal;

#define UDP_PORT 14550
// a ground station that sent nothing for this long gets no more telemetry
#define CLIENT_TIMEOUT_MS 5000

WiFiUdpDriver::WiFiUdpDriver()
{
    _state = NOT_INITIALIZED;
    accept_socket = -1;
}

void WiFiUdpDriver::_begin(uint32_t b, uint16_t rxS, uint16_t txS)
{
    if (_state == NOT_INITIALIZED) {
        WiFiRadio::init();
        if (!WiFiRadio::telemetry_enabled()) {
            // DID_WIFI_MODE 1: the Wi-Fi carries only the Remote ID
            // broadcast, nothing is sent nor received here
            _state = INITIALIZED;
            return;
        }
        if (!start_listen()) {
            return;
        }
        // before the thread that uses them starts
        _readbuf.set_size(RX_BUF_SIZE);
        _writebuf.set_size(TX_BUF_SIZE);

    // keep main tasks that need speed on CPU 0
    // pin potentially slow stuff to CPU 1, as we have disabled the WDT on that core.
    #define FASTCPU HAL_ESP32_FASTCPU
    #define SLOWCPU HAL_ESP32_SLOWCPU

	if (xTaskCreatePinnedToCore(_wifi_thread2, "APM_WIFI2", Scheduler::WIFI_SS2, this, Scheduler::WIFI_PRIO2, &_wifi_task_handle, SLOWCPU) != pdPASS) {
            hal.console->printf("FAILED to create task _wifi_thread2 on SLOWCPU\n");
        } else {
	    hal.console->printf("OK created task _wifi_thread2 for UDP on port 14550 on SLOWCPU\n"); //UDP_PORT
    	}

        _state = INITIALIZED;
    }
}

void WiFiUdpDriver::_end()
{
    //TODO
}

void WiFiUdpDriver::_flush()
{
}

bool WiFiUdpDriver::is_initialized()
{
    return true;
}

bool WiFiUdpDriver::tx_pending()
{
    return (_writebuf.available() > 0);
}

uint32_t WiFiUdpDriver::_available()
{
    return _readbuf.available();
}

uint32_t WiFiUdpDriver::txspace()
{
    int result =  _writebuf.space();
    result -= TX_BUF_SIZE / 4;
    return MAX(result, 0);
}

ssize_t WiFiUdpDriver::_read(uint8_t *buf, uint16_t count)
{
    if (!_read_mutex.take_nonblocking()) {
        return false;
    }

    auto ret = _readbuf.read(buf, count);

    _read_mutex.give();
    return ret;
}

bool WiFiUdpDriver::start_listen()
{
    accept_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (accept_socket < 0) {
        accept_socket = -1;
        return false;
    }
    int opt;
    setsockopt(accept_socket, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in destAddr;
    destAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    destAddr.sin_family = AF_INET;
    destAddr.sin_port = htons(UDP_PORT);
    int err = bind(accept_socket, (struct sockaddr *)&destAddr, sizeof(destAddr));
    if (err != 0) {
        close(accept_socket);
        accept_socket = 0;
        return false;
    }
    //memset(&client_addr, 0, sizeof(client_addr));
    fcntl(accept_socket, F_SETFL, O_NONBLOCK);

    return true;

}

bool WiFiUdpDriver::read_all()
{
    struct sockaddr_in client_addr;
    socklen_t socklen = sizeof(client_addr);
    int count = recvfrom(accept_socket, _buffer, sizeof(_buffer), 0, (struct sockaddr *)&client_addr, &socklen);
    if (count <= 0) {
        return false;
    }
    _read_mutex.take_blocking();
    _readbuf.write(_buffer, count);
    _read_mutex.give();
    add_client(client_addr);
    return true;
}

// a ground station is known from the datagrams it sends; a new one takes the
// slot not heard from for the longest time
void WiFiUdpDriver::add_client(const struct sockaddr_in &addr)
{
    const uint32_t now_ms = AP_HAL::millis();
    uint8_t slot = 0;
    uint32_t oldest_age_ms = 0;
    for (uint8_t i = 0; i < ARRAY_SIZE(_clients); i++) {
        if (_clients[i].addr.sin_addr.s_addr == addr.sin_addr.s_addr &&
            _clients[i].addr.sin_port == addr.sin_port) {
            slot = i;
            break;
        }
        const uint32_t age_ms = _clients[i].addr.sin_port == 0 ? UINT32_MAX : now_ms - _clients[i].last_ms;
        if (age_ms >= oldest_age_ms) {
            oldest_age_ms = age_ms;
            slot = i;
        }
    }
    _clients[slot].addr = addr;
    _clients[slot].last_ms = now_ms;
}

// sends everything queued, in datagrams of up to sizeof(_buffer) bytes. Only
// this thread reads _writebuf, so it needs no lock against _write()
bool WiFiUdpDriver::write_data()
{
    const uint32_t now_ms = AP_HAL::millis();
    uint32_t count;
    while ((count = _writebuf.peekbytes(_buffer, sizeof(_buffer))) > 0) {
        // unicast to the ground stations heard from. Broadcast frames are
        // not acknowledged nor retried, go at the lowest rate and wait for
        // the DTIM beacon when a station saves power
        bool to_client = false;
        bool sent = false;
        for (const auto &client : _clients) {
            if (client.addr.sin_port == 0 || now_ms - client.last_ms > CLIENT_TIMEOUT_MS) {
                continue;
            }
            to_client = true;
            if (sendto(accept_socket, _buffer, count, 0, (const struct sockaddr *)&client.addr, sizeof(client.addr)) > 0) {
                sent = true;
            }
        }
        if (!to_client) {
            // nobody yet: broadcast, for a ground station listening on the port
            struct sockaddr_in dest_addr {};
            dest_addr.sin_addr.s_addr = inet_addr("192.168.4.255");
            dest_addr.sin_family = AF_INET;
            dest_addr.sin_port = htons(UDP_PORT);
            sent = sendto(accept_socket, _buffer, count, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) > 0;
        }
        if (!sent) {
            // no room in the network stack: retry on the next loop
            return false;
        }
        _writebuf.advance(count);
    }
    return true;
}

size_t WiFiUdpDriver::_write(const uint8_t *buffer, size_t size)
{
    if (!_write_mutex.take_nonblocking()) {
        return 0;
    }
    size_t ret = _writebuf.write(buffer, size);
    _write_mutex.give();
    return ret;
}

void WiFiUdpDriver::_wifi_thread2(void *arg)
{
    WiFiUdpDriver *self = (WiFiUdpDriver *) arg;
    while (true) {
        // a datagram wakes the thread at once; otherwise the queued
        // telemetry is sent every 5 ms
        struct timeval tv = {
            .tv_sec = 0,
            .tv_usec = 5*1000,
        };
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(self->accept_socket, &rfds);
        int s = select(self->accept_socket + 1, &rfds, NULL, NULL, &tv);
        if (s > 0 && FD_ISSET(self->accept_socket, &rfds)) {
            self->read_all();
        }
        self->write_data();
    }
}

bool WiFiUdpDriver::_discard_input()
{
    return false;
}
