/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

/*
 * Many thanks to members of the UAVCAN project:
 *  Pavel Kirienko <pavel.kirienko@gmail.com>
 *  Ilia Sheremet <illia.sheremet@gmail.com>
 *
 *  license info can be found in the uavcan submodule located:
 *  modules/uavcan/libuavcan_drivers/linux/include/uavcan_linux/socketcan.hpp
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/system.h>

#if HAL_NUM_CAN_IFACES

#include "CANSocketIface.h"

#include <unistd.h>
#include <fcntl.h>

#include <sys/socket.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <net/if.h>
#include <linux/can/raw.h>
#include <linux/sock_diag.h>
#include <poll.h>
#include <algorithm>
#include <cstring>
#include "Scheduler.h"
#include <AP_CANManager/AP_CANManager.h>
#include <AP_Common/ExpandingString.h>

extern const AP_HAL::HAL& hal;

using namespace Linux;

static can_frame makeSocketCanFrame(const AP_HAL::CANFrame& uavcan_frame)
{
    can_frame sockcan_frame { uavcan_frame.id& AP_HAL::CANFrame::MaskExtID, uavcan_frame.dlc, { } };
    std::copy(uavcan_frame.data, uavcan_frame.data + uavcan_frame.dlc, sockcan_frame.data);
    if (uavcan_frame.isExtended()) {
        sockcan_frame.can_id |= CAN_EFF_FLAG;
    }
    if (uavcan_frame.isErrorFrame()) {
        sockcan_frame.can_id |= CAN_ERR_FLAG;
    }
    if (uavcan_frame.isRemoteTransmissionRequest()) {
        sockcan_frame.can_id |= CAN_RTR_FLAG;
    }
    return sockcan_frame;
}

static AP_HAL::CANFrame makeUavcanFrame(const can_frame& sockcan_frame)
{
    AP_HAL::CANFrame uavcan_frame(sockcan_frame.can_id & CAN_EFF_MASK, sockcan_frame.data, sockcan_frame.can_dlc);
    if (sockcan_frame.can_id & CAN_EFF_FLAG) {
        uavcan_frame.id |= AP_HAL::CANFrame::FlagEFF;
    }
    if (sockcan_frame.can_id & CAN_ERR_FLAG) {
        uavcan_frame.id |= AP_HAL::CANFrame::FlagERR;
    }
    if (sockcan_frame.can_id & CAN_RTR_FLAG) {
        uavcan_frame.id |= AP_HAL::CANFrame::FlagRTR;
    }
    return uavcan_frame;
}

bool CANIface::is_initialized() const
{
    return _initialized;
}

int CANIface::_openSocket(const std::string& iface_name)
{
    errno = 0;

    int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) {
        return s;
    }

    std::shared_ptr<void> defer(&s, [](int* fd) { if (*fd >= 0) close(*fd); });
    const int ret = s;

    // Detect the iface index
    auto ifr = ifreq();
    if (iface_name.length() >= IFNAMSIZ) {
        errno = ENAMETOOLONG;
        return -1;
    }
    std::strncpy(ifr.ifr_name, iface_name.c_str(), iface_name.length());
    if (ioctl(s, SIOCGIFINDEX, &ifr) < 0 || ifr.ifr_ifindex < 0) {
        return -1;
    }

    // Bind to the specified CAN iface
    {
        auto addr = sockaddr_can();
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            return -1;
        }
    }

    // Configure
    {
        const int on = 1;
        // Timestamping
        if (setsockopt(s, SOL_SOCKET, SO_TIMESTAMP, &on, sizeof(on)) < 0) {
            return -1;
        }
        // Socket loopback
        if (setsockopt(s, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &on, sizeof(on)) < 0) {
            return -1;
        }
        // Non-blocking
        if (fcntl(s, F_SETFL, O_NONBLOCK) < 0) {
            return -1;
        }
    }

    // Validate the resulting socket
    {
        int socket_error = 0;
        socklen_t errlen = sizeof(socket_error);
        getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<void*>(&socket_error), &errlen);
        if (socket_error != 0) {
            errno = socket_error;
            return -1;
        }
    }
    s = -1;
    return ret;
}

int16_t CANIface::send(const AP_HAL::CANFrame& frame, const uint64_t tx_deadline,
                       const CANIface::CanIOFlags flags)
{
    CanTxItem tx_item {};
    tx_item.frame = frame;
    if (flags & Loopback) {
        tx_item.loopback = true;
    }
    if (flags & AbortOnError) {
        tx_item.abort_on_error = true;
    }
    tx_item.setup = true;
    tx_item.deadline = tx_deadline;
    WITH_SEMAPHORE(sem);
    stats.tx_requests++;
    if (_tx_queue_len >= ARRAY_SIZE(_tx_queue)) {
        // make space if the first frame is too old
        _pollWrite();
    }
    if (_tx_queue_len >= ARRAY_SIZE(_tx_queue)) {
        stats.tx_overflow++;
        return 0;
    }
    tx_item.index = _tx_frame_counter++;
    _tx_queue[_tx_queue_len++] = tx_item;
    std::push_heap(_tx_queue, _tx_queue + _tx_queue_len);
    _pollWrite();
    return AP_HAL::CANIface::send(frame, tx_deadline, flags);
}

int16_t CANIface::receive(AP_HAL::CANFrame& out_frame, uint64_t& out_timestamp_us,
                          CANIface::CanIOFlags& out_flags)
{
    {
        WITH_SEMAPHORE(sem);
        CanRxItem rx;
        if (!_rx_queue.pop(rx)) {
            return 0;
        }
        out_frame        = rx.frame;
        out_timestamp_us = rx.timestamp_us;
        out_flags        = rx.flags;
    }
    return AP_HAL::CANIface::receive(out_frame, out_timestamp_us, out_flags);
}

bool CANIface::_hasReadyTx()
{
    WITH_SEMAPHORE(sem);
    return _tx_queue_len > 0 && _num_in_socket < ARRAY_SIZE(_in_socket);
}

bool CANIface::_hasReadyRx()
{
    WITH_SEMAPHORE(sem);
    return _rx_queue.available() > 0;
}

uint32_t CANIface::getErrorCount() const
{
    return stats.rx_errors + stats.tx_rejected;
}

void CANIface::_pollWrite()
{
    WITH_SEMAPHORE(sem);
    while (_hasReadyTx()) {
        const CanTxItem &tx = _tx_queue[0];
        const uint64_t curr_time = AP_HAL::micros64();
        if (tx.deadline >= curr_time) {
            const int res = _write(tx.frame);
            if (res == 1) {                   // Transmitted successfully
                _in_socket[_num_in_socket].id = tx.frame.id;
                _in_socket[_num_in_socket].loopback = tx.loopback;
                _num_in_socket++;
                _last_socket_write_us = curr_time;
                stats.tx_success++;
                stats.last_transmit_us = curr_time;
            } else if (res == 0) {            // Not transmitted, nor is it an error
                stats.tx_overflow++;
                break;                        // Leaving the loop, the frame remains enqueued for the next retry
            } else {                          // Transmission error
                _updateDownStatus(errno);
                stats.tx_rejected++;
            }
        } else {
            stats.tx_timedout++;
        }

        // Removing the frame from the queue even if transmission failed
        std::pop_heap(_tx_queue, _tx_queue + _tx_queue_len);
        _tx_queue_len--;
    }
}

/*
  read all frames that are ready. Return true if there is a new frame for the
  driver
 */
bool CANIface::_pollRead()
{
    bool new_frame = false;
    for (uint8_t i=0; i<CAN_MAX_POLL_ITERATIONS_COUNT; i++) {
        CanRxItem rx;
        bool loopback = false;
        const int res = _read(rx.frame, rx.timestamp_us, loopback);
        if (res == 0) {
            break;
        }
        WITH_SEMAPHORE(sem);
        if (res < 0) {
            _updateDownStatus(errno);
            stats.rx_errors++;
            break;
        }
        if (loopback) {           // We receive loopback for all CAN frames
            stats.tx_confirmed++;
            if (!_confirmSentFrame(rx.frame)) {
                continue;
            }
            rx.flags |= Loopback;
        }
        if (_rx_queue.push(rx)) {
            stats.rx_received++;
            new_frame = true;
        } else {
            stats.rx_overflow++;
        }
    }
    return new_frame;
}

/*
  the only place that waits for the socket. The drivers wait for the event
  handle, which can belong to more than one interface
 */
void CANIface::_io_thread()
{
    while (true) {
        // frames can wait for space in the kernel, there is no event for this
        const int timeout_ms = _hasReadyTx() ? 1 : 100;
        struct pollfd pfd { _fd, POLLIN, 0 };
        const int ret = poll(&pfd, 1, timeout_ms);

        bool new_frame = false;
        if (ret > 0 && (pfd.revents & POLLIN)) {
            new_frame = _pollRead();
        }
        if ((ret < 0 && errno != EINTR) || (ret > 0 && (pfd.revents & (POLLERR|POLLHUP|POLLNVAL)))) {
            int error = 0;
            socklen_t errlen = sizeof(error);
            if (getsockopt(_fd, SOL_SOCKET, SO_ERROR, &error, &errlen) == 0) {
                _updateDownStatus(error);
            }
            // never spin on an error that does not go away
            hal.scheduler->delay_microseconds(10000);
        }
        if (_down && _interfaceIsUp()) {
            _down = false;
        }

        _checkLostFrames();
        _pollWrite();

        AP_HAL::BinarySemaphore *handle = sem_handle;
        if (new_frame && handle != nullptr) {
            handle->signal();
        }
    }
}

int CANIface::_write(const AP_HAL::CANFrame& frame) const
{
    if (_fd < 0) {
        return -1;
    }
    errno = 0;

    const can_frame sockcan_frame = makeSocketCanFrame(frame);

    const int res = write(_fd, &sockcan_frame, sizeof(sockcan_frame));
    if (res <= 0) {
        if (errno == ENOBUFS || errno == EAGAIN) {  // Writing is not possible atm, not an error
            return 0;
        }
        return res;
    }
    if (res != sizeof(sockcan_frame)) {
        return -1;
    }
    return 1;
}


int CANIface::_read(AP_HAL::CANFrame& frame, uint64_t& timestamp_us, bool& loopback) const
{
    if (_fd < 0) {
        return -1;
    }
    auto iov = iovec();
    auto sockcan_frame = can_frame();
    iov.iov_base = &sockcan_frame;
    iov.iov_len  = sizeof(sockcan_frame);
    union {
        uint8_t data[CMSG_SPACE(sizeof(::timeval))];
        struct cmsghdr align;
    } control;

    auto msg = msghdr();
    msg.msg_iov    = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control.data;
    msg.msg_controllen = sizeof(control.data);

    const int res = recvmsg(_fd, &msg, MSG_DONTWAIT);
    if (res <= 0) {
        return (res < 0 && errno == EWOULDBLOCK) ? 0 : -1;
    }
    /*
     * Flags
     */
    loopback = (msg.msg_flags & static_cast<int>(MSG_CONFIRM)) != 0;

    frame = makeUavcanFrame(sockcan_frame);
    /*
     * Timestamp
     */
    timestamp_us = AP_HAL::micros64();
    return 1;
}

// wait up to one second until all frames are sent, only to be used for testing
void CANIface::flush_tx()
{
    for (uint16_t i=0; i<1000 && !_down; i++) {
        {
            WITH_SEMAPHORE(sem);
            if (_tx_queue_len == 0 && _num_in_socket == 0) {
                return;
            }
        }
        hal.scheduler->delay_microseconds(1000);
    }
}

void CANIface::clear_rx()
{
    WITH_SEMAPHORE(sem);
    _rx_queue.clear();
}

/*
  the kernel sent one of our frames. Return true if the driver wants to have it
  back
 */
bool CANIface::_confirmSentFrame(const AP_HAL::CANFrame& frame)
{
    if (_num_in_socket == 0) {
        return false;
    }
    uint8_t idx = 0;
    for (uint8_t i=0; i<_num_in_socket; i++) {
        if (_in_socket[i].id == frame.id) {
            idx = i;
            break;
        }
    }
    const bool loopback = _in_socket[idx].loopback && _in_socket[idx].id == frame.id;
    for (uint8_t i=idx+1; i<_num_in_socket; i++) {
        _in_socket[i-1] = _in_socket[i];
    }
    _num_in_socket--;
    return loopback;
}

/*
  the kernel drops the frames in the controller without a confirmation when the
  interface restarts after bus-off. Without this check these frames would block
  the transmission for ever
 */
void CANIface::_checkLostFrames()
{
    WITH_SEMAPHORE(sem);
    if (_num_in_socket == 0 || AP_HAL::micros64() - _last_socket_write_us < 100000) {
        return;
    }
    uint32_t meminfo[SK_MEMINFO_VARS] {};
    socklen_t len = sizeof(meminfo);
    if (getsockopt(_fd, SOL_SOCKET, SO_MEMINFO, meminfo, &len) == 0 &&
        meminfo[SK_MEMINFO_WMEM_ALLOC] != 0) {
        // still in the kernel, the bus may have no other node
        return;
    }
    stats.tx_lost += _num_in_socket;
    _num_in_socket = 0;
}

void CANIface::_updateDownStatus(int error)
{
    if (!_down && (error == ENETDOWN || error == ENODEV)) {
        _down = true;
        stats.num_downs++;
    }
}

bool CANIface::_interfaceIsUp() const
{
    struct ifreq ifr {};
    static_assert(sizeof(_iface_name) <= sizeof(ifr.ifr_name), "interface name is too long");
    memcpy(ifr.ifr_name, _iface_name, sizeof(_iface_name));
    return ioctl(_fd, SIOCGIFFLAGS, &ifr) == 0 && (ifr.ifr_flags & IFF_UP) != 0;
}

bool CANIface::init(const uint32_t bitrate)
{
    if (_initialized) {
        return _initialized;
    }
#if HAL_LINUX_USE_VIRTUAL_CAN
    snprintf(_iface_name, sizeof(_iface_name), "vcan%u", _self_index);
#else
    snprintf(_iface_name, sizeof(_iface_name), "can%u", _self_index);
#endif
    bitrate_ = bitrate;
    // TODO: Add possibility change bitrate
    _fd = _openSocket(_iface_name);
    if (_fd < 0) {
        return false;
    }
    _initialized = hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&CANIface::_io_thread, void),
                                                _iface_name, 4096, AP_HAL::Scheduler::PRIORITY_CAN, 0);
    if (!_initialized) {
        close(_fd);
        _fd = -1;
    }
    return _initialized;
}

bool CANIface::select(bool &read_select, bool &write_select,
                        const AP_HAL::CANFrame* const pending_tx, uint64_t blocking_deadline)
{
    if (!write_select) {
        // only the reader waits, the write queue takes frames at once. The
        // handle can have a signal from a frame that was read before
        AP_HAL::BinarySemaphore *handle = sem_handle;
        while (handle != nullptr && !_hasReadyRx()) {
            const uint64_t now_us = AP_HAL::micros64();
            if (now_us >= blocking_deadline ||
                !handle->wait(blocking_deadline - now_us)) {
                break;
            }
        }
    }

    // Writing the output masks
    read_select = _hasReadyRx();      // Readability depends only on RX buf, even if down
    {
        WITH_SEMAPHORE(sem);
        write_select = !_down && _tx_queue_len < ARRAY_SIZE(_tx_queue);
    }

    // Return value is irrelevant as long as it's non-negative
    return true;
}

bool CANIface::set_event_handle(AP_HAL::BinarySemaphore *handle)
{
    sem_handle = handle;
    return true;
}


void CANIface::get_stats(ExpandingString &str)
{
    str.printf("tx_requests:    %u\n"
               "tx_rejected:    %u\n"
               "tx_overflow:    %u\n"
               "tx_confirmed:   %u\n"
               "tx_success:     %u\n"
               "tx_timedout:    %u\n"
               "tx_lost:        %u\n"
               "rx_received:    %u\n"
               "rx_overflow:    %u\n"
               "rx_errors:      %u\n"
               "num_downs:      %u\n",
               stats.tx_requests,
               stats.tx_rejected,
               stats.tx_overflow,
               stats.tx_confirmed,
               stats.tx_success,
               stats.tx_timedout,
               stats.tx_lost,
               stats.rx_received,
               stats.rx_overflow,
               stats.rx_errors,
               stats.num_downs);
}

#endif
