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
 *  modules/uavcan/LICENSE
 *  modules/uavcan/libuavcan_drivers/linux/include/uavcan_linux/socketcan.hpp
 */


#pragma once

#include "AP_HAL_Linux.h"

#if HAL_NUM_CAN_IFACES

#include <AP_HAL/CANIface.h>
#include <AP_HAL/utility/RingBuffer.h>

#include <linux/can.h>

#include <atomic>
#include <string>
#include <memory>

namespace Linux {

#define CAN_MAX_POLL_ITERATIONS_COUNT 100

// the queues have a fixed size, so that the CAN threads do not use the heap
#define CAN_RX_QUEUE_SIZE 128
#define CAN_TX_QUEUE_SIZE 64

// frames that we give to the kernel before it confirms that they were sent.
// The kernel does not sort by priority, so keep this low
#define CAN_MAX_FRAMES_IN_SOCKET 2

class CANIface: public AP_HAL::CANIface {
public:
    CANIface(int index)
      : _self_index(index)
    { }

    ~CANIface() { }

    // Initialise CAN Peripheral
    bool init(const uint32_t bitrate) override;

    // Put frame into Tx FIFO returns negative on error, 0 on buffer full, 
    // 1 on successfully pushing a frame into FIFO
    int16_t send(const AP_HAL::CANFrame& frame, uint64_t tx_deadline,
                 CanIOFlags flags) override;

    // Receive frame from Rx Buffer, returns negative on error, 0 on nothing available, 
    // 1 on successfully poping a frame
    int16_t receive(AP_HAL::CANFrame& out_frame, uint64_t& out_timestamp_us,
                    CanIOFlags& out_flags) override;

    // Always return false, there's no busoff condition in Linux CAN
    bool is_busoff() const override
    {
        return false;
    }

    void flush_tx() override;

    void clear_rx() override;

    // Get total number of Errors discovered
    uint32_t getErrorCount() const override;

    // returns true if init was successfully called
    bool is_initialized() const override;

    /******************************************
     * Select Method                          *
     * ****************************************/
    // wait until selected event is available, false when timed out waiting else true
    bool select(bool &read, bool &write,
                const AP_HAL::CANFrame* const pending_tx,
                uint64_t blocking_deadline) override;
    
    // setup event handle for waiting on events
    bool set_event_handle(AP_HAL::BinarySemaphore *handle) override;

    // fetch stats text and return the size of the same,
    // results available via @SYS/can0_stats.txt or @SYS/can1_stats.txt 
    void get_stats(ExpandingString &str) override;

    // statistics for the log
    const bus_stats_t *get_statistics(void) const override { return &stats; }

private:
    // thread that waits for frames, confirmations and errors on the socket
    void _io_thread();

    void _pollWrite();

    bool _pollRead();

    int _write(const AP_HAL::CANFrame& frame) const;

    int _read(AP_HAL::CANFrame& frame, uint64_t& ts_usec, bool& loopback) const;

    bool _confirmSentFrame(const AP_HAL::CANFrame& frame);

    void _checkLostFrames();

    bool _hasReadyTx();

    bool _hasReadyRx();

    int _openSocket(const std::string& iface_name);

    void _updateDownStatus(int error);

    bool _interfaceIsUp() const;

    std::atomic<bool> _down;
    bool _initialized;

    int _fd = -1;

    const uint8_t _self_index;

    char _iface_name[16];

    uint32_t _tx_frame_counter;
    std::atomic<AP_HAL::BinarySemaphore *> sem_handle;

    // binary heap, the frame with the highest priority is first
    CanTxItem _tx_queue[CAN_TX_QUEUE_SIZE];
    uint16_t _tx_queue_len;

    ObjectBuffer<CanRxItem> _rx_queue{CAN_RX_QUEUE_SIZE};

    // frames in the kernel that are not confirmed, the oldest is first
    struct {
        uint32_t id;
        bool loopback;
    } _in_socket[CAN_MAX_FRAMES_IN_SOCKET];
    uint8_t _num_in_socket;
    uint64_t _last_socket_write_us;

    struct bus_stats : public AP_HAL::CANIface::bus_stats_t {
        uint32_t tx_confirmed;
        uint32_t tx_lost;
        uint32_t num_downs;
    } stats;

protected:
    bool add_to_rx_queue(const CanRxItem &rx_item) override {
        WITH_SEMAPHORE(sem);
        if (!_rx_queue.push(rx_item)) {
            stats.rx_overflow++;
            return false;
        }
        return true;
    }

    int8_t get_iface_num(void) const override {
        return _self_index;
    }
    HAL_Semaphore sem;
};

}

#endif //#if HAL_NUM_CAN_IFACES
