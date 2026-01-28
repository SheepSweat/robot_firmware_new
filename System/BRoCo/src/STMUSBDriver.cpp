/*
 * STMUSBDriver.cpp
 *
 *  Created on: Jan 28, 2026
 *      Author: Gemini
 */

#include "BRoCo/STMUSBDriver.h"

#ifdef BUILD_WITH_STMUSB

#include "usbd_cdc_if.h"
#include "cmsis_os.h"
#include <cstring>

/* -------------------------------------------------------------------------- */
/* Static Member Initialization                                               */
/* -------------------------------------------------------------------------- */
uint8_t STMUSBDriver::rx_buffer[USB_BUFFER_SIZE];
volatile uint32_t STMUSBDriver::rx_head = 0;
volatile uint32_t STMUSBDriver::rx_tail = 0;

/* -------------------------------------------------------------------------- */
/* C-Compatible Wrapper Implementation                                        */
/* -------------------------------------------------------------------------- */
extern "C" {
    void STMUSBDriver_writeToBuffer(uint8_t* buffer, uint32_t length) {
        STMUSBDriver::writeToBuffer(buffer, length);
    }
}

/* -------------------------------------------------------------------------- */
/* Constructor / Destructor                                                   */
/* -------------------------------------------------------------------------- */
STMUSBDriver::STMUSBDriver() : Thread("STMUSBDriver", osPriorityNormal) {
    // Initialize buffer indices
    rx_head = 0;
    rx_tail = 0;
}

STMUSBDriver::~STMUSBDriver() {
}

/* -------------------------------------------------------------------------- */
/* Thread & Init Logic                                                        */
/* -------------------------------------------------------------------------- */
void STMUSBDriver::init() {
    // Start the thread that processes the ring buffer
    start();
}

void STMUSBDriver::loop() {
    while (1) {
        // Snapshot indices to avoid race conditions during calculation
        uint32_t head = rx_head;
        uint32_t tail = rx_tail;

        if (head != tail) {
            uint32_t len = 0;
            // Use a temporary buffer to chunk data for the NetworkBus
            // 256 is typical for NetworkBus frames, but we can go larger
            uint8_t temp_buf[256]; 
            uint32_t max_read = sizeof(temp_buf);

            // Calculate available data
            uint32_t available;
            if (head >= tail) {
                available = head - tail;
            } else {
                available = (USB_BUFFER_SIZE - tail) + head;
            }

            // Cap read at temp buffer size
            if (available > max_read) {
                available = max_read;
            }

            // Read from Ring Buffer
            if (head > tail) {
                // Contiguous read
                memcpy(temp_buf, (uint8_t*)&rx_buffer[tail], available);
                rx_tail = tail + available;
            } else {
                // Wrapped read
                uint32_t chunk1 = USB_BUFFER_SIZE - tail;
                if (available <= chunk1) {
                    // Only read up to end of buffer
                    memcpy(temp_buf, (uint8_t*)&rx_buffer[tail], available);
                    rx_tail = tail + available;
                } else {
                    // Read chunk1 (end) + chunk2 (start)
                    uint32_t chunk2 = available - chunk1;
                    memcpy(temp_buf, (uint8_t*)&rx_buffer[tail], chunk1);
                    memcpy(temp_buf + chunk1, (uint8_t*)&rx_buffer[0], chunk2);
                    rx_tail = chunk2;
                }
            }

            // Dispatch to NetworkBus
            if (receiver_func) {
                // ID 0 represents the PC/Host
                receiver_func(0, temp_buf, available);
            }
        }

        // Yield to allow other tasks to run. 
        // 5ms latency is acceptable for most commands; decrease for higher performance.
        osDelay(2); 
    }
}

/* -------------------------------------------------------------------------- */
/* IODriver Interface Implementation                                          */
/* -------------------------------------------------------------------------- */
void STMUSBDriver::receive(const std::function<void(uint8_t sender_id, uint8_t* buffer, uint32_t length)> &receiver) {
    this->receiver_func = receiver;
}

void STMUSBDriver::transmit(uint8_t* buffer, uint32_t length) {
    // Basic blocking transmission with timeout
    uint8_t result = USBD_BUSY;
    uint32_t start_tick = HAL_GetTick();
    uint32_t timeout = 10; // ms

    // Attempt to transmit
    while (result == USBD_BUSY) {
        result = CDC_Transmit_FS(buffer, length);
        
        if (result == USBD_OK) {
            break;
        }

        if ((HAL_GetTick() - start_tick) > timeout) {
            break; 
        }
        
        // Short yield to let USB interrupts process
        osDelay(1); 
    }
}

/* -------------------------------------------------------------------------- */
/* Interrupt Handler Hook                                                     */
/* -------------------------------------------------------------------------- */
void STMUSBDriver::writeToBuffer(uint8_t* buffer, uint32_t length) {
    for (uint32_t i = 0; i < length; i++) {
        uint32_t next_head = (rx_head + 1) % USB_BUFFER_SIZE;
        
        // Prevent buffer overwrite
        if (next_head != rx_tail) {
            rx_buffer[rx_head] = buffer[i];
            rx_head = next_head;
        } else {
            // Buffer overflow: Drop byte
            break;
        }
    }
}

#endif /* BUILD_WITH_STMUSB */
