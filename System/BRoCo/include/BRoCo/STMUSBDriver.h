/*
 * STMUSBDriver.h
 *
 *  Created on: Jan 28, 2026
 *      Author: Gemini
 */

#ifndef LIBRARIES_ROCO_SRC_STMUSBDRIVER_H_
#define LIBRARIES_ROCO_SRC_STMUSBDRIVER_H_

#include "Build/Build.h"

#ifdef BUILD_WITH_STMUSB

#include "BRoCo/IODriver.h"
#include "BRoCo/Thread.h"

#include <cstdint>
#include <functional>

#define USB_BUFFER_SIZE 2048

/**
 * @brief IODriver implementation for STM32 USB CDC (Virtual COM Port).
 * 
 * This class allows the NetworkBus to communicate over USB instead of UART.
 * It inherits from Thread to process incoming data in the background.
 */
class STMUSBDriver : public IODriver, public Thread {
public:
    STMUSBDriver();
    virtual ~STMUSBDriver();

    // IODriver interface implementation
    void receive(const std::function<void(uint8_t sender_id, uint8_t* buffer, uint32_t length)> &receiver) override;
    void transmit(uint8_t* buffer, uint32_t length) override;

    // Thread interface implementation
    void init() override;
    void loop() override;

    /**
     * @brief Static method to be called from the C-based USB interrupt (usbd_cdc_if.c).
     * This pushes raw data into the driver's internal ring buffer.
     */
    static void writeToBuffer(uint8_t* buffer, uint32_t length);

private:
    std::function<void(uint8_t sender_id, uint8_t* buffer, uint32_t length)> receiver_func;

    static uint8_t rx_buffer[USB_BUFFER_SIZE];
    static volatile uint32_t rx_head;
    static volatile uint32_t rx_tail;
};

/*
 * C-Compatible Wrapper
 * This allows the C code in usbd_cdc_if.c to call the C++ static method.
 */
#ifdef __cplusplus
extern "C" {
#endif

void STMUSBDriver_writeToBuffer(uint8_t* buffer, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif /* BUILD_WITH_STMUSB */

#endif /* LIBRARIES_ROCO_SRC_STMUSBDRIVER_H_ */
