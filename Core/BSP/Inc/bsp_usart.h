/**
 * bsp_usart.h
 *
 * Created on: Mar 2 2020
 *     Author: Raghav Bhardwaj
 */

/** Instructions
 * 1) Configure USARTx and the corresponding DMA in CubeMX. Refer to instructions on GitHub.
 * 2) Include this header file.
 * 3) Start circular DMA process for detecting received data using usart_start(). Note
 *    that this function is blocking so this should be started in a freeRTOS task. Call
 *    this after all peripherals have been initialized.
 * 4) Define usart_ISR() somewhere in the code to respond to received data on USARTx.
 * 5) Whenever the DMA received data, the ISR will be triggered. To get the buffer of
 *    raw received data, use the usart_get_data() function.
 * 6) To sent data on the USARTx port, use the usart_send_data() function.
 */

#ifndef INC_BSP_USART_H_
#define INC_BSP_USART_H_

#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_uart.h"
#include "usart.h"

#define REMOTE_HEADER 		0xA9
#define VTM_CHAIN_HEADER 	0xA5
#define CC_CMD_ID			0x302

#define CUSTOM_CONTROLLER_PKG_SIZE	39
#define CUSTOM_CONTROLLER_DATA_SIZE 30
#define CC_DATA_LENGTH_OFFSET		1
#define CC_CMD_ID_OFFSET			5
#define CC_DATA_OFFSET				7

void process_custom_controller_data();
HAL_StatusTypeDef remote_uart_start(void);
HAL_StatusTypeDef ref_usart_start(UART_HandleTypeDef *huart,uint8_t *pData, uint16_t Size,queue_t *uart_queue);

#endif
