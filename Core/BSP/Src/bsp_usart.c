/**
 * bsp_usart.c
 *
 * Created on: Mar 2 2020
 *     Author: wx
 */

#include <stdbool.h>
#include "board_lib.h"
#include "master_task.h"
#include "bsp_usart.h"
#include "arm_control_task.h"

/* From other tasks (extern) */
extern queue_t *ref_UART_queue;
extern uint8_t ref_dma_buf[REF_DMA_BUF_SIZE];
extern uint8_t remote_raw_data[REMOTE_DATA_SIZE];

/* Private user code ---------------------------------------------------------*/

/**
 * @brief  UART receive complete callback.
 * @note   This function is called by the HAL library when a UART receive
 *         operation (via DMA or interrupt) has completed.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{

}

///**
//* @brief  UART receive half-complete callback.
//* @note   This function is called by the HAL library when a UART DMA
//*         reception has filled half of the buffer.
// */
//void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
//{
//	if (huart == &REFEREE_UART) {
//		referee_half_ISR(); // REFEREE UART ISR handler
//	}
//}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
	if (huart == &REFEREE_UART) {
		queue_append_bytes(ref_UART_queue, ref_dma_buf, size);

	    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	    vTaskNotifyGiveFromISR(referee_processing_task_handle,
	                           &xHigherPriorityTaskWoken);
	    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}

	else if (huart == &REMOTE_UART) {
		uint8_t header = remote_raw_data[0];
		if (header == REMOTE_HEADER) {
			remote_ISR();

		} else if (header == VTM_CHAIN_HEADER) {
			process_custom_controller_data();
		}

	}
}

void process_custom_controller_data() {
	uint16_t data_length = remote_raw_data[CC_DATA_LENGTH_OFFSET] | remote_raw_data[CC_DATA_LENGTH_OFFSET + 1];
	uint16_t cmd_id = remote_raw_data[CC_CMD_ID_OFFSET] | remote_raw_data[CC_CMD_ID_OFFSET + 1];
	size_t type_length = sizeof(float);

	if (cmd_id == CC_CMD_ID && data_length == CUSTOM_CONTROLLER_PKG_SIZE) {
		for (int i = 0; i < DAMIAO_JOINT_SIZE; i++){
			float* angle = (float*) &remote_raw_data[CC_DATA_OFFSET + type_length * i];
			joints[i].target_angle = map_motor_pos(*angle,
    				custom_controller_offset[i][0], custom_controller_offset[i][1],
    				joint_offset[i][0], joint_offset[i][1], joint_reverse[i]);
		}
	}
}

/**
 * This function starts the circular DMA for remote UART port
 */
HAL_StatusTypeDef remote_uart_start(void)
{
	memset(remote_raw_data, 0, REMOTE_DATA_SIZE);
    UART_HandleTypeDef *huart = &REMOTE_UART;

    if (huart->RxState != HAL_UART_STATE_READY)
        return HAL_BUSY;

    /* Start DMA reception with HAL helper */
    if (HAL_UART_Receive_DMA(huart, remote_raw_data, REMOTE_DATA_SIZE) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}

/**
 * This function starts the circular DMA for referee UART port
 */
HAL_StatusTypeDef ref_usart_start(UART_HandleTypeDef *huart,uint8_t *pData, uint16_t size, queue_t *uart_queue)
{
    /* Store & init queue (same behavior as before) */
    ref_UART_queue = uart_queue;
    queue_init(ref_UART_queue);

    if (huart->RxState != HAL_UART_STATE_READY)
        return HAL_BUSY;

    /* Start DMA reception */
    if (HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_UART, ref_dma_buf, size)) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

