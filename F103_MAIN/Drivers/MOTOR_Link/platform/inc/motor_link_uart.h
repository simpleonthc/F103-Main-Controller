/*
 * motor_link_uart.h
 *
 *  Created on: Oct 29, 2026
 *      Author: pk
 */

#ifndef MOTOR_LINK_PLATFORM_INC_MOTOR_LINK_UART_H_
#define MOTOR_LINK_PLATFORM_INC_MOTOR_LINK_UART_H_

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <stm32f1xx_hal.h>
#include "MOTOR_Link_Types.h"
#include "MOTOR_Link.h"
#include <string.h>

typedef struct {
	UART_HandleTypeDef *huart;
	volatile uint8_t tx_flag;
	uint8_t tx_buffer[ML_TX_BUFFER_SIZE];
	uint8_t rx_dma_buffer[ML_RX_BUFFER_SIZE];
	uint8_t rx_buffer[ML_RX_BUFFER_SIZE];
	bool rxdiscard;
}ML_UARTInterface;

ML_Status ML_UARTWrite(const uint8_t *pData, size_t data_len);
ML_Status ML_UARTRead(uint8_t *pData, size_t data_len);
ML_Status ML_UARTStartReceive(void);

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
#endif /* MOTOR_LINK_PLATFORM_INC_MOTOR_LINK_UART_H_ */
