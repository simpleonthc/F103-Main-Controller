/*
 * motor_link_uart.c
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */

#include "motor_link_uart.h"
extern ML_UARTInterface ML_MainUART;
extern ML_Main ML_MasterInstance;
extern ML_ProcessRX rxInstance;

volatile HAL_StatusTypeDef rx_start_status;
volatile uint32_t rx_start_fail = 0;
volatile uint32_t rx_error_count = 0;
volatile uint32_t rx_last_error = 0;

ML_Status ML_UARTWrite(const uint8_t *pData, size_t data_len)
{
	if (pData == NULL || data_len == 0 ||
		data_len > sizeof(ML_MainUART.tx_buffer))
		return ML_INVALID_PARAM;

    if (ML_MainUART.tx_flag == 0)
        return ML_TX_BUSY;

    ML_MainUART.tx_flag = 0;
    memcpy(ML_MainUART.tx_buffer, pData, data_len);
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(ML_MainUART.huart,
    		ML_MainUART.tx_buffer,
			(uint16_t)data_len);

    if (status != HAL_OK) {
    	ML_MainUART.tx_flag = 1;
        return ML_TX_ERROR;
    }

    return ML_OK;
}

ML_Status ML_UARTStartReceive(void) {
	rx_start_status = HAL_UARTEx_ReceiveToIdle_DMA(
	    ML_MainUART.huart,
	    ML_MainUART.rx_dma_buffer,
	    sizeof(ML_MainUART.rx_dma_buffer)
	);

	if (rx_start_status != HAL_OK)
	{
	    rx_start_fail++;
	    return ML_ERROR;
	}
    __HAL_DMA_DISABLE_IT(ML_MainUART.huart->hdmarx, DMA_IT_HT);

    return ML_OK;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == ML_MainUART.huart)
    {
        if (huart->RxState == HAL_UART_STATE_READY)
        {
            ML_UARTStartReceive();
        }
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,
                                uint16_t Size)
{
    if (huart->Instance == ML_MainUART.huart->Instance) {
    	uint8_t data[ML_RX_BUFFER_SIZE];
    	memcpy(data, ML_MainUART.rx_dma_buffer, Size);
    	ML_UARTStartReceive();
        for (uint16_t i = 0; i < Size; i++) {
            size_t len = ML_ProcessRx(
                &rxInstance,
                data[i]
            );

            if (len > 0) {
				ML_MainHandlePacket(
					&ML_MasterInstance,
					rxInstance.buffer,
					len,
					HAL_GetTick()
				);
            }
        }

    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == ML_MainUART.huart->Instance) {
		ML_MainUART.tx_flag = 1;
	}
}
