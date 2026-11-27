/*
 * MOTOR_Link.h
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */

#ifndef MOTOR_LINK_CORE_INC_MOTOR_LINK_H_
#define MOTOR_LINK_CORE_INC_MOTOR_LINK_H_

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include "MOTOR_Link_Types.h"
#include "motor_link_uart.h"
#include "cobs.h"

void ML_MainHandlePacket(ML_Main *main, uint8_t *packet, size_t length, uint32_t currentTick);
ML_Status ML_MainDecodeTelemetry(ML_Main *self, uint8_t *buffer, size_t length);
ML_Status ML_sendTelemetry(ML_Driver *self);
ML_Status ML_MainSetVelocity(ML_Main *main);
ML_Status ML_MainSetAcceleration(ML_Main *main);
ML_Status ML_MainSetMotion(ML_Main *main);
void ML_MainConnectionUpdate(ML_Connection *self, uint32_t currentTick);
ML_Status ML_MainSendInit();


void ML_DriverHandlePacket(ML_Driver *driver, uint8_t *packet, size_t length, uint32_t currentTick);
ML_Status ML_DriversendTelemetry(ML_Driver *driver);
ML_Status ML_DriverSetVelocity(ML_Driver *driver, uint8_t *velocitydata, size_t length);
ML_Status ML_DriverSetAcceleration(ML_Driver *driver, uint8_t *accelerationdata, size_t length);
ML_Status ML_DriverSetMotion(ML_Driver *driver, uint8_t *motiondata, size_t length);
void ML_DriverConnectionUpdate(ML_Driver *driver, uint32_t currentTick);
ML_Status ML_DriverSendReady();

size_t ML_ProcessRx(ML_ProcessRX *rx, uint8_t byte);

/*
 * @brief:
 * @Param:
 * @retval:
 * */

#endif /* MOTOR_LINK_CORE_INC_MOTOR_LINK_H_ */
