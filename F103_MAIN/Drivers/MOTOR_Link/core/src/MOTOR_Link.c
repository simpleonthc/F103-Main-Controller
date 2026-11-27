/*
 * Motor_Link.c
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */
#include "MOTOR_Link.h"

//#define databuf_len 16
//#define databuf_overhead 2
//uint8_t databuf[databuf_len];
//uint8_t encodedbuf[databuf_len + databuf_overhead];
//uint8_t uart_tx_status;
#define DECODED_TELEMETRY_SIZE 12
#define DECODED_VELOCITY_SIZE 5
#define DECODED_ACCELERATION_SIZE 5
#define DECODED_MOTION_SIZE 9

#define ML_TIMEOUT_MS       150U
#define ML_INIT_INTERVAL_MS  50U
/**************************************************************
 ************ Functions for Main controller side **************
 **************************************************************/
void ML_MainHandlePacket(ML_Main *main, uint8_t *packet, size_t length, uint32_t currentTick) {
	switch(packet[0]) {
//	case (ML_READY):
//		if (main->connection.state == ML_CONNECTING) {
//		        main->connection.state = ML_CONNECTED;
//		        main->connection.last_rx_tick = currentTick;
//		    }
//		break;
	case (ML_ID_TELEMETRY):
//		if (ML_MainDecodeTelemetry(main, packet, length) == ML_OK) {
//			if (main->connection.state == ML_CONNECTED) {
//				main->connection.last_rx_tick = currentTick;
//			}
//		}
		ML_MainDecodeTelemetry(main, packet, length);
		break;
	}
}

ML_Status ML_MainSendInit() {
	uint8_t databuf[1];
	uint8_t encodedbuf[3];
	databuf[0] = ML_INIT;
	size_t encodedSize = encodeCOBS(databuf, 1, encodedbuf, 3, true);
	return ML_UARTWrite(encodedbuf, encodedSize);
}
ML_Status ML_MainDecodeTelemetry(ML_Main *main,
                             uint8_t *telemetryData,
                             size_t length)
{
    if (length != DECODED_TELEMETRY_SIZE)
        return ML_ERROR;

    main->telemetry.ML_Left_Velocity =
        (int16_t)((uint16_t)telemetryData[1] |
                 ((uint16_t)telemetryData[2] << 8));

    main->telemetry.ML_Right_Velocity =
        (int16_t)((uint16_t)telemetryData[3] |
                 ((uint16_t)telemetryData[4] << 8));

    main->telemetry.VBAT   = telemetryData[5];
    main->telemetry.FAULT  = telemetryData[6];
    main->telemetry.STATUS = telemetryData[7];

    main->telemetry.DISTANCE =
    		(int32_t)((uint32_t)telemetryData[8]         |
    				 ((uint32_t)telemetryData[9]  << 8 ) |
					 ((uint32_t)telemetryData[10] << 16) |
					 ((uint32_t)telemetryData[11] << 24) );

    return ML_OK;
}

ML_Status ML_MainSetVelocity(ML_Main *main) {
	uint8_t databuf[5];
	uint8_t encodedbuf[7];
	databuf[0] = ML_SET_VELOCITY;
	databuf[1] = (uint8_t)(main->command.ML_Left_Velocity  &  0xFF);
	databuf[2] = (uint8_t)(main->command.ML_Left_Velocity  >> 8); ;
	databuf[3] = (uint8_t)(main->command.ML_Right_Velocity &  0xFF);
	databuf[4] = (uint8_t)(main->command.ML_Right_Velocity >> 8);
	size_t encodedSize = encodeCOBS(databuf, 5, encodedbuf, 7, true);

	return ML_UARTWrite(encodedbuf, encodedSize);
}

ML_Status ML_MainSetAcceleration(ML_Main *main) {
	uint8_t databuf[5];
	uint8_t encodedbuf[7];
	databuf[0] = ML_SET_ACCELERATION;
	databuf[1] = (uint8_t)(main->command.ML_Left_Acceleration  &  0xFF);
	databuf[2] = (uint8_t)(main->command.ML_Left_Acceleration  >> 8); ;
	databuf[3] = (uint8_t)(main->command.ML_Right_Acceleration &  0xFF);
	databuf[4] = (uint8_t)(main->command.ML_Right_Acceleration >> 8);
	size_t encodedSize = encodeCOBS(databuf, 5, encodedbuf, 7, true);

	return ML_UARTWrite(encodedbuf, encodedSize);
}

ML_Status ML_MainSetMotion(ML_Main *main) {
	uint8_t databuf[9];
	uint8_t encodedbuf[11];
	databuf[0] = ML_SET_MOTION;

	databuf[1] = (uint8_t)(main->command.ML_Left_Acceleration  &  0xFF);
	databuf[2] = (uint8_t)(main->command.ML_Left_Acceleration  >> 8); ;
	databuf[3] = (uint8_t)(main->command.ML_Right_Acceleration &  0xFF);
	databuf[4] = (uint8_t)(main->command.ML_Right_Acceleration >> 8);

	databuf[5] = (uint8_t)(main->command.ML_Left_Velocity  &  0xFF);
	databuf[6] = (uint8_t)(main->command.ML_Left_Velocity  >> 8); ;
	databuf[7] = (uint8_t)(main->command.ML_Right_Velocity &  0xFF);
	databuf[8] = (uint8_t)(main->command.ML_Right_Velocity >> 8);

	size_t encodedSize = encodeCOBS(databuf, 9, encodedbuf, 11, true);

	return ML_UARTWrite(encodedbuf, encodedSize);
}

void ML_MainConnectionUpdate(ML_Connection *self, uint32_t currentTick) {
	switch (self->state) {
		case ML_DISCONNECTED:
			self->state = ML_CONNECTING;
			self->last_init_tick = currentTick;
			break;

		case ML_CONNECTING:
			if (currentTick - self->last_init_tick >= ML_INIT_INTERVAL_MS) {
				if (ML_MainSendInit() == ML_OK){
					self->last_init_tick = currentTick;
				}
			}
			break;

		case ML_CONNECTED:
			if (currentTick - self->last_rx_tick >= ML_TIMEOUT_MS) {
				self->state = ML_DISCONNECTED;
			}
			break;
	}
}


/**************************************************************
 ************ Functions for Driver controller side ************
 **************************************************************/
void ML_DriverHandlePacket(ML_Driver *driver, uint8_t *packet, size_t length, uint32_t currentTick)
{
	switch(packet[0]) {
//		case ML_INIT:
//			driver->connection.state = ML_CONNECTED;
//			driver->connection.last_rx_tick = currentTick;
//			driver->connection.ready_pending = true;
//			break;
		case (ML_SET_VELOCITY):
//			if (driver->connection.state == ML_CONNECTED) {
//				ML_DriverSetVelocity(driver, packet, length);
//				driver->connection.last_rx_tick = currentTick;
//			}
			ML_DriverSetVelocity(driver, packet, length);
			break;
		case (ML_SET_ACCELERATION):
//			if (driver->connection.state == ML_CONNECTED) {
//				ML_DriverSetAcceleration(driver, packet, length);
//				driver->connection.last_rx_tick = currentTick;
//			}
			ML_DriverSetAcceleration(driver, packet, length);
			break;
		case (ML_SET_MOTION):
//			if (driver->connection.state == ML_CONNECTED) {
//				ML_DriverSetMotion(driver, packet, length);
//				driver->connection.last_rx_tick = currentTick;
//			}
			ML_DriverSetMotion(driver, packet, length);
			break;
	}
}
ML_Status ML_DriverSendReady() {
	uint8_t databuf[1];
	uint8_t encodedbuf[3];
	databuf[0] = ML_READY;
	size_t encodedSize = encodeCOBS(databuf, 1, encodedbuf, 3, true);
	return ML_UARTWrite(encodedbuf, encodedSize);
}

ML_Status ML_DriversendTelemetry(ML_Driver *driver) {
	uint8_t databuf[12];
	uint8_t encodedbuf[14];
	databuf[0] = ML_ID_TELEMETRY;
	databuf[1] = (uint8_t)(driver->telemetry.ML_Left_Velocity & 0xFF);
	databuf[2] = (uint8_t)(driver->telemetry.ML_Left_Velocity >> 8); ;
	databuf[3] = (uint8_t)(driver->telemetry.ML_Right_Velocity & 0xFF);
	databuf[4] = (uint8_t)(driver->telemetry.ML_Right_Velocity >> 8);
	databuf[5] = driver->telemetry.VBAT;
	databuf[6] = driver->telemetry.FAULT;
	databuf[7] = driver->telemetry.STATUS;
	databuf[8] = (uint8_t)(driver->telemetry.DISTANCE & 0xFF);
	databuf[9] = (uint8_t)((driver->telemetry.DISTANCE >> 8) & 0xFF);
	databuf[10] = (uint8_t)((driver->telemetry.DISTANCE >> 16) & 0xFF);
	databuf[11] = (uint8_t)((driver->telemetry.DISTANCE >> 24) & 0xFF);

	size_t encodedSize = encodeCOBS(databuf, 12, encodedbuf, 14, true);

	return ML_UARTWrite(encodedbuf, encodedSize);
}
ML_Status ML_DriverSetVelocity(ML_Driver *driver, uint8_t *velocitydata, size_t length) {
	if (length != DECODED_VELOCITY_SIZE)
		return ML_ERROR;

	driver->setPoints.ML_Left_Velocity =
        (int16_t)((uint16_t)velocitydata[1] |
                 ((uint16_t)velocitydata[2] << 8));

    driver->setPoints.ML_Right_Velocity =
        (int16_t)((uint16_t)velocitydata[3] |
                 ((uint16_t)velocitydata[4] << 8));
    return ML_OK;
}

ML_Status ML_DriverSetAcceleration(ML_Driver *driver, uint8_t *accelerationdata, size_t length) {
	if (length != DECODED_ACCELERATION_SIZE)
		return ML_ERROR;

	driver->setPoints.ML_Left_Acceleration =
        (uint16_t)((uint16_t)accelerationdata[1] |
                 ((uint16_t)accelerationdata[2] << 8));

    driver->setPoints.ML_Right_Acceleration =
        (uint16_t)((uint16_t)accelerationdata[3] |
                 ((uint16_t)accelerationdata[4] << 8));
    return ML_OK;
}

ML_Status ML_DriverSetMotion(ML_Driver *driver, uint8_t *motiondata, size_t length) {
	if (length != DECODED_MOTION_SIZE)
		return ML_ERROR;

	driver->setPoints.ML_Left_Acceleration =
        (uint16_t)((uint16_t)motiondata[1] |
                 ((uint16_t)motiondata[2] << 8));

    driver->setPoints.ML_Right_Acceleration =
        (uint16_t)((uint16_t)motiondata[3] |
                 ((uint16_t)motiondata[4] << 8));

	driver->setPoints.ML_Left_Velocity =
        (int16_t)((uint16_t)motiondata[5] |
                 ((uint16_t)motiondata[6] << 8));

    driver->setPoints.ML_Right_Velocity =
        (int16_t)((uint16_t)motiondata[7] |
                 ((uint16_t)motiondata[8] << 8));
    return ML_OK;
}

void ML_DriverConnectionUpdate(ML_Driver *driver, uint32_t currentTick)
{
    if (driver->connection.state != ML_CONNECTED)
        return;

    if (currentTick - driver->connection.last_rx_tick
        >= ML_TIMEOUT_MS)
    {
    	driver->connection.state = ML_DISCONNECTED;
    	driver->connection.ready_pending = false;
        return;
    }

    if (driver->connection.ready_pending)
    {
        if (ML_DriverSendReady() == ML_OK)
        	driver->connection.ready_pending = false;
    }
}
/**************************************************************
 ******************** GENERIC FUNCTIONS ***********************
 **************************************************************/
size_t ML_ProcessRx(ML_ProcessRX *rx, uint8_t byte) {
    if (byte == 0x00) {
        size_t len = 0;

        if (rx->receiving && !rx->overflow && rx->index > 0) {
            len = decodeCOBS_inplace(rx->buffer, rx->index);
        }

        rx->receiving = true;
        rx->index = 0;
        rx->overflow = false;

        return len;
    }

    if (!rx->receiving || rx->overflow)
        return 0;

    if (rx->index < sizeof(rx->buffer)) {
        rx->buffer[rx->index++] = byte;
    }
    else {
        rx->overflow = true;
    }
    return 0;
}
