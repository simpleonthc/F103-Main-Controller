/*
 * Motor_Link.c
 *
 *  Created on: Oct 26, 2026
 *      Author: pk
 */
#include "MOTOR_Link.h"

/**************************************************************
 ************ Functions for Main controller side **************
 **************************************************************/
#define databuf_len 16
#define databuf_overhead 2
uint8_t databuf[databuf_len];
uint8_t encodedbuf[databuf_len + databuf_overhead];
#define DECODED_TELEMETRY_SIZE 8
#define DECODED_VELOCITY_SIZE 5
#define DECODED_ACCELERATION_SIZE 5
#define DECODED_MOTION_SIZE 9

void ML_MainHandlePacket(ML_Main *main, uint8_t *packet, size_t length) {
	switch(packet[0]) {
	case (ML_ID_TELEMETRY):
			ML_MainDecodeTelemetry(main, packet, length);
			break;
	default:
		break;
	}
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

    return ML_OK;
}

ML_Status ML_MainSetVelocity(ML_Main *main) {
	databuf[0] = ML_SET_VELOCITY;
	databuf[1] = (uint8_t)(main->command.ML_Left_Velocity  &  0xFF);
	databuf[2] = (uint8_t)(main->command.ML_Left_Velocity  >> 8); ;
	databuf[3] = (uint8_t)(main->command.ML_Right_Velocity &  0xFF);
	databuf[4] = (uint8_t)(main->command.ML_Right_Velocity >> 8);
	size_t encodedSize = encodeCOBS(databuf, 5, encodedbuf, 7, true);
	ML_UARTWrite(encodedbuf, encodedSize);
	return ML_OK;
}

ML_Status ML_MainSetAcceleration(ML_Main *main) {
	databuf[0] = ML_SET_ACCELERATION;
	databuf[1] = (uint8_t)(main->command.ML_Left_Acceleration  &  0xFF);
	databuf[2] = (uint8_t)(main->command.ML_Left_Acceleration  >> 8); ;
	databuf[3] = (uint8_t)(main->command.ML_Right_Acceleration &  0xFF);
	databuf[4] = (uint8_t)(main->command.ML_Right_Acceleration >> 8);
	size_t encodedSize = encodeCOBS(databuf, 5, encodedbuf, 7, true);
	ML_UARTWrite(encodedbuf, encodedSize);
	return ML_OK;
}

ML_Status ML_MainSetMotion(ML_Main *main) {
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
	ML_UARTWrite(encodedbuf, encodedSize);
	return ML_OK;
}

/**************************************************************
 ************ Functions for Driver controller side ************
 **************************************************************/
void ML_DriverHandlePacket(ML_Driver *driver,
                           uint8_t *packet,
						   size_t length)
{
	switch(packet[0]) {
	case (ML_SET_VELOCITY):
			ML_DriverSetVelocity(driver, packet, length);
			break;
	case (ML_SET_ACCELERATION):
			ML_DriverSetAcceleration(driver, packet, length);
			break;
	case (ML_SET_MOTION):
			ML_DriverSetMotion(driver, packet, length);
			break;
	default:
		break;
	}
}
ML_Status ML_DriversendTelemetry(ML_Driver *driver) {
	databuf[0] = ML_ID_TELEMETRY;
	databuf[1] = (uint8_t)(driver->telemetry.ML_Left_Velocity & 0xFF);
	databuf[2] = (uint8_t)(driver->telemetry.ML_Left_Velocity >> 8); ;
	databuf[3] = (uint8_t)(driver->telemetry.ML_Right_Velocity & 0xFF);
	databuf[4] = (uint8_t)(driver->telemetry.ML_Right_Velocity >> 8);
	databuf[5] = driver->telemetry.VBAT;
	databuf[6] = driver->telemetry.FAULT;
	databuf[7] = driver->telemetry.STATUS;

	size_t encodedSize = encodeCOBS(databuf, 8, encodedbuf, 10, true);
	ML_UARTWrite(encodedbuf, encodedSize);

	return ML_OK;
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

/**************************************************************
 ******************** GENERIC FUNCTIONS ***********************
 **************************************************************/
size_t ML_ProcessRx(ML_ProcessRX *rx, uint8_t byte) {
    if (byte == 0x00) {
        // First delimiter
        if (!rx->receiving) {
            rx->receiving = true;
            rx->index = 0;
		    rx->overflow = false;
            return 0;
        }

        // Second delimiter: decode packet
        size_t len = 0;

        if (!rx->overflow && rx->index > 0) {
        	len = decodeCOBS_inplace(rx->buffer, rx->index);
        	rx->index = 0;
			rx->overflow = false;
			return len;
        }


    }

    // Ignore bytes before first delimiter
    if (!rx->receiving || rx->overflow)
        return 0;

    if (rx->index < sizeof(rx->buffer))
        rx->buffer[rx->index++] = byte;
    else
        rx->overflow = true;

    return 0;
}

