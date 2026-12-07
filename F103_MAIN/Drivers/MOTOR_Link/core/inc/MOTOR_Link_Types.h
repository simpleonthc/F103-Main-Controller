/*
 * MOTOR_Link_Types.h
 *
 *  Created on: Oct 29, 2026
 *      Author: pk
 */

#ifndef MOTOR_LINK_CORE_INC_MOTOR_LINK_TYPES_H_
#define MOTOR_LINK_CORE_INC_MOTOR_LINK_TYPES_H_

#include <stdint.h>
#include <stdio.h>


#define ML_TX_BUFFER_SIZE 16
#define ML_RX_BUFFER_SIZE 32


typedef enum {
	ML_OK            = 0x00,
	ML_ERROR         = 0x01,
	ML_INVALID_PARAM = 0x02,
	ML_FAULT         = 0x03,
	ML_TX_BUSY       = 0x04,
	ML_TX_ERROR      = 0x05
} ML_Status;

typedef enum {
    ML_DISCONNECTED = 0,
    ML_CONNECTING,
    ML_CONNECTED
} ML_ConnectionState;

typedef struct {
    ML_ConnectionState state;
    uint32_t last_rx_tick;
    uint32_t last_init_tick;
    bool ready_pending;
} ML_Connection;

typedef enum {
	ML_MODE_DISABLE = 0x00,
	ML_MODE_COAST   = 0x01,
	ML_MODE_BRAKE   = 0x02
} ML_DriveMode;

typedef enum {
	ML_SET_VELOCITY     = 0x00,
	ML_SET_ACCELERATION = 0x01,
	ML_SET_DRV_MODE     = 0x02,
	ML_SET_LIMIT        = 0x03,
	ML_DRIVE_START      = 0x04,
	ML_DRIVE_STOP       = 0x05,
	ML_ID_TELEMETRY     = 0x80,
	ML_SET_MOTION       = 0x07,
	ML_INIT             = 0x08,
	ML_READY            = 0x09
} ML_CommandID;

typedef struct {
	int16_t ML_Left_Velocity;
	int16_t ML_Right_Velocity;

	uint16_t ML_Left_Acceleration;
	uint16_t ML_Right_Acceleration;

	uint8_t ML_Left_DriveMode;
	uint8_t ML_Right_DriveMode;
}ML_Command;

typedef struct {
	int16_t ML_Left_Velocity;
	int16_t ML_Right_Velocity;

	uint8_t VBAT;
	uint8_t FAULT;
	uint8_t STATUS;

	volatile int32_t DISTANCE;
}ML_Telemetry;

typedef struct {
	int16_t ML_Left_Velocity_Max;
	int16_t ML_Left_Velocity_Min;

	int16_t ML_Right_Velocity_Max;
	int16_t ML_Right_Velocity_Min;

	uint16_t ML_Left_Acceleration;
	uint16_t ML_Right_Acceleration;

}ML_Limit;

typedef struct{
	ML_Command command;
	ML_Telemetry telemetry;

	ML_Connection connection;
}ML_Main;

typedef struct{
	ML_Command setPoints;
	ML_Telemetry telemetry;
	ML_Connection connection;
}ML_Driver;

typedef struct {
	uint8_t buffer[ML_RX_BUFFER_SIZE];
	uint8_t index;
	bool receiving;
	bool overflow;
}ML_ProcessRX;

#endif /* MOTOR_LINK_CORE_INC_MOTOR_LINK_TYPES_H_ */
