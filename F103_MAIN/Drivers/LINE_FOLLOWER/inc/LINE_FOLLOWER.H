/*
 * LINE_FOLLOWER.H
 *
 *  Created on: Nov 30, 2026
 *      Author: pk
 */
#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#ifndef LINE_FOLLOWER_INC_LINE_FOLLOWER_H_
#define LINE_FOLLOWER_INC_LINE_FOLLOWER_H_

#define sensor_count 6
#define average_scans 8

#define LINE_SENSOR_HALF_SIZE (sensor_count * average_scans)
#define LINE_SENSOR_DMA_SIZE (LINE_SENSOR_HALF_SIZE * 2)

typedef struct CalibrationData {
    uint16_t maximum[sensor_count];
    uint16_t minimum[sensor_count];
}IR_calib;

typedef struct {
	ADC_HandleTypeDef *hadc;
	GPIO_TypeDef* IRPort;
	uint16_t IRPin;

	uint16_t raw_value[sensor_count * average_scans * 2];
	uint16_t average_value[sensor_count];
	float normalized_value[sensor_count];

	int16_t weights [sensor_count];

	uint16_t maxValue[sensor_count];
	uint16_t minValue[sensor_count];

	IR_calib calibData;
	volatile bool calibrated;
}IR_array;

float getLinePosition(IR_array *self);
void line_sensor_Init(IR_array *self);
void line_sensor_Start(IR_array *self);
void line_sensor_Stop(IR_array *self);
void line_sensor_average(IR_array *self, uint16_t offset);
void line_sensor_normalize(IR_array *self);
void line_sensor_calibrate(IR_array *self);
bool line_sensor_eol(IR_array *self);

#endif /* LINE_FOLLOWER_LINE_FOLLOWER_H_ */
