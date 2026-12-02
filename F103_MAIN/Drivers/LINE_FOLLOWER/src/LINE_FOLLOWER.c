/*
 * LINE_FOLLOWER.c
 *
 *  Created on: Nov 30, 2026
 *      Author: pk
 */
#include "LINE_FOLLOWER.h"

void line_sensor_Init(IR_array *self) {

	for (int i = 0; i < sensor_count; i++) {
		self->average_value[i] = 2048;
	}
	for (int i  = 0; i < sensor_count; i++) {
		self->calibData.maximum[i] = 0;
		self->calibData.minimum[i] = 4095;
	}
//	self->calibrated = false;
}
void line_sensor_Start(IR_array *self) {
	HAL_GPIO_WritePin(self->IRPort, self->IRPin, GPIO_PIN_SET);
	HAL_ADC_Start_DMA(self->hadc, (uint32_t*)self->raw_value, LINE_SENSOR_DMA_SIZE);
}
void line_sensor_Stop(IR_array *self) {
	HAL_GPIO_WritePin(self->IRPort, self->IRPin, GPIO_PIN_RESET);
	HAL_ADC_Stop_DMA(self->hadc);
}
void line_sensor_average(IR_array *self, uint16_t offset) {
    for (int i = 0; i < sensor_count; i++) {
        uint32_t sum = 0;

        for (int j = 0; j < average_scans; j++) {
            sum += self->raw_value[offset + (j * sensor_count) + i];
        }

        self->average_value[i] = sum / average_scans;
    }
}

void line_sensor_normalize(IR_array *self) {
	for (uint8_t i = 0; i < sensor_count; i++) {
		if (self->average_value[i] < self->calibData.minimum[i]) {
			self->normalized_value[i] = 0;
		}
		else if (self->average_value[i] > self->calibData.maximum[i]) {
			self->normalized_value[i] = 1000;
		}
		else {
			self->normalized_value[i] = (self->average_value[i] - self->calibData.minimum[i])*1000/
									(self->calibData.maximum[i]- self->calibData.minimum[i]);
		}
	}
}

void line_sensor_calibrate(IR_array *self) {
	uint16_t max_sensor_values[sensor_count] = {0};
	uint16_t min_sensor_values[sensor_count];
	uint16_t present_value = 0;;

	for (int i = 0; i < sensor_count; i++) {
		min_sensor_values[i] = 4095;
	}

	for(int i = 0; i < sensor_count; i++) {
		for (int j = 0; j < 10; j++) {
			present_value = self->average_value[i];
			if (present_value > max_sensor_values[i]) {
				max_sensor_values[i] = present_value;
			}
			if (present_value < min_sensor_values[i]) {
				min_sensor_values[i] = present_value;
			}
		}

	}

	for (int i = 0; i < sensor_count; i++) {
		if (max_sensor_values[i] < self->calibData.minimum[i]) {
			self->calibData.minimum[i] = max_sensor_values[i];
		}
		if (min_sensor_values[i] > self->calibData.maximum[i]) {
			self->calibData.maximum[i] = min_sensor_values[i];
		}
	}
}
float getLinePosition(IR_array *self) {
	float sum_value = 0;
	float sum_weighted = 0;
	float linePosition = 0;

	for (int i = 0; i < sensor_count; i++) {
		sum_weighted += self->normalized_value[i] * self->weights[i];
	}

	for(int i = 0; i < sensor_count; i++) {
		sum_value += self->normalized_value[i];
	}
	if (sum_value > 0.01) {
		linePosition = (float)(sum_weighted / (sum_value * 10.0f));
		if (linePosition > 50.0) {
			linePosition = 50.0;
		}
		else if (linePosition < -50.0) {
			linePosition = -50.0;
		}
	}

	return linePosition;
}

bool line_sensor_eol(IR_array *self) {
	for (uint8_t i = 0; i < sensor_count; i++) {
		if (self->normalized_value[i] > 400) {
			return false;
		}
	}

	return true;
}


