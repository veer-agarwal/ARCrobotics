/**
 * @file gm6020_driver.h
 * @brief GM6020 motor driver interface
 */

#ifndef GM6020_DRIVER_H
#define GM6020_DRIVER_H

#include "main.h"
#include <stdint.h>

/*
 * GM6020 CAN protocol constants
 */
#define GM6020_TX_ID_1_4        0x1FF
#define GM6020_TX_ID_5_7        0x2FF

#define GM6020_FB_ID_MIN        0x205
#define GM6020_FB_ID_MAX        0x20B
#define GM6020_FB_ID_BASE       0x204

#define GM6020_CURRENT_MAX      25000
#define GM6020_CURRENT_MIN      (-25000)

typedef struct
{
	uint8_t motor_id;
	uint16_t angle_raw;
	int16_t rpm;
	int16_t torque_current;
	uint8_t temperature;
} GM6020_Feedback_t;

HAL_StatusTypeDef GM6020_ConfigFilter(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef GM6020_SendCurrent(CAN_HandleTypeDef *hcan, uint8_t motor_id, int16_t current);
int GM6020_IsFeedbackId(uint16_t can_id);
uint8_t GM6020_GetMotorIdFromCanId(uint16_t can_id);
int GM6020_ParseFeedback(const CAN_RxHeaderTypeDef *rx,
						 const uint8_t data[8],
						 GM6020_Feedback_t *out);

#endif /* GM6020_DRIVER_H */
