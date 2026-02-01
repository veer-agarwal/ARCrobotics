/**
 * @file gm6020_driver.c
 * @brief GM6020 motor driver implementation
 */

#include "gm6020_driver.h"

HAL_StatusTypeDef GM6020_ConfigFilter(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) return HAL_ERROR;

    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    return HAL_CAN_ConfigFilter(hcan, &filter);
}

HAL_StatusTypeDef GM6020_SendCurrent(CAN_HandleTypeDef *hcan, uint8_t motor_id, int16_t current)
{
    if (hcan == NULL) return HAL_ERROR;
    if (motor_id < 1 || motor_id > 7) return HAL_ERROR;

    if (current > GM6020_CURRENT_MAX) current = GM6020_CURRENT_MAX;
    if (current < GM6020_CURRENT_MIN) current = GM6020_CURRENT_MIN;

    uint16_t stdId = (motor_id <= 4) ? GM6020_TX_ID_1_4 : GM6020_TX_ID_5_7;
    uint8_t slot = (motor_id <= 4) ? (uint8_t)(motor_id - 1) : (uint8_t)(motor_id - 5);

    CAN_TxHeaderTypeDef tx = {0};
    uint8_t d[8] = {0};
    uint32_t mailbox = 0;

    tx.StdId = stdId;
    tx.IDE = CAN_ID_STD;
    tx.RTR = CAN_RTR_DATA;
    tx.DLC = 8;

    d[slot * 2] = (uint8_t)((current >> 8) & 0xFF);
    d[slot * 2 + 1] = (uint8_t)(current & 0xFF);

    return HAL_CAN_AddTxMessage(hcan, &tx, d, &mailbox);
}

int GM6020_IsFeedbackId(uint16_t can_id)
{
    return (can_id >= GM6020_FB_ID_MIN && can_id <= GM6020_FB_ID_MAX);
}

uint8_t GM6020_GetMotorIdFromCanId(uint16_t can_id)
{
    return (uint8_t)(can_id - GM6020_FB_ID_BASE);
}

int GM6020_ParseFeedback(const CAN_RxHeaderTypeDef *rx,
                         const uint8_t data[8],
                         GM6020_Feedback_t *out)
{
    if (rx == NULL || data == NULL || out == NULL) {
        return 0;
    }
    if (rx->IDE != CAN_ID_STD) {
        return 0;
    }
    if (rx->DLC < 7) {
        return 0;
    }
    if (!GM6020_IsFeedbackId(rx->StdId)) {
        return 0;
    }

    out->motor_id = GM6020_GetMotorIdFromCanId(rx->StdId);
    out->angle_raw = (uint16_t)((data[0] << 8) | data[1]);
    out->rpm = (int16_t)((data[2] << 8) | data[3]);
    out->torque_current = (int16_t)((data[4] << 8) | data[5]);
    out->temperature = data[6];
    return 1;
}
