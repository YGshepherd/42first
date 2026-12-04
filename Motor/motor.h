
#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
#include <stdint.h>

/* 四个电机的 CAN ID */
#define MOTOR_ID_1    0x01
#define MOTOR_ID_2    0x02
#define MOTOR_ID_3    0x03
#define MOTOR_ID_4    0x04

/* 电机控制接口：第一个参数为目标电机 CAN ID */

HAL_StatusTypeDef Motor_SetMode(uint16_t id, uint8_t mode);

HAL_StatusTypeDef Motor_Enable(uint16_t id, uint8_t enable);

HAL_StatusTypeDef Motor_RunSpeed(uint16_t id,
                                 uint8_t direction,
                                 uint16_t speed,
                                 uint8_t acc);

HAL_StatusTypeDef Motor_Stop(uint16_t id, uint8_t acc);

HAL_StatusTypeDef Motor_ReadStatus(uint16_t id);

HAL_StatusTypeDef Motor_RequestEncoder(uint16_t id);

HAL_StatusTypeDef Motor_MoveAbsolute(uint16_t id,
                                     uint16_t speed,
                                     uint8_t acc,
                                     int32_t position);

HAL_StatusTypeDef Motor_StopPosition(uint16_t id, uint8_t acc);

#endif
