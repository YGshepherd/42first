
#ifndef __MOTOR_PROTOCOL_H
#define __MOTOR_PROTOCOL_H

#include "main.h"
#include <stdint.h>

#define MOTOR_CAN_DEFAULT_ID    0x001

/* MKS SERVO42D_EDU CAN 功能码 */
#define MOTOR_CMD_SET_MODE      0x82
#define MOTOR_CMD_ENABLE        0xF3
#define MOTOR_CMD_READ_STATUS   0xF1
#define MOTOR_CMD_SPEED         0xF6
#define MOTOR_CMD_EMERGENCY     0xF7
#define MOTOR_CMD_READ_ENCODER  0x31
#define MOTOR_CMD_MOVE_ABSOLUTE 0xF5

/* 方向定义 */
#define MOTOR_DIR_CCW           0
#define MOTOR_DIR_CW            1

/* MKS CAN 校验 */
uint8_t Motor_CalcCRC(uint16_t can_id,
                      const uint8_t *data,
                      uint8_t len);

/* 指令组包 */
uint8_t Motor_BuildEnable(uint16_t id,
                          uint8_t enable,
                          uint8_t *data);

uint8_t Motor_BuildMode(uint16_t id,
                        uint8_t mode,
                        uint8_t *data);

uint8_t Motor_BuildSpeed(uint16_t id,
                         uint8_t direction,
                         uint16_t speed,
                         uint8_t acc,
                         uint8_t *data);

uint8_t Motor_BuildStop(uint16_t id,
                        uint8_t acc,
                        uint8_t *data);

uint8_t Motor_BuildReadStatus(uint16_t id,
                              uint8_t *data);

uint8_t Motor_BuildReadEncoder(uint16_t id,
                               uint8_t *data);

uint8_t Motor_BuildMoveAbsolute(uint16_t id,
                                uint16_t speed,
                                uint8_t acc,
                                int32_t position,
                                uint8_t *data);

uint8_t Motor_BuildPositionStop(uint16_t id,
                                uint8_t acc,
                                uint8_t *data);

uint8_t Motor_DecodeEncoder(uint16_t id,
                            const uint8_t *data,
                            uint8_t len,
                            int64_t *position);

#endif
