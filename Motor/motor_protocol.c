
#include "motor_protocol.h"
#include <limits.h>

/**
 * @brief MKS SUM-8 校验
 * @note CAN ID + 数据区（不包括 CRC），取低 8 位
 */
uint8_t Motor_CalcCRC(uint16_t can_id,
                      const uint8_t *data,
                      uint8_t len)
{
    uint16_t sum = can_id;

    for (uint8_t i = 0; i < len; i++)
    {
        sum += data[i];
    }

    return (uint8_t)(sum & 0xFF);
}

/* 使能/松轴 */
uint8_t Motor_BuildEnable(uint16_t id,
                          uint8_t enable,
                          uint8_t *data)
{
    if (data == NULL || enable > 1)
        return 0;

    data[0] = MOTOR_CMD_ENABLE;
    data[1] = enable;
    data[2] = Motor_CalcCRC(id, data, 2);

    return 3;
}

/* 设置工作模式 */
uint8_t Motor_BuildMode(uint16_t id,
                        uint8_t mode,
                        uint8_t *data)
{
    if (data == NULL)
        return 0;

    data[0] = MOTOR_CMD_SET_MODE;
    data[1] = mode;
    data[2] = Motor_CalcCRC(id, data, 2);

    return 3;
}

/* 速度模式 */
uint8_t Motor_BuildSpeed(uint16_t id,
                         uint8_t direction,
                         uint16_t speed,
                         uint8_t acc,
                         uint8_t *data)
{
    if (data == NULL ||
        direction > 1 ||
        speed > 3000)
    {
        return 0;
    }

    data[0] = MOTOR_CMD_SPEED;

    data[1] = (direction << 7) |
              ((speed >> 8) & 0x0F);

    data[2] = speed & 0xFF;
    data[3] = acc;

    data[4] = Motor_CalcCRC(id, data, 4);

    return 5;
}

/* 减速停止：acc不能为0 */
uint8_t Motor_BuildStop(uint16_t id,
                        uint8_t acc,
                        uint8_t *data)
{
    if (data == NULL || acc == 0)
        return 0;

    data[0] = MOTOR_CMD_SPEED;
    data[1] = 0x00;
    data[2] = 0x00;
    data[3] = acc;

    data[4] = Motor_CalcCRC(id, data, 4);

    return 5;
}

/* 查询电机运行状态 */
uint8_t Motor_BuildReadStatus(uint16_t id,
                              uint8_t *data)
{
    if (data == NULL)
        return 0;

    data[0] = MOTOR_CMD_READ_STATUS;
    data[1] = Motor_CalcCRC(id, data, 1);

    return 2;
}

uint8_t Motor_BuildReadEncoder(uint16_t id, uint8_t *data)
{
    if (data == NULL)
    {
        return 0U;
    }

    data[0] = MOTOR_CMD_READ_ENCODER;
    data[1] = Motor_CalcCRC(id, data, 1U);
    return 2U;
}

uint8_t Motor_BuildMoveAbsolute(uint16_t id,
                                uint16_t speed,
                                uint8_t acc,
                                int32_t position,
                                uint8_t *data)
{
    if (data == NULL ||
        speed > 3000U ||
        position < -8388607L ||
        position > 8388607L)
    {
        return 0U;
    }

    data[0] = MOTOR_CMD_MOVE_ABSOLUTE;
    data[1] = (uint8_t)(speed >> 8);
    data[2] = (uint8_t)speed;
    data[3] = acc;
    data[4] = (uint8_t)((uint32_t)position >> 16);
    data[5] = (uint8_t)((uint32_t)position >> 8);
    data[6] = (uint8_t)position;
    data[7] = Motor_CalcCRC(id, data, 7U);
    return 8U;
}

uint8_t Motor_BuildPositionStop(uint16_t id,
                                uint8_t acc,
                                uint8_t *data)
{
    return Motor_BuildMoveAbsolute(id, 0U, acc, 0, data);
}

uint8_t Motor_DecodeEncoder(uint16_t id,
                            const uint8_t *data,
                            uint8_t len,
                            int64_t *position)
{
    int64_t value = 0;

    if (data == NULL || position == NULL || len != 8U ||
        data[0] != MOTOR_CMD_READ_ENCODER ||
        data[7] != Motor_CalcCRC(id, data, 7U))
    {
        return 0U;
    }

    for (uint8_t i = 1U; i <= 6U; i++)
    {
        value = (value << 8) | data[i];
    }

    if ((data[1] & 0x80U) != 0U)
    {
        value -= ((int64_t)1 << 48);
    }

    *position = value;
    return 1U;
}
