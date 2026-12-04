
#include "motor.h"
#include "motor_protocol.h"
#include "bsp_can.h"

static uint8_t motor_data[8];

/**
 * @brief 设置指定电机工作模式
 */
HAL_StatusTypeDef Motor_SetMode(uint16_t id, uint8_t mode)
{
    uint8_t len = Motor_BuildMode(id, mode, motor_data);

    if (len == 0)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

/**
 * @brief 使能或关闭指定电机
 */
HAL_StatusTypeDef Motor_Enable(uint16_t id, uint8_t enable)
{
    uint8_t len = Motor_BuildEnable(id, enable, motor_data);

    if (len == 0)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

/**
 * @brief 控制指定电机速度
 */
HAL_StatusTypeDef Motor_RunSpeed(uint16_t id,
                                 uint8_t direction,
                                 uint16_t speed,
                                 uint8_t acc)
{
    uint8_t len = Motor_BuildSpeed(id,
                                   direction,
                                   speed,
                                   acc,
                                   motor_data);

    if (len == 0)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

/**
 * @brief 停止指定电机
 */
HAL_StatusTypeDef Motor_Stop(uint16_t id, uint8_t acc)
{
    uint8_t len = Motor_BuildStop(id, acc, motor_data);

    if (len == 0)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

/**
 * @brief 读取指定电机状态
 */
HAL_StatusTypeDef Motor_ReadStatus(uint16_t id)
{
    uint8_t len = Motor_BuildReadStatus(id, motor_data);

    if (len == 0)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

HAL_StatusTypeDef Motor_RequestEncoder(uint16_t id)
{
    uint8_t len = Motor_BuildReadEncoder(id, motor_data);

    if (len == 0U)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

HAL_StatusTypeDef Motor_MoveAbsolute(uint16_t id,
                                     uint16_t speed,
                                     uint8_t acc,
                                     int32_t position)
{
    uint8_t len = Motor_BuildMoveAbsolute(id, speed, acc, position, motor_data);

    if (len == 0U)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}

HAL_StatusTypeDef Motor_StopPosition(uint16_t id, uint8_t acc)
{
    uint8_t len = Motor_BuildPositionStop(id, acc, motor_data);

    if (len == 0U)
    {
        return HAL_ERROR;
    }

    return BSP_CAN_Send(id, motor_data, len);
}
