
#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "main.h"
#include <stdint.h>

#define BSP_CAN_RX_QUEUE_CAPACITY  16U

typedef struct
{
    uint32_t id;
    uint8_t length;
    uint8_t data[8];
} BSP_CAN_FrameTypeDef;

/* CAN 启动 */
HAL_StatusTypeDef BSP_CAN_Start(void);

/* CAN 标准帧发送 */
HAL_StatusTypeDef BSP_CAN_Send(uint16_t id,
                               uint8_t *data,
                               uint8_t len);

uint8_t BSP_CAN_Receive(BSP_CAN_FrameTypeDef *frame);
uint8_t BSP_CAN_TxIsHealthy(void);

/* CAN 接收数据统计 */
extern volatile uint32_t BSP_CAN_RxCount;

/* 最近一次接收到的 CAN ID */
extern volatile uint32_t BSP_CAN_LastID;

/* 最近一次接收到的数据长度 */
extern volatile uint8_t BSP_CAN_LastDLC;

/* 最近一次接收到的数据 */
extern volatile uint8_t BSP_CAN_LastData[8];

#endif
