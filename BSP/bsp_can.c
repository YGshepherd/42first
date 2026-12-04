
#include "bsp_can.h"
#include "can.h"
#include <stdint.h>

/* CAN1 句柄由 CubeMX 生成 */
extern CAN_HandleTypeDef hcan1;

/* 接收数据统计变量 */
volatile uint32_t BSP_CAN_RxCount = 0;
volatile uint32_t BSP_CAN_LastID = 0;
volatile uint8_t BSP_CAN_LastDLC = 0;
volatile uint8_t BSP_CAN_LastData[8] = {0};
static BSP_CAN_FrameTypeDef rx_queue[BSP_CAN_RX_QUEUE_CAPACITY];
static volatile uint8_t rx_head;
static volatile uint8_t rx_tail;
static volatile uint8_t can_tx_attempted;
static volatile uint8_t can_tx_ok;

static HAL_StatusTypeDef BSP_CAN_RecordTxStatus(HAL_StatusTypeDef status)
{
    can_tx_attempted = 1U;
    can_tx_ok = (status == HAL_OK) ? 1U : 0U;
    return status;
}


/**
 * @brief  配置 CAN1 接收过滤器并启动 CAN
 */
HAL_StatusTypeDef BSP_CAN_Start(void)
{
    CAN_FilterTypeDef filter = {0};

    rx_head = 0U;
    rx_tail = 0U;

    /* 使用过滤器组 0 */
    filter.FilterBank = 0;

    /* ID 掩码模式 */
    filter.FilterMode = CAN_FILTERMODE_IDMASK;

    /* 32 位过滤器 */
    filter.FilterScale = CAN_FILTERSCALE_32BIT;

    /* 暂时接收所有 CAN 报文 */
    filter.FilterIdHigh = 0x0000;
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = 0x0000;
    filter.FilterMaskIdLow = 0x0000;

    /* 使用 FIFO0 */
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;

    /* 启用过滤器 */
    filter.FilterActivation = ENABLE;

    /* 双 CAN 外设过滤器分界值 */
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 启动 CAN1 */
    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 开启 FIFO0 接收中断 */
    if (HAL_CAN_ActivateNotification(
            &hcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}


/**
 * @brief  发送 CAN 标准数据帧
 * @param  id   标准帧 ID
 * @param  data 数据指针
 * @param  len  数据长度，最大 8 字节
 */
HAL_StatusTypeDef BSP_CAN_Send(uint16_t id,
                               uint8_t *data,
                               uint8_t len)
{
    CAN_TxHeaderTypeDef txHeader = {0};
    HAL_StatusTypeDef status;
    uint32_t txMailbox;

    if ((data == NULL) || (len > 8) || (id > 0x7FF))
    {
        return BSP_CAN_RecordTxStatus(HAL_ERROR);
    }

    txHeader.StdId = id;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = len;
    txHeader.TransmitGlobalTime = DISABLE;

    status = HAL_CAN_AddTxMessage(
        &hcan1,
        &txHeader,
        data,
        &txMailbox
    );
    if (status == HAL_OK)
    {
        return BSP_CAN_RecordTxStatus(HAL_OK);
    }

    /* 发不出去：最常见的是伺服没上电 / CAN 线没接，总线上没人 ACK，
     * 帧一直重传把三个邮箱占满（AutoRetransmission 是开着的）。
     * 这时把邮箱清掉再试一次——不然接上伺服还得重新上电复位才行。 */
    (void)HAL_CAN_AbortTxRequest(
        &hcan1,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2
    );

    /* 真的 bus-off 了（AutoBusOff 关着不会自己恢复）就重启一次外设，
     * 顺便把接收中断重新打开。 */
    if (((hcan1.Instance->ESR & CAN_ESR_BOFF) != 0U) ||
        (hcan1.State != HAL_CAN_STATE_LISTENING))
    {
        (void)HAL_CAN_Stop(&hcan1);
        hcan1.ErrorCode = HAL_CAN_ERROR_NONE;
        (void)HAL_CAN_Start(&hcan1);
        (void)HAL_CAN_ActivateNotification(
            &hcan1,
            CAN_IT_RX_FIFO0_MSG_PENDING
        );
    }

    status = HAL_CAN_AddTxMessage(
        &hcan1,
        &txHeader,
        data,
        &txMailbox
    );
    return BSP_CAN_RecordTxStatus(status);
}

uint8_t BSP_CAN_TxIsHealthy(void)
{
    return (can_tx_attempted != 0U && can_tx_ok != 0U) ? 1U : 0U;
}

uint8_t BSP_CAN_Receive(BSP_CAN_FrameTypeDef *frame)
{
    uint8_t tail;

    if (frame == NULL)
    {
        return 0U;
    }

    tail = rx_tail;
    if (tail == rx_head)
    {
        return 0U;
    }

    *frame = rx_queue[tail];
    rx_tail = (uint8_t)((tail + 1U) % BSP_CAN_RX_QUEUE_CAPACITY);
    return 1U;
}


/**
 * @brief  CAN FIFO0 接收中断回调
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t rxData[8] = {0};

    if (hcan->Instance != CAN1)
    {
        return;
    }

    /* 从 FIFO0 读取报文 */
    if (HAL_CAN_GetRxMessage(
            hcan,
            CAN_RX_FIFO0,
            &rxHeader,
            rxData) != HAL_OK)
    {
        return;
    }

    /* 保存 CAN ID */
    if (rxHeader.IDE == CAN_ID_STD)
    {
        BSP_CAN_LastID = rxHeader.StdId;
    }
    else
    {
        BSP_CAN_LastID = rxHeader.ExtId;
    }

    /* 保存数据长度 */
    BSP_CAN_LastDLC = rxHeader.DLC;

    /* 保存数据 */
    for (uint8_t i = 0; i < 8; i++)
    {
        if (i < rxHeader.DLC)
        {
            BSP_CAN_LastData[i] = rxData[i];
        }
        else
        {
            BSP_CAN_LastData[i] = 0;
        }
    }

    {
        uint8_t next = (uint8_t)((rx_head + 1U) %
                                 BSP_CAN_RX_QUEUE_CAPACITY);
        if (next != rx_tail)
        {
            rx_queue[rx_head].id = BSP_CAN_LastID;
            rx_queue[rx_head].length = rxHeader.DLC;
            for (uint8_t i = 0U; i < 8U; i++)
            {
                rx_queue[rx_head].data[i] = BSP_CAN_LastData[i];
            }
            rx_head = next;
        }
    }

    /* 接收次数加一 */
    BSP_CAN_RxCount++;
}
