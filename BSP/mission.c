#include "mission.h"

#include "bsp_can.h"
#include "gimbal_config.h"
#include "gpio.h"
#include "keypad.h"
#include "line_follower.h"
#include "motor.h"
#include "protocol_parser.h"
#include "usart.h"

#include <stdio.h>

#define GIMBAL_YAW_ID       3U
#define GIMBAL_PITCH_ID     4U
#define GIMBAL_MODE         5U
#define GIMBAL_SPEED_RPM    50U
#define GIMBAL_ACCEL        1U
#define GIMBAL_ENCODER_TIMEOUT_MS 250U
#define GIMBAL_ENCODER_RETRIES    3U
#define GIMBAL_STOP_RETRY_LIMIT   50U
#define GIMBAL_BOOT_FAIL_LIMIT    20U      /* 连续失败这么多次就判定云台不可用 */
#define GIMBAL_BOOT_RETRY_MS      2000U    /* 判定失败后多久自动重试一次 */

typedef enum
{
    GIMBAL_BOOT_SET_YAW_MODE = 0,
    GIMBAL_BOOT_SET_PITCH_MODE,
    GIMBAL_BOOT_READ_YAW,
    GIMBAL_BOOT_WAIT_YAW,
    GIMBAL_BOOT_READ_PITCH,
    GIMBAL_BOOT_WAIT_PITCH,
    GIMBAL_BOOT_READY,
    GIMBAL_BOOT_FAILED
} GimbalBootState;

static uint8_t uart_rx_byte;
static volatile uint8_t uart_rx_error;
static volatile uint8_t uart_tx_error;
static uint32_t encoder_request_time;
static uint8_t encoder_retry_count;

/* 运行期编码器回读，给 `$S` 用。
 *
 * 为什么需要：`$S` 原来回的是"上位机刚让我去哪"（指令回显），可上位机本来
 * 就知道自己发了什么——那两列等于把发出去的数字又抄了一遍，排查不出任何东西。
 * 真正要看的是"电机到底到哪了"。所以这两个字段改成实测编码器角：
 * 指令在变、实测不动 = 电机没执行；两者同步 = 一切正常。
 *
 * 采样靠主循环每 50 ms 轮流问一根轴（每轴 10 Hz），报文量可以忽略。 */
static int64_t yaw_position;
static int64_t pitch_position;
static uint8_t yaw_position_valid;
static uint8_t pitch_position_valid;
static uint32_t encoder_poll_ms;
static uint8_t encoder_poll_axis;
static int64_t yaw_boot_position;
static int64_t pitch_boot_position;
static uint8_t yaw_enabled;
static uint8_t pitch_enabled;
static uint8_t gimbal_active;
static uint8_t gimbal_stop_pending;
static uint8_t gimbal_stop_retry_count;
static uint8_t previous_keypad_mode;
static uint8_t previous_keypad_complete;
static uint32_t last_gcode_time;
static uint16_t status_sequence;
static uint32_t status_last_tick;
static volatile uint8_t uart_hw_error_seen;
static GimbalBootState gimbal_boot_state;
static uint8_t boot_fail_count;
static uint32_t boot_retry_ms;

static HAL_StatusTypeDef Mission_UartTransmit(const uint8_t *data,
                                               uint16_t length,
                                               uint32_t timeout_ms)
{
    HAL_StatusTypeDef status =
        HAL_UART_Transmit(&huart1, (uint8_t *)data, length, timeout_ms);

    if (status != HAL_OK)
    {
        uart_tx_error = 1U;
    }
    return status;
}

static void Mission_KeypadTransmit(const uint8_t *data, uint16_t length)
{
    (void)Mission_UartTransmit(data, length, 10U);
}

/* 按键调试帧：每秒一帧 `$D,raw,held*XX`。
 *
 * 现场排查用——如果一帧都收不到，说明主循环没走到 keypad_stm32_poll
 * （被 uart_rx_error / gimbal_stop_pending 的提前返回挡住了）；
 * 如果收得到但 raw 一直是 0，说明扫描在跑，是键盘硬件/接线的问题。
 * 正常比赛不影响任何逻辑。 */
void keypad_debug_hook(uint8_t raw, uint8_t held)
{
    char buffer[32];
    uint8_t checksum = 0U;
    int length;
    int suffix_length;

    length = snprintf(buffer, sizeof(buffer), "$D,%u,%u",
                      (unsigned)raw, (unsigned)held);
    if (length <= 0 || length >= (int)sizeof(buffer))
    {
        return;
    }
    for (int i = 1; i < length; i++)
    {
        checksum ^= (uint8_t)buffer[i];
    }
    suffix_length = snprintf(&buffer[length],
                             sizeof(buffer) - (size_t)length,
                             "*%02X\r\n", (unsigned)checksum);
    if (suffix_length <= 0)
    {
        return;
    }
    (void)Mission_UartTransmit((const uint8_t *)buffer,
                               (uint16_t)(length + suffix_length), 10U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        vision_rx_byte(uart_rx_byte);
        if (HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U) != HAL_OK)
        {
            uart_rx_error = 1U;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        if ((huart->ErrorCode &
             (HAL_UART_ERROR_ORE | HAL_UART_ERROR_FE | HAL_UART_ERROR_NE)) != 0U)
        {
            uart_hw_error_seen = 1U;
        }
        uart_rx_error = 1U;
    }
}

static HAL_StatusTypeDef Mission_StopGimbal(void)
{
    HAL_StatusTypeDef yaw_status = HAL_OK;
    HAL_StatusTypeDef pitch_status = HAL_OK;

    (void)Laser_SetEnabled(0U);
    if (gimbal_active)
    {
        yaw_status = Motor_StopPosition(GIMBAL_YAW_ID, GIMBAL_ACCEL);
        pitch_status = Motor_StopPosition(GIMBAL_PITCH_ID, GIMBAL_ACCEL);
        if (yaw_status == HAL_OK && pitch_status == HAL_OK)
        {
            gimbal_active = 0U;
            gimbal_stop_pending = 0U;
            gimbal_stop_retry_count = 0U;
        }
        else
        {
            gimbal_stop_pending = 1U;
            if (gimbal_stop_retry_count < GIMBAL_STOP_RETRY_LIMIT)
            {
                gimbal_stop_retry_count++;
            }
            if (gimbal_stop_retry_count >= GIMBAL_STOP_RETRY_LIMIT)
            {
                return HAL_ERROR;
            }
            return HAL_BUSY;
        }
    }

    return (yaw_status != HAL_OK) ? yaw_status : pitch_status;
}

static HAL_StatusTypeDef Mission_RecoverUartRx(void)
{
    HAL_StatusTypeDef status;

    status = Mission_StopGimbal();
    if (status != HAL_OK && status != HAL_BUSY)
    {
        return status;
    }

    HAL_NVIC_DisableIRQ(USART1_IRQn);
    vision_reset();
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    uart_rx_error = 0U;
    if (huart1.RxState == HAL_UART_STATE_READY)
    {
        status = HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
        if (status != HAL_OK)
        {
            uart_rx_error = 1U;
            HAL_NVIC_EnableIRQ(USART1_IRQn);
            return status;
        }
    }
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    return HAL_OK;
}

static void Mission_HandleEncoderReply(uint32_t id,
                                       uint8_t length,
                                       const uint8_t data[8])
{
    int64_t position;
    uint8_t decoded = 0U;

    /* 先无条件更新实测位置：运行期轮询到的回帧也要落到这里，
     * 不能只有自检阶段才认。 */
    if (id == GIMBAL_YAW_ID &&
        Motor_DecodeEncoder(GIMBAL_YAW_ID, data, length, &position))
    {
        yaw_position = position;
        yaw_position_valid = 1U;
        decoded = 1U;
    }
    else if (id == GIMBAL_PITCH_ID &&
             Motor_DecodeEncoder(GIMBAL_PITCH_ID, data, length, &position))
    {
        pitch_position = position;
        pitch_position_valid = 1U;
        decoded = 1U;
    }

    if (decoded == 0U)
    {
        return;
    }

    /* 自检阶段还要靠这些回帧推进状态机，逻辑和原来完全一致 */
    if (gimbal_boot_state == GIMBAL_BOOT_WAIT_YAW && id == GIMBAL_YAW_ID)
    {
        yaw_boot_position = position;
        gimbal_boot_state = GIMBAL_BOOT_READ_PITCH;
        encoder_retry_count = 0U;
    }
    else if (gimbal_boot_state == GIMBAL_BOOT_WAIT_PITCH &&
             id == GIMBAL_PITCH_ID)
    {
        pitch_boot_position = position;
        gimbal_boot_state = GIMBAL_BOOT_READY;
        encoder_retry_count = 0U;
    }
}

/* 上电自检的一步没做成：计数，够次数就判"云台不可用"，
 * 但**绝不能让主循环跟着停**——串口和键盘必须一直能工作。 */
static void Mission_BootStepFailed(uint32_t now_ms)
{
    if (boot_fail_count < GIMBAL_BOOT_FAIL_LIMIT)
    {
        boot_fail_count++;
    }
    if (boot_fail_count >= GIMBAL_BOOT_FAIL_LIMIT)
    {
        gimbal_boot_state = GIMBAL_BOOT_FAILED;
        boot_retry_ms = now_ms;
    }
}

static HAL_StatusTypeDef Mission_UpdateGimbalBoot(uint32_t now_ms)
{
    HAL_StatusTypeDef status;
    uint16_t request_id;

    switch (gimbal_boot_state)
    {
        case GIMBAL_BOOT_SET_YAW_MODE:
            status = Motor_SetMode(GIMBAL_YAW_ID, GIMBAL_MODE);
            if (status == HAL_OK)
            {
                gimbal_boot_state = GIMBAL_BOOT_SET_PITCH_MODE;
                boot_fail_count = 0U;
            }
            else
            {
                Mission_BootStepFailed(now_ms);
            }
            return HAL_OK;

        case GIMBAL_BOOT_SET_PITCH_MODE:
            status = Motor_SetMode(GIMBAL_PITCH_ID, GIMBAL_MODE);
            if (status == HAL_OK)
            {
                gimbal_boot_state = GIMBAL_BOOT_READ_YAW;
                boot_fail_count = 0U;
            }
            else
            {
                Mission_BootStepFailed(now_ms);
            }
            return HAL_OK;

        case GIMBAL_BOOT_READ_YAW:
        case GIMBAL_BOOT_READ_PITCH:
            request_id = (gimbal_boot_state == GIMBAL_BOOT_READ_YAW)
                       ? GIMBAL_YAW_ID : GIMBAL_PITCH_ID;
            status = Motor_RequestEncoder(request_id);
            if (status == HAL_OK)
            {
                gimbal_boot_state = (request_id == GIMBAL_YAW_ID)
                                  ? GIMBAL_BOOT_WAIT_YAW
                                  : GIMBAL_BOOT_WAIT_PITCH;
                encoder_request_time = now_ms;
                boot_fail_count = 0U;
            }
            else
            {
                Mission_BootStepFailed(now_ms);
            }
            return HAL_OK;

        case GIMBAL_BOOT_WAIT_YAW:
        case GIMBAL_BOOT_WAIT_PITCH:
            if ((uint32_t)(now_ms - encoder_request_time) >=
                GIMBAL_ENCODER_TIMEOUT_MS)
            {
                encoder_retry_count++;
                if (encoder_retry_count >= GIMBAL_ENCODER_RETRIES)
                {
                    gimbal_boot_state = GIMBAL_BOOT_FAILED;
                }
                else
                {
                    gimbal_boot_state =
                        (gimbal_boot_state == GIMBAL_BOOT_WAIT_YAW)
                        ? GIMBAL_BOOT_READ_YAW
                        : GIMBAL_BOOT_READ_PITCH;
                }
            }
            return HAL_OK;

        case GIMBAL_BOOT_READY:
            return HAL_OK;

        case GIMBAL_BOOT_FAILED:
            /* 伺服后来才上电/线才插好时，不用重新烧录或复位：
             * 每 2 s 自己重来一遍上电自检。 */
            if ((uint32_t)(now_ms - boot_retry_ms) >= GIMBAL_BOOT_RETRY_MS)
            {
                boot_retry_ms = now_ms;
                boot_fail_count = 0U;
                gimbal_boot_state = GIMBAL_BOOT_SET_YAW_MODE;
            }
            return HAL_OK;

        default:
            return HAL_OK;
    }
}

static int32_t Gimbal_AngleToCounts(int16_t angle_cdeg, int8_t sign)
{
    int32_t scaled = (int32_t)angle_cdeg * 16384L * sign;

    if (scaled >= 0)
    {
        return (scaled + 18000L) / 36000L;
    }
    return (scaled - 18000L) / 36000L;
}

/* Gimbal_AngleToCounts 的逆运算：编码器计数 → 0.01°。
 * 注意 sign 在反解里要取倒数，±1 的倒数还是它自己，所以直接乘。 */
static int32_t Gimbal_CountsToCdeg(int64_t delta_counts, int8_t sign)
{
    int64_t scaled = (delta_counts * 36000LL) / 16384LL;

    if (sign < 0)
    {
        scaled = -scaled;
    }
    if (scaled > 30000LL)
    {
        scaled = 30000LL;
    }
    else if (scaled < -30000LL)
    {
        scaled = -30000LL;
    }
    return (int32_t)scaled;
}

/* 实测角度（相对上电零点）。哪根轴还没回读过就填 0，不编造数据。 */
static void Mission_ActualAngles(int16_t *yaw_cdeg, int16_t *pitch_cdeg)
{
    if (yaw_cdeg != NULL)
    {
        if (yaw_position_valid != 0U)
        {
            *yaw_cdeg = (int16_t)Gimbal_CountsToCdeg(
                yaw_position - yaw_boot_position, GIMBAL_YAW_SIGN);
        }
        else
        {
            *yaw_cdeg = 0;
        }
    }

    if (pitch_cdeg != NULL)
    {
        if (pitch_position_valid != 0U)
        {
            *pitch_cdeg = (int16_t)Gimbal_CountsToCdeg(
                pitch_position - pitch_boot_position, GIMBAL_PITCH_SIGN);
        }
        else
        {
            *pitch_cdeg = 0;
        }
    }
}

/* 每 50 ms 轮流问一根轴的编码器（每轴 10 Hz）。
 * 自检阶段不插队：那时状态机自己会发请求，多出来的回帧只会打乱它的超时计数。 */
static void Mission_EncoderPoll(uint32_t now_ms)
{
    uint16_t request_id;

    if (gimbal_boot_state != GIMBAL_BOOT_READY &&
        gimbal_boot_state != GIMBAL_BOOT_FAILED)
    {
        return;
    }

    if ((uint32_t)(now_ms - encoder_poll_ms) < 50U)
    {
        return;
    }
    encoder_poll_ms = now_ms;

    request_id = (encoder_poll_axis != 0U) ? GIMBAL_PITCH_ID : GIMBAL_YAW_ID;
    encoder_poll_axis = (uint8_t)((encoder_poll_axis != 0U) ? 0U : 1U);
    (void)Motor_RequestEncoder(request_id);
}

static HAL_StatusTypeDef Gimbal_Apply(const gcode_frame_t *frame)
{
    int64_t yaw_target;
    int64_t pitch_target;
    int32_t yaw_delta;
    int32_t pitch_delta;
    HAL_StatusTypeDef status;

    if (gimbal_boot_state != GIMBAL_BOOT_READY ||
        frame->yaw_cdeg < -GIMBAL_YAW_LIMIT_CDEG ||
        frame->yaw_cdeg > GIMBAL_YAW_LIMIT_CDEG ||
        frame->pitch_cdeg < -GIMBAL_PITCH_LIMIT_CDEG ||
        frame->pitch_cdeg > GIMBAL_PITCH_LIMIT_CDEG)
    {
        return HAL_ERROR;
    }

    yaw_delta = Gimbal_AngleToCounts(frame->yaw_cdeg, GIMBAL_YAW_SIGN);
    pitch_delta = Gimbal_AngleToCounts(frame->pitch_cdeg,
                                       GIMBAL_PITCH_SIGN);
    yaw_target = yaw_boot_position + yaw_delta;
    pitch_target = pitch_boot_position + pitch_delta;
    if (yaw_target < -8388607LL || yaw_target > 8388607LL ||
        pitch_target < -8388607LL || pitch_target > 8388607LL)
    {
        return HAL_ERROR;
    }

    if (!yaw_enabled)
    {
        status = Motor_Enable(GIMBAL_YAW_ID, 1U);
        if (status != HAL_OK)
        {
            return status;
        }
        yaw_enabled = 1U;
        return HAL_BUSY;
    }
    if (!pitch_enabled)
    {
        status = Motor_Enable(GIMBAL_PITCH_ID, 1U);
        if (status != HAL_OK)
        {
            return status;
        }
        pitch_enabled = 1U;
        return HAL_BUSY;
    }

    status = Motor_MoveAbsolute(GIMBAL_YAW_ID, GIMBAL_SPEED_RPM,
                                GIMBAL_ACCEL, (int32_t)yaw_target);
    if (status != HAL_OK)
    {
        return status;
    }
    gimbal_active = 1U;
    status = Motor_MoveAbsolute(GIMBAL_PITCH_ID, GIMBAL_SPEED_RPM,
                                GIMBAL_ACCEL, (int32_t)pitch_target);
    if (status != HAL_OK)
    {
        (void)Mission_StopGimbal();
        return status;
    }

    gimbal_stop_pending = 0U;
    return HAL_OK;
}

static uint8_t Mission_KeyModeMatches(uint8_t keypad_mode_value,
                                      uint8_t gcode_mode)
{
    return keypad_mode_value == gcode_mode &&
           keypad_mode_value >= KP_MODE_TARGET &&
           keypad_mode_value <= KP_MODE_CIRCLE;
}

static HAL_StatusTypeDef Mission_HandleGcode(uint32_t now_ms, int frame_type)
{
    gcode_frame_t frame;
    uint8_t selected_mode = keypad_mode();
    HAL_StatusTypeDef status;

    if (frame_type != FRAME_G)
    {
        return HAL_OK;
    }
    if (!gcode_get(&frame, now_ms))
    {
        return Mission_StopGimbal();
    }

    if (selected_mode == KP_MODE_TRACK && keypad_is_complete())
    {
        if (frame.mode == MODE_HOME)
        {
            keypad_notify_g();
        }
        return Mission_StopGimbal();
    }

    /* 只有"键盘确实选过模式、且和 $G 的 mode 对不上"才拦。
     *
     * 原来多了一个 !keypad_is_complete()：键盘没按过就整条 $G 丢掉，
     * 后果是上位机用命令行 --mode 跑的时候，云台一动不动、激光永远灭，
     * 而派那边照样打印"播放完成 迟到 0 帧"——现场极难判断到底是谁的问题。
     * 没选过模式就信任上位机（正常流程走 --wait-key，两边一定一致）。 */
    if (keypad_is_complete() &&
        !Mission_KeyModeMatches(selected_mode, frame.mode))
    {
        return Mission_StopGimbal();
    }

    status = Gimbal_Apply(&frame);
    if (status == HAL_BUSY)
    {
        (void)Laser_SetEnabled(0U);
        if (gimbal_active)
        {
            (void)Mission_StopGimbal();
        }
        return HAL_OK;
    }
    if (status != HAL_OK)
    {
        (void)Mission_StopGimbal();
        return HAL_OK;
    }

    keypad_notify_g();
    last_gcode_time = frame.last_ms;
    return Laser_SetEnabled(frame.laser);
}

HAL_StatusTypeDef Mission_Init(void)
{
    (void)Laser_SetEnabled(0U);
    vision_reset();
    keypad_init(Mission_KeypadTransmit);

    gimbal_boot_state = GIMBAL_BOOT_SET_YAW_MODE;
    encoder_request_time = HAL_GetTick();
    encoder_retry_count = 0U;
    boot_fail_count = 0U;
    boot_retry_ms = 0U;
    yaw_boot_position = 0;
    pitch_boot_position = 0;
    yaw_enabled = 0U;
    pitch_enabled = 0U;
    gimbal_active = 0U;
    gimbal_stop_pending = 0U;
    gimbal_stop_retry_count = 0U;
    last_gcode_time = 0U;
    status_sequence = 0U;
    status_last_tick = HAL_GetTick();
    uart_hw_error_seen = 0U;
    previous_keypad_mode = KP_MODE_NONE;
    previous_keypad_complete = 0U;
    uart_rx_error = 0U;
    uart_tx_error = 0U;

    HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    return HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
}

static uint32_t Mission_StatusWireCount(uint32_t count)
{
    return (count > 999999999UL) ? 999999999UL : count;
}

void Mission_StatusTick(uint32_t now_ms)
{
    char buffer[72];
    vision_stats_t stats;
    uint8_t flags = 0U;
    uint8_t checksum = 0U;
    int body_length;
    int suffix_length;
    uint32_t rx_ok;
    uint32_t rx_err;
    int16_t yaw_cdeg;
    int16_t pitch_cdeg;

    if ((uint32_t)(now_ms - status_last_tick) < 100U)
    {
        return;
    }
    status_last_tick = now_ms;

    vision_get_stats(&stats);
    /* 这里是**实测**编码器角，不是指令回显：上位机本来就不知道自己发了什么吗？
     * 知道。抄一遍发出去的数字对排查没用，要看的是电机有没有跟上。 */
    Mission_ActualAngles(&yaw_cdeg, &pitch_cdeg);
    rx_ok = Mission_StatusWireCount(stats.rx_ok);
    rx_err = Mission_StatusWireCount(stats.rx_err);

    if (gimbal_boot_state == GIMBAL_BOOT_READY)
    {
        flags |= 0x01U;
    }
    if (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_0) == GPIO_PIN_SET)
    {
        flags |= 0x02U;
    }
    if (stats.overflow != 0U)
    {
        flags |= 0x04U;
    }
    if (uart_hw_error_seen != 0U)
    {
        flags |= 0x08U;
    }
    if (keypad_is_complete() != 0U)
    {
        flags |= 0x10U;
    }
    if (BSP_CAN_TxIsHealthy() != 0U)
    {
        flags |= 0x20U;
    }

    body_length = snprintf(
        buffer,
        sizeof(buffer),
        "$S,%u,%d,%d,%lu,%lu,%u,%u",
        (unsigned)status_sequence,
        (int)yaw_cdeg,
        (int)pitch_cdeg,
        (unsigned long)rx_ok,
        (unsigned long)rx_err,
        (unsigned)stats.last_g_seq,
        (unsigned)flags
    );
    if (body_length <= 0 || body_length >= (int)sizeof(buffer))
    {
        return;
    }

    for (int i = 1; i < body_length; i++)
    {
        checksum ^= (uint8_t)buffer[i];
    }

    suffix_length = snprintf(
        &buffer[body_length],
        sizeof(buffer) - (size_t)body_length,
        "*%02X\r\n",
        (unsigned)checksum
    );
    if (suffix_length <= 0)
    {
        return;
    }

    body_length += suffix_length;
    if (body_length > 56 || body_length >= (int)sizeof(buffer))
    {
        return;
    }

    if (Mission_UartTransmit((const uint8_t *)buffer,
                             (uint16_t)body_length,
                             6U) == HAL_OK)
    {
        status_sequence = (uint16_t)(status_sequence + 1U);
    }
}

HAL_StatusTypeDef Mission_Update(uint32_t now_ms)
{
    uint32_t can_id;
    BSP_CAN_FrameTypeDef can_frame;
    uint8_t selected_mode;
    uint8_t selected_complete;
    int frame_type;
    HAL_StatusTypeDef status;

    if (uart_tx_error)
    {
        status = Mission_StopGimbal();
        return (status == HAL_BUSY) ? HAL_OK : HAL_ERROR;
    }

    if (uart_rx_error)
    {
        status = Mission_RecoverUartRx();
        if (status != HAL_OK)
        {
            return status;
        }
    }

    if (gimbal_stop_pending)
    {
        status = Mission_StopGimbal();
        if (status == HAL_BUSY)
        {
            return HAL_OK;
        }
        if (status != HAL_OK)
        {
            return status;
        }
    }

    keypad_stm32_poll(now_ms);
    keypad_tick(now_ms);

    selected_mode = keypad_mode();
    selected_complete = keypad_is_complete();
    if (selected_mode != previous_keypad_mode)
    {
        status = Mission_StopGimbal();
        if (status == HAL_BUSY)
        {
            return HAL_OK;
        }
        if (status != HAL_OK)
        {
            return status;
        }

        if (previous_keypad_mode == KP_MODE_TRACK ||
            selected_mode == KP_MODE_TRACK)
        {
            status = (selected_mode == KP_MODE_TRACK)
                   ? LineFollower_Init()
                   : LineFollower_Stop();
            if (status != HAL_OK)
            {
                return status;
            }
        }
        else if (selected_mode != KP_MODE_NONE)
        {
            status = LineFollower_Stop();
            if (status != HAL_OK)
            {
                return status;
            }
        }
        previous_keypad_mode = selected_mode;
    }

    if (selected_mode == KP_MODE_TRACK &&
        selected_complete && !previous_keypad_complete)
    {
        status = LineFollower_Init();
        if (status != HAL_OK)
        {
            return status;
        }
    }
    else if (previous_keypad_complete && !selected_complete)
    {
        status = (selected_mode == KP_MODE_TRACK)
               ? LineFollower_Stop()
               : Mission_StopGimbal();
        if (status == HAL_BUSY)
        {
            return HAL_OK;
        }
        if (status != HAL_OK)
        {
            return status;
        }
    }
    previous_keypad_complete = selected_complete;

    while (BSP_CAN_Receive(&can_frame))
    {
        can_id = can_frame.id;
        Mission_HandleEncoderReply(can_id, can_frame.length, can_frame.data);
    }

    status = Mission_UpdateGimbalBoot(now_ms);
    if (status != HAL_OK)
    {
        (void)Mission_StopGimbal();
        return status;
    }

    /* 自检完成后开始周期回读实测角度，供 `$S` 上报 */
    Mission_EncoderPoll(now_ms);

    while ((frame_type = vision_poll(now_ms)) != FRAME_NONE)
    {
        status = Mission_HandleGcode(now_ms, frame_type);
        if (status == HAL_BUSY)
        {
            break;
        }
        if (status != HAL_OK)
        {
            (void)Mission_StopGimbal();
            return status;
        }
    }
    if (vision_take_fault())
    {
        status = Mission_StopGimbal();
        if (status == HAL_BUSY)
        {
            status = HAL_OK;
        }
        if (status != HAL_OK)
        {
            return status;
        }
    }

    if (gimbal_active)
    {
        gcode_frame_t current;
        if (!gcode_get(&current, now_ms) ||
            (uint32_t)(now_ms - last_gcode_time) > GCODE_TIMEOUT_MS)
        {
            status = Mission_StopGimbal();
            if (status == HAL_BUSY)
            {
                status = HAL_OK;
            }
            if (status != HAL_OK)
            {
                return status;
            }
        }
    }
    else
    {
        (void)Laser_SetEnabled(0U);
    }

    if (selected_mode == KP_MODE_TRACK && selected_complete)
    {
        status = LineFollower_Update();
        if (status != HAL_OK)
        {
            (void)LineFollower_Stop();
            (void)Laser_SetEnabled(0U);
            return status;
        }
    }

    return HAL_OK;
}
