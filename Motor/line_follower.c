#include "line_follower.h"
#include "motor.h"

#define SENSOR_COUNT                 8U
#define BLACK_TRIGGER_SENSOR_COUNT   4U
#define PID_INTEGRAL_LIMIT           20.0f
#define PID_OUTPUT_LIMIT_RPM         80.0f

LineFollower_ConfigTypeDef LineFollower_Config = {
    .line_level = LINE_RAW_VALUE ? GPIO_PIN_SET : GPIO_PIN_RESET,
    .kp = 60.0f,
    .ki = 0.05f,
    .kd = 0.00f,
    .base_speed_rpm = 300.0f,
    .left_max_speed_rpm = 600.0f,
    .right_max_speed_rpm = 600.0f,
    .left_max_accel_rpm_s = 6000.0f,
    .right_max_accel_rpm_s = 6000.0f,
    .driver_accel = 200U
};

volatile uint8_t LineFollower_DebugSensorValues[SENSOR_COUNT] = {0};
volatile uint8_t LineFollower_DebugSensorMask;
volatile uint8_t LineFollower_DebugLineDetected;
volatile float LineFollower_DebugPosition;
volatile float LineFollower_DebugPIDOutput;
volatile uint16_t LineFollower_DebugLeftSpeedRPM;
volatile uint16_t LineFollower_DebugRightSpeedRPM;
volatile uint32_t LineFollower_DebugUpdateCount;
volatile LineFollower_StateTypeDef LineFollower_DebugState =
    LINE_FOLLOWER_STOPPED;
volatile HAL_StatusTypeDef LineFollower_DebugLastMotorStatus = HAL_OK;

static LineFollower_StateTypeDef line_follower_state = LINE_FOLLOWER_STOPPED;
static float left_speed_rpm;
static float right_speed_rpm;
static float integral;
static float previous_error;
static uint32_t previous_scan_ms;
static uint32_t previous_update_ms;
static uint8_t previous_error_valid;
static uint8_t all_black_latched;

static uint8_t LineFollower_ReadSensors(float *position)
{
    static const int16_t weights[SENSOR_COUNT] = {
        -5, -4, -2, -1, 1, 2, 4, 5
    };
    int32_t weighted_sum = 0;
    uint8_t count = 0;
    uint8_t sensor_mask = 0U;

    for (uint8_t channel = 0; channel < SENSOR_COUNT; channel++)
    {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4,
                          (channel & 0x01U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5,
                          (channel & 0x02U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6,
                          (channel & 0x04U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        HAL_Delay(1);

        GPIO_PinState raw_level = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7);
        LineFollower_DebugSensorValues[channel] =
            (raw_level == GPIO_PIN_SET) ? 1U : 0U;

        if (raw_level == LineFollower_Config.line_level)
        {
            sensor_mask |= (uint8_t)(1U << channel);
            uint8_t sensor_index = channel;

#if LINE_SENSOR_ORDER_REVERSED
            sensor_index = (SENSOR_COUNT - 1U) - channel;
#endif
            weighted_sum += weights[sensor_index];
            count++;
        }
    }

    LineFollower_DebugSensorMask = sensor_mask;
    if (count == 0U)
    {
        LineFollower_DebugLineDetected = 0U;
        LineFollower_DebugPosition = 0.0f;
        return 0U;
    }

    *position = (float)weighted_sum / (float)count;
    LineFollower_DebugLineDetected = 1U;
    LineFollower_DebugPosition = *position;
    return 1U;
}

static HAL_StatusTypeDef LineFollower_SendStop(void)
{
    HAL_StatusTypeDef left_status;
    HAL_StatusTypeDef right_status;

    left_status = Motor_Stop(LINE_MOTOR_LEFT_ID,
                             LineFollower_Config.driver_accel);
    right_status = Motor_Stop(LINE_MOTOR_RIGHT_ID,
                              LineFollower_Config.driver_accel);

    left_speed_rpm = 0.0f;
    right_speed_rpm = 0.0f;
    LineFollower_DebugLeftSpeedRPM = 0U;
    LineFollower_DebugRightSpeedRPM = 0U;
    LineFollower_DebugPIDOutput = 0.0f;
    LineFollower_DebugLastMotorStatus =
        (left_status != HAL_OK) ? left_status : right_status;

    if (left_status != HAL_OK)
    {
        return left_status;
    }

    return right_status;
}

static float LineFollower_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static float LineFollower_Ramp(float current,
                               float target,
                               float max_accel_rpm_s,
                               float elapsed_s)
{
    float max_change = max_accel_rpm_s * elapsed_s;

    if ((target - current) > max_change)
    {
        return current + max_change;
    }
    if ((current - target) > max_change)
    {
        return current - max_change;
    }
    return target;
}

static uint8_t LineFollower_ConfigValid(void)
{
    return LINE_MOTOR_LEFT_ID != LINE_MOTOR_RIGHT_ID &&
           LINE_MOTOR_LEFT_FORWARD_DIR <= MOTOR_DIR_CW &&
           LINE_MOTOR_RIGHT_FORWARD_DIR <= MOTOR_DIR_CW &&
           LINE_RAW_VALUE <= 1U &&
           (LineFollower_Config.line_level == GPIO_PIN_RESET ||
            LineFollower_Config.line_level == GPIO_PIN_SET) &&
           LineFollower_Config.base_speed_rpm >= 0.0f &&
           LineFollower_Config.left_max_speed_rpm > 0.0f &&
           LineFollower_Config.left_max_speed_rpm <= 3000.0f &&
           LineFollower_Config.right_max_speed_rpm > 0.0f &&
           LineFollower_Config.right_max_speed_rpm <= 3000.0f &&
           LineFollower_Config.base_speed_rpm <=
               LineFollower_Config.left_max_speed_rpm &&
           LineFollower_Config.base_speed_rpm <=
               LineFollower_Config.right_max_speed_rpm &&
           LineFollower_Config.left_max_accel_rpm_s > 0.0f &&
           LineFollower_Config.right_max_accel_rpm_s > 0.0f &&
           LineFollower_Config.driver_accel > 0U;
}

HAL_StatusTypeDef LineFollower_Init(void)
{
    if (!LineFollower_ConfigValid())
    {
        return HAL_ERROR;
    }

#if LINE_FOLLOWER_AUTO_START
    line_follower_state = LINE_FOLLOWER_WAITING_START;
#else
    line_follower_state = LINE_FOLLOWER_STOPPED;
#endif
    LineFollower_DebugState = line_follower_state;
    left_speed_rpm = 0.0f;
    right_speed_rpm = 0.0f;
    LineFollower_DebugLeftSpeedRPM = 0U;
    LineFollower_DebugRightSpeedRPM = 0U;
    LineFollower_DebugPIDOutput = 0.0f;
    integral = 0.0f;
    previous_error = 0.0f;
    previous_scan_ms = HAL_GetTick();
    previous_update_ms = HAL_GetTick();
    previous_error_valid = 0U;
    all_black_latched = 0U;
    LineFollower_DebugUpdateCount = 0U;
    LineFollower_DebugSensorMask = 0U;
    LineFollower_DebugLineDetected = 0U;
    LineFollower_DebugPosition = 0.0f;
    for (uint8_t channel = 0; channel < SENSOR_COUNT; channel++)
    {
        LineFollower_DebugSensorValues[channel] = 0U;
    }

    return LineFollower_SendStop();
}

HAL_StatusTypeDef LineFollower_Start(void)
{
    HAL_StatusTypeDef status;

    if (!LineFollower_ConfigValid())
    {
        return HAL_ERROR;
    }

    status = Motor_Enable(LINE_MOTOR_LEFT_ID, 1U);
    LineFollower_DebugLastMotorStatus = status;
    if (status != HAL_OK)
    {
        (void)LineFollower_SendStop();
        line_follower_state = LINE_FOLLOWER_STOPPED;
        LineFollower_DebugState = line_follower_state;
        return status;
    }

    status = Motor_Enable(LINE_MOTOR_RIGHT_ID, 1U);
    LineFollower_DebugLastMotorStatus = status;
    if (status != HAL_OK)
    {
        (void)Motor_Enable(LINE_MOTOR_LEFT_ID, 0U);
        (void)Motor_Enable(LINE_MOTOR_RIGHT_ID, 0U);
        line_follower_state = LINE_FOLLOWER_STOPPED;
        LineFollower_DebugState = line_follower_state;
        return status;
    }

    left_speed_rpm = 0.0f;
    right_speed_rpm = 0.0f;
    integral = 0.0f;
    previous_error = 0.0f;
    previous_scan_ms = HAL_GetTick();
    previous_update_ms = HAL_GetTick();
    previous_error_valid = 0U;
    line_follower_state = LINE_FOLLOWER_RUNNING;
    LineFollower_DebugState = line_follower_state;

    return HAL_OK;
}

HAL_StatusTypeDef LineFollower_Stop(void)
{
    HAL_StatusTypeDef status = LineFollower_SendStop();

    line_follower_state = LINE_FOLLOWER_STOPPED;
    LineFollower_DebugState = line_follower_state;
    previous_error_valid = 0U;

    return status;
}

HAL_StatusTypeDef LineFollower_Update(void)
{
    uint8_t line_detected;
    uint8_t black_sensor_count = 0U;
    uint8_t black_trigger;
    float position;
    float elapsed_s;
    float derivative;
    float output;
    float left_target;
    float right_target;
    float max_output;
    uint32_t now;
    HAL_StatusTypeDef status;

    LineFollower_DebugUpdateCount++;
    if (line_follower_state == LINE_FOLLOWER_STOPPED ||
        line_follower_state == LINE_FOLLOWER_COMPLETE)
    {
        return HAL_OK;
    }

    now = HAL_GetTick();
    if ((uint32_t)(now - previous_scan_ms) < LINE_CONTROL_PERIOD_MS)
    {
        return HAL_OK;
    }
    previous_scan_ms = now;

    line_detected = LineFollower_ReadSensors(&position);
    for (uint8_t channel = 0U; channel < SENSOR_COUNT; channel++)
    {
        if ((LineFollower_DebugSensorMask & (uint8_t)(1U << channel)) != 0U)
        {
            black_sensor_count++;
        }
    }
    black_trigger = (black_sensor_count >= BLACK_TRIGGER_SENSOR_COUNT);

    if (line_follower_state == LINE_FOLLOWER_WAITING_START)
    {
        if (!black_trigger)
        {
            all_black_latched = 0U;
            return HAL_OK;
        }

        if (!all_black_latched)
        {
            all_black_latched = 1U;
            return LineFollower_Start();
        }

        return HAL_OK;
    }

    if (black_trigger)
    {
        if (!all_black_latched)
        {
            HAL_StatusTypeDef stop_status;

            all_black_latched = 1U;
            stop_status = LineFollower_SendStop();
            line_follower_state = LINE_FOLLOWER_COMPLETE;
            LineFollower_DebugState = line_follower_state;
            previous_error_valid = 0U;
            return stop_status;
        }
    }
    else
    {
        all_black_latched = 0U;
    }

    if (!line_detected)
    {
        if (line_follower_state == LINE_FOLLOWER_LINE_LOST)
        {
            return HAL_OK;
        }

        line_follower_state = LINE_FOLLOWER_LINE_LOST;
        LineFollower_DebugState = line_follower_state;
        previous_error_valid = 0U;
        return LineFollower_SendStop();
    }

    if (position > -0.6f && position < 0.6f)
    {
        position = 0.0f;
    }
    LineFollower_DebugPosition = position;

    if (line_follower_state == LINE_FOLLOWER_LINE_LOST)
    {
        integral = 0.0f;
        previous_error = position;
        previous_update_ms = now;
        previous_error_valid = 0U;
        line_follower_state = LINE_FOLLOWER_RUNNING;
        LineFollower_DebugState = line_follower_state;
    }

    elapsed_s = (float)(now - previous_update_ms) / 1000.0f;
    if (elapsed_s <= 0.0f)
    {
        elapsed_s = (float)LINE_CONTROL_PERIOD_MS / 1000.0f;
    }

    integral += position * elapsed_s;
    integral = LineFollower_Clamp(integral,
                                  -PID_INTEGRAL_LIMIT,
                                  PID_INTEGRAL_LIMIT);

    derivative = 0.0f;
    if (previous_error_valid)
    {
        derivative = (position - previous_error) / elapsed_s;
    }

    output = (LineFollower_Config.kp * position) +
             (LineFollower_Config.ki * integral) +
             (LineFollower_Config.kd * derivative);
    max_output = PID_OUTPUT_LIMIT_RPM;
    output = LineFollower_Clamp(output, -max_output, max_output);
    LineFollower_DebugPIDOutput = output;

    /*
     * Positive position means the line is to the right, so the left wheel
     * speeds up and the right wheel slows down to steer toward the line.
     */
    left_target = LineFollower_Clamp(
        LineFollower_Config.base_speed_rpm + output,
        0.0f,
        LineFollower_Config.left_max_speed_rpm);
    right_target = LineFollower_Clamp(
        LineFollower_Config.base_speed_rpm - output,
        0.0f,
        LineFollower_Config.right_max_speed_rpm);

    left_speed_rpm = LineFollower_Ramp(
        left_speed_rpm, left_target,
        LineFollower_Config.left_max_accel_rpm_s, elapsed_s);
    right_speed_rpm = LineFollower_Ramp(
        right_speed_rpm, right_target,
        LineFollower_Config.right_max_accel_rpm_s, elapsed_s);

    LineFollower_DebugLeftSpeedRPM = (uint16_t)(left_speed_rpm + 0.5f);
    LineFollower_DebugRightSpeedRPM = (uint16_t)(right_speed_rpm + 0.5f);

    status = Motor_RunSpeed(LINE_MOTOR_LEFT_ID,
                            LINE_MOTOR_LEFT_FORWARD_DIR,
                            LineFollower_DebugLeftSpeedRPM,
                            LineFollower_Config.driver_accel);
    LineFollower_DebugLastMotorStatus = status;
    if (status != HAL_OK)
    {
        (void)LineFollower_Stop();
        LineFollower_DebugLastMotorStatus = status;
        return status;
    }

    status = Motor_RunSpeed(LINE_MOTOR_RIGHT_ID,
                            LINE_MOTOR_RIGHT_FORWARD_DIR,
                            LineFollower_DebugRightSpeedRPM,
                            LineFollower_Config.driver_accel);
    LineFollower_DebugLastMotorStatus = status;
    if (status != HAL_OK)
    {
        (void)LineFollower_Stop();
        LineFollower_DebugLastMotorStatus = status;
        return status;
    }

    previous_error = position;
    previous_update_ms = now;
    previous_error_valid = 1U;

    return HAL_OK;
}

LineFollower_StateTypeDef LineFollower_GetState(void)
{
    return line_follower_state;
}
