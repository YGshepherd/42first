#ifndef __LINE_FOLLOWER_H
#define __LINE_FOLLOWER_H

#include "main.h"
#include "motor_protocol.h"
#include <stdint.h>

/* Configure these to match the physical motor mounting and wiring. */
#ifndef LINE_MOTOR_LEFT_ID
#define LINE_MOTOR_LEFT_ID              1U
#endif

#ifndef LINE_MOTOR_RIGHT_ID
#define LINE_MOTOR_RIGHT_ID             2U
#endif

#ifndef LINE_MOTOR_LEFT_FORWARD_DIR
#define LINE_MOTOR_LEFT_FORWARD_DIR     MOTOR_DIR_CW
#endif

#ifndef LINE_MOTOR_RIGHT_FORWARD_DIR
#define LINE_MOTOR_RIGHT_FORWARD_DIR    MOTOR_DIR_CCW
#endif

/* Set to 1 if the sensor LED over the line is on; otherwise set to 0. */
#ifndef LINE_RAW_VALUE
#define LINE_RAW_VALUE                  1U
#endif

#ifndef LINE_SENSOR_ORDER_REVERSED
#define LINE_SENSOR_ORDER_REVERSED      0U
#endif

#ifndef LINE_FOLLOWER_AUTO_START
#define LINE_FOLLOWER_AUTO_START        1U
#endif

#define LINE_CONTROL_PERIOD_MS          10U

typedef enum
{
    LINE_FOLLOWER_STOPPED = 0,
    LINE_FOLLOWER_WAITING_START,
    LINE_FOLLOWER_RUNNING,
    LINE_FOLLOWER_LINE_LOST,
    LINE_FOLLOWER_COMPLETE
} LineFollower_StateTypeDef;

extern volatile uint8_t LineFollower_DebugSensorValues[8];
extern volatile uint8_t LineFollower_DebugSensorMask;
extern volatile uint8_t LineFollower_DebugLineDetected;
extern volatile float LineFollower_DebugPosition;
extern volatile float LineFollower_DebugPIDOutput;
extern volatile uint16_t LineFollower_DebugLeftSpeedRPM;
extern volatile uint16_t LineFollower_DebugRightSpeedRPM;
extern volatile uint32_t LineFollower_DebugUpdateCount;
extern volatile LineFollower_StateTypeDef LineFollower_DebugState;
extern volatile HAL_StatusTypeDef LineFollower_DebugLastMotorStatus;

typedef struct
{
    GPIO_PinState line_level;
    float kp;
    float ki;
    float kd;
    float base_speed_rpm;
    float left_max_speed_rpm;
    float right_max_speed_rpm;
    float left_max_accel_rpm_s;
    float right_max_accel_rpm_s;
    uint8_t driver_accel;
} LineFollower_ConfigTypeDef;

extern LineFollower_ConfigTypeDef LineFollower_Config;

HAL_StatusTypeDef LineFollower_Init(void);
HAL_StatusTypeDef LineFollower_Start(void);
HAL_StatusTypeDef LineFollower_Stop(void);

HAL_StatusTypeDef LineFollower_Update(void);
LineFollower_StateTypeDef LineFollower_GetState(void);

#endif
