#ifndef GIMBAL_CONFIG_H
#define GIMBAL_CONFIG_H

/* 画圆任务要求云台在车行驶一圈的过程中连续转过去，所以横向不再是 ±30°。
 * ±180°（18000 cdeg）仍然落在 `$G` 的 int16 范围内（上限 ±327.67°）。
 * 注意：机械上"能转 360° 但只允许转一圈"，闭环侧要保证不绕第二圈。 */
#define GIMBAL_YAW_LIMIT_CDEG    18000
#define GIMBAL_PITCH_LIMIT_CDEG  2000
#define GIMBAL_YAW_SIGN          1
#define GIMBAL_PITCH_SIGN        1

#endif
