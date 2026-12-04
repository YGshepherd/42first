#ifndef MISSION_H
#define MISSION_H

#include "main.h"

HAL_StatusTypeDef Mission_Init(void);
HAL_StatusTypeDef Mission_Update(uint32_t now_ms);
void Mission_StatusTick(uint32_t now_ms);

#endif
