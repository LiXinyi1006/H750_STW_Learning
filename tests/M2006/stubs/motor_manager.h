#ifndef MOTOR_MANAGER_H
#define MOTOR_MANAGER_H
#include "bsp_can.h"
typedef void (*MotorManager_FrameCallback)(uint8_t, const BSP_CAN_Frame *, void *);
HAL_StatusTypeDef MotorManager_RegisterAuxFrame(uint8_t, uint32_t, MotorManager_FrameCallback, void *);
uint8_t MotorManager_IsEmergencyStopped(void);
uint32_t MotorManager_GetHostTimeout(void);
#endif
