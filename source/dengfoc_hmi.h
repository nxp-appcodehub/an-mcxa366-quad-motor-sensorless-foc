/*
 * Copyright 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef DENGFOC_HMI_H_
#define DENGFOC_HMI_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DENGFOC_HMI_OWNER_FREEMASTER (0U)
#define DENGFOC_HMI_OWNER_BUTTON     (1U)

#define DENGFOC_HMI_MODE_AUTO_QUEUE (0U)
#define DENGFOC_HMI_MODE_MANUAL     (1U)

#define DENGFOC_HMI_TARGET_ALL (0U)
#define DENGFOC_HMI_TARGET_M1  (1U)
#define DENGFOC_HMI_TARGET_M2  (2U)
#define DENGFOC_HMI_TARGET_M3  (3U)
#define DENGFOC_HMI_TARGET_M4  (4U)

extern volatile uint16_t g_u16HmiEnabled;
extern volatile uint16_t g_u16HmiControlOwner;
extern volatile uint16_t g_u16HmiMode;
extern volatile uint16_t g_u16HmiSelectedMotor;
extern volatile uint16_t g_u16HmiSpeedPresetIndex;
extern volatile uint16_t g_u16HmiRunRequest;
extern volatile uint16_t g_u16HmiLastButtonEvent;
extern volatile uint16_t g_u16HmiSlcdInitialized;
extern volatile uint16_t g_u16HmiAutoQueueEnabled;
extern volatile uint16_t g_u16HmiAutoQueueStep;
extern volatile uint32_t g_u32HmiAutoQueueCycles;
extern volatile uint32_t g_u32HmiFmOverrideCount;
extern volatile float g_fltHmiSpeedPresetRpm;

extern volatile uint16_t g_u16PowerAdcRaw;
extern volatile uint16_t g_u16PowerAdcValid;
extern volatile uint16_t g_u16PowerAdcCmdSource;
extern volatile uint16_t g_u16PowerAdcTriggerSource;
extern volatile uint16_t g_u16PowerAdcLoopCount;
extern volatile uint32_t g_u32PowerAdcResfifoWord;
extern volatile uint32_t g_u32PowerAdcSampleCount;
extern volatile uint32_t g_u32PowerAdcMissCount;
extern volatile float g_fltPowerAdcBusVoltage;
extern volatile float g_fltPowerAdcBusVoltageScale;

void DENGFOC_HMI_Init(void);
void DENGFOC_HMI_SlowTick1ms(void);
void DENGFOC_HMI_UpdatePowerAdcSample(void);

#ifdef __cplusplus
}
#endif

#endif /* DENGFOC_HMI_H_ */