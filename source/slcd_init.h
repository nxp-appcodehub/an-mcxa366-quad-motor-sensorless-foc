/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2024 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _SLCD_INIT_H_
#define _SLCD_INIT_H_

#include "fsl_slcd.h"

#if defined(__cplusplus)
extern "C" {
#endif /* __cplusplus */


/******************************************************************************
 * Define
 ******************************************************************************/
#define APP_SLCD_DUTY_CYCLE          kSLCD_1Div4DutyCycle
#define APP_SLCD_LOW_PIN_ENABLED     0xFFFF0000U /* LCD_P16-P31 = 1. */
#define APP_SLCD_HIGH_PIN_ENABLED    0U
#define APP_SLCD_BACK_PANEL_LOW_PIN  0xF0000000U /* LCD_P28-P31 = 1. */
#define APP_SLCD_BACK_PANEL_HIGH_PIN 0U
#define LCD LCD0

#define SLCD_ON   1U
#define SLCD_OFF  0U

/*******************************************************************************
 * API
 ******************************************************************************/
extern const uint8_t slcd_lcd_gpio_seg_pin[];

void BOARD_InitSLCD(void);
void SLCD_DisplaySpeed(int16_t speed_rpm);
void SLCD_DisplayMode(uint16_t mode);

#if defined(__cplusplus)
}
#endif /* __cplusplus */

#endif /* _SLCD_INIT_H_  */
