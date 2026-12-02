/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2024 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "slcd_init.h"
#include "mlib_types.h"
#include "slcd_engine.h"

/*******************************************************************************
 * Typedef
 ******************************************************************************/

/*******************************************************************************
 * Prototypes
 ******************************************************************************/


/*******************************************************************************
 * Constants
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/
tSLCD_Engine slcdEngine;

const uint8_t slcd_lcd_gpio_seg_pin[] = {
    16, /* SLCD P01 --- LCD_P16. */
    17, /* SLCD P02 --- LCD_P17. */
    18, /* SLCD P03 --- LCD_P18. */
    19, /* SLCD P04 --- LCD_P19. */
    20, /* SLCD P05 --- LCD_P20. */
    21, /* SLCD P06 --- LCD_P21. */
    22, /* SLCD P07 --- LCD_P22. */
    23, /* SLCD P08 --- LCD_P23. */
    24, /* SLCD P09 --- LCD_P24. */
    25, /* SLCD P10 --- LCD_P25. */
    26, /* SLCD P11 --- LCD_P26. */
    27, /* SLCD P12 --- LCD_P27. */
};

/*******************************************************************************
 * Code
 ******************************************************************************/

void BOARD_SetSlcdBackPlanePhase(void)
{
    SLCD_SetBackPlanePhase(LCD, 28, kSLCD_PhaseAActivate); /* SLCD COM13 --- LCD_P28. */
    SLCD_SetBackPlanePhase(LCD, 29, kSLCD_PhaseBActivate); /* SLCD COM14 --- LCD_P29. */
    SLCD_SetBackPlanePhase(LCD, 30, kSLCD_PhaseCActivate); /* SLCD COM15 --- LCD_P30. */
    SLCD_SetBackPlanePhase(LCD, 31, kSLCD_PhaseDActivate); /* SLCD COM16 --- LCD_P31. */
}

static void SLCD_ClearDisplay(void)
{
    uint8_t index;

    for (index = 0U; index < (sizeof(slcd_lcd_gpio_seg_pin) / sizeof(slcd_lcd_gpio_seg_pin[0])); index++)
    {
        SLCD_SetFrontPlaneSegments(LCD, slcd_lcd_gpio_seg_pin[index], 0U);
    }
}

static void SLCD_SetLCDPin(lcd_set_type_t type, uint32_t lcd_pin, uint8_t pin_val, int32_t on)
{
    assert(lcd_pin > 0);

    uint8_t gpio_pin = 0;
    uint8_t bit_val  = 0;
    uint8_t i        = 0;

    /* lcd _pin starts from 1. */
    gpio_pin = slcd_lcd_gpio_seg_pin[lcd_pin - 1];

    if (type == SLCD_Set_Num)
    {
        SLCD_SetFrontPlaneSegments(LCD, gpio_pin, (on ? pin_val : 0));
    }
    else
    {
        for (i = 0; i < 8; ++i)
        {
            bit_val = (uint8_t)(pin_val >> i) & 0x1U;
            if (bit_val)
            {
                SLCD_SetFrontPlaneOnePhase(LCD, gpio_pin, (slcd_phase_index_t)i, on);
            }
        }
    }
}

void BOARD_InitSLCD(void)
{
	CLOCK_SetupFRO16KClocking(kCLKE_16K_COREMAIN);

	slcd_config_t config;
	/* SLCD get default configure. */
    /*
     * config.displayMode = kSLCD_NormalMode;
     * config.frameFreqIntEnable = false;
     * config.faultConfig = NULL;
     */
    SLCD_GetDefaultConfig(&config);

    /* Verify and Complete the configuration structure. */
#if !(defined(FSL_FEATURE_SLCD_LP_CONTROL) && FSL_FEATURE_SLCD_LP_CONTROL)
    /*
     * config.powerSupply = kSLCD_InternalVll3UseChargePump;
     * config.voltageTrim = kSLCD_RegulatedVolatgeTrim08;
     * config.lowPowerBehavior = kSLCD_EnabledInWaitStop;
     */
    config.clkConfig          = &slcdClkConfig;
    config.loadAdjust         = kSLCD_HighLoadOrSlowestClkSrc;
#endif
    config.dutyCycle          = APP_SLCD_DUTY_CYCLE;
    config.slcdLowPinEnabled  = APP_SLCD_LOW_PIN_ENABLED;
    config.slcdHighPinEnabled = APP_SLCD_HIGH_PIN_ENABLED;
    config.backPlaneLowPin    = APP_SLCD_BACK_PANEL_LOW_PIN;
    config.backPlaneHighPin   = APP_SLCD_BACK_PANEL_HIGH_PIN;

    config.faultConfig = NULL;
    /* SLCD Initialize. */
    SLCD_Init(LCD, &config);

    BOARD_SetSlcdBackPlanePhase();

    /* Starts SLCD display. */
    SLCD_StartDisplay(LCD);

    memset(&slcdEngine, 0, sizeof(tSLCD_Engine));

    SLCD_Engine_Init(&slcdEngine, SLCD_SetLCDPin);
}

/*!
 * @brief Displays a signed speed value on the SLCD.
 * @param speed_rpm Speed in rpm, clipped to four display digits.
 */
void SLCD_DisplaySpeed(int16_t speed_rpm)
{
    uint8_t digit[4];
    bool_t isNegative = false;
    uint16_t absSpeed;

    /* Clear display and show the sign icon for negative values. */
    SLCD_ClearDisplay();

    if(speed_rpm < 0)
    {
        isNegative = true;
        absSpeed = (uint16_t)(-speed_rpm);
        SLCD_Engine_Show_Icon(&slcdEngine, ICON_5G, SLCD_ON);
    }
    else
    {
        absSpeed = (uint16_t)speed_rpm;
        SLCD_Engine_Show_Icon(&slcdEngine, ICON_5G, SLCD_OFF);
    }

    /* Clip to four display digits. */
    if(absSpeed > 9999)
        absSpeed = 9999;

    /* Split rpm value into decimal digits. */
    digit[0] = absSpeed % 10;           /* ones */
    digit[1] = (absSpeed / 10) % 10;    /* tens */
    digit[2] = (absSpeed / 100) % 10;   /* hundreds */
    digit[3] = absSpeed / 1000;         /* thousands */

    /* Update SLCD numeric positions. */
    for(uint8_t i=0; i < 4; i++)
    {
        SLCD_Engine_Show_Num(&slcdEngine, digit[i], i, SLCD_ON);
    }
}

/*!
 * @brief Displays the current HMI mode using the center two SLCD positions.
 */
void SLCD_DisplayMode(uint16_t mode)
{
    SLCD_ClearDisplay();

    if (mode == 1U)
    {
        (void)SLCD_Engine_Show_Letter(&slcdEngine, 'A', 2, SLCD_ON);
        (void)SLCD_Engine_Show_Letter(&slcdEngine, 'H', 3, SLCD_ON);
    }
    else
    {
        (void)SLCD_Engine_Show_Letter(&slcdEngine, 'U', 2, SLCD_ON);
        (void)SLCD_Engine_Show_Letter(&slcdEngine, 'A', 3, SLCD_ON);
    }
}
