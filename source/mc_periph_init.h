/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2024, 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/*
 * Motor control peripheral configuration (PWM, ADC, timing) for the four-motor
 * DengFOC hardware.
 */

#ifndef _MC_PERIPH_INIT_H_
#define _MC_PERIPH_INIT_H_

#include "fsl_device_registers.h"
#include "dengfoc_motor_config.h"
#include "mcdrv_pwm3ph_epwm.h"
#include "mcdrv_adc_mcxa20.h"
#include "mcdrv_enc_eqd.h"
#include "fsl_clock.h"
#include "fsl_lpcmp.h"
#include "fsl_inputmux.h"
#include "fsl_common_arm.h"

#if defined(__cplusplus)
extern "C" {
#endif /* __cplusplus */

  /* Structure used during clocks and modulo calculations */
typedef struct _clock_setup
{
    uint32_t ui32FastPeripheralClock;
    uint32_t ui32CpuFrequency;
    uint32_t ui32BusClock;
    uint32_t ui32SysPllClock;
    uint16_t ui16M1SpeedLoopFreq;
    uint16_t ui16M2SpeedLoopFreq;
    uint16_t ui16M3SpeedLoopFreq;
    uint16_t ui16M4SpeedLoopFreq;
    uint16_t ui16M1SpeedLoopModulo;
    uint16_t ui16M1PwmFreq;
    uint16_t ui16M1PwmModulo;
    uint16_t ui16M1PwmDeadTime;
} clock_setup_t;

/******************************************************************************
 * Timing
 ******************************************************************************/
#define M1_PWM_FREQ (16000)         /* PWM frequency - 16 kHz */
#define M1_FOC_FREQ_VS_PWM_FREQ (1) /* FOC calculation is called every n-th PWM reload */
#define M1_SPEED_LOOP_FREQ (M1_SLOW_LOOP_FREQ) /* Speed loop frequency, runs in the slow loop */
/* FlexPWM dead time in ns, written to DTCNT0/DTCNT1 by InitPWM().
 * NOTE: the outputs run in independent mode (CTRL2[INDEP] = 1), and the
 * FlexPWM dead-time logic only acts on complementary pairs, so this value has
 * no effect on the pins. The dead time is inserted by the FD6287 gate driver
 * on the V3pro board, which receives one PWM signal per phase on HINx and
 * LINx# tied together. Keep the value only for a power stage that is driven in
 * complementary mode. */
#define M1_PWM_DEADTIME (500)

#define M1_FAST_LOOP_TS ((float_t)1.0 / (float_t)(M1_PWM_FREQ / M1_FOC_FREQ_VS_PWM_FREQ))
#define M1_SLOW_LOOP_TS ((float_t)1.0 / (float_t)(M1_SLOW_LOOP_FREQ))
#define M1_TIME_ONESEC_COUNT (M1_PWM_FREQ / M1_FOC_FREQ_VS_PWM_FREQ)

/* Fast loop frequency in Hz */
#define M1_FAST_LOOP_FREQ       (M1_PWM_FREQ / M1_FOC_FREQ_VS_PWM_FREQ)
/* Slow control loop frequency */
#define M1_SLOW_LOOP_FREQ       (1000U)

 /******************************************************************************
  * Output control
  ******************************************************************************/

/* Hardware over-current fault (CMP2 -> FlexPWM FAULT0).
 * Kept at 0: the DengFOC V3pro board provides no over-current comparator
 * signal, so the CMP2 path is disconnected from the PWM fault inputs.
 * Over-current protection is done in software instead, see
 * DENGFOC_SW_OC_ENABLE in dengfoc_motor_config.h.
 * Use 1U only on a power stage that provides a wired and validated
 * comparator over-current signal. */
#define M1_FAULT_ENABLE         (0U)
/* Over-current Fault detection number */
#define M1_FAULT_NUM            (0U)
/* Over-current CMP input channel */
#define CMP_INPUT_CHANNEL       (0U)
/* CMP DAC input channel */
#define CMP_DAC_CHANNEL         (7U)
/* CMP Overcurrent threshold */
#define CMP_THRESHOLD           (250U)

/* DC bus braking resistor control */
#define M1_BRAKE_SET()
#define M1_BRAKE_CLEAR()
#define M2_BRAKE_SET()
#define M2_BRAKE_CLEAR()

#define M3_BRAKE_SET()
#define M3_BRAKE_CLEAR()
#define M4_BRAKE_SET()
#define M4_BRAKE_CLEAR()
/* DC bus braking threshold hysteresis */
#define M1_U_DCB_HYSTERESIS             (0.05F)
#define M2_U_DCB_HYSTERESIS             (0.05F)

#define M3_U_DCB_HYSTERESIS             (0.05F)
#define M4_U_DCB_HYSTERESIS             (0.05F)
#define M1_U_DCB_UPPER_THRESHOLD        (frac16_t)((M1_U_DCB_TRIP) * (1.0F + (M1_U_DCB_HYSTERESIS)))
#define M1_U_DCB_LOWER_THRESHOLD        (frac16_t)((M1_U_DCB_TRIP) * (1.0F - (M1_U_DCB_HYSTERESIS)))

/******************************************************************************
 * ADC measurement definition
 ******************************************************************************/
/* LPADC sample time of the current-sense conversions.
 *
 * The default kLPADC_SampleTimeADCK3 selects 3.5 ADCK cycles, about 58 ns at
 * the 60 MHz ADC clock, for the INA240A2-driven current inputs. Verify settling
 * for the actual source impedance and voltage steps between channels; a small
 * motor current alone does not establish ADC accuracy. Refer to the MCX A3xx
 * ADC calculation tool (AN14679) when changing the analog front end.
 *
 * Optional DC-bus CMD5 inherits this setting, but its resistor divider needs
 * a separate settling check. In the four-motor current chain, increasing each
 * sample time delays the ADC1 watermark by four sampling-time increments and
 * reduces the time available before the next PWM reload. */
#ifndef M1_ADC_SAMPLE_TIME
#define M1_ADC_SAMPLE_TIME kLPADC_SampleTimeADCK3
#endif

/* ADC channel numbers of the phase-current inputs on the DengFOC adapter V1.1.
 *
 * The suffix of each macro name gives the converter: Mx_CUR_A_ADC1_... is the
 * ADC1 channel and Mx_CUR_B_ADC0_... is the ADC0 channel of motor x. The
 * CUR_A / CUR_B part of the name does not identify the logical phase.
 * MCDRV_CurrGet() uses OUT1 for logical phase A. With direct phase order,
 * OUT2 supplies phase B and phase C is reconstructed; with B/C swapped,
 * OUT2 supplies phase C and phase B is reconstructed. The physical routes are:
 *   - hardware M1/M2: OUT1 on ADC0, OUT2 on ADC1
 *   - hardware M3/M4: OUT1 on ADC1, OUT2 on ADC0
 * The optional DC-bus input (P1_11 / ADC1_A9) is configured in
 * dengfoc_motor_config.h, see DENGFOC_POWER_ADC_ENABLE.
 */
#if DENGFOC_BOARD_PAIR_USES_M1_M2
#define M1_CUR_A_ADC1_CHANNEL_NUMBER (12U) /* logical M1 -> hardware M1 OUT2: P1_14 / ADC1_A12 */
#define M1_CUR_B_ADC0_CHANNEL_NUMBER (22U) /* logical M1 -> hardware M1 OUT1: P1_6  / ADC0_A22 */
#define M2_CUR_A_ADC1_CHANNEL_NUMBER (8U)  /* logical M2 -> hardware M2 OUT2: P1_10 / ADC1_A8 */
#define M2_CUR_B_ADC0_CHANNEL_NUMBER (7U)  /* logical M2 -> hardware M2 OUT1: P2_7  / ADC0_A7 */
#if DENGFOC_BOARD_PAIR_IS_4M
#define M3_CUR_A_ADC1_CHANNEL_NUMBER (1U)  /* logical M3 -> hardware M3 OUT1: P2_5  / ADC1_A1 */
#define M3_CUR_B_ADC0_CHANNEL_NUMBER (19U) /* logical M3 -> hardware M3 OUT2: P1_3  / ADC0_A19 */
#define M4_CUR_A_ADC1_CHANNEL_NUMBER (21U) /* logical M4 -> hardware M4 OUT1: P3_30 / ADC1_A21 */
#define M4_CUR_B_ADC0_CHANNEL_NUMBER (1U)  /* logical M4 -> hardware M4 OUT2: P2_4  / ADC0_A1 */
#endif
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_M3_M4)
#define M1_CUR_A_ADC1_CHANNEL_NUMBER (1U)  /* logical M1 -> hardware M3 OUT1: P2_5  / ADC1_A1 */
#define M1_CUR_B_ADC0_CHANNEL_NUMBER (19U) /* logical M1 -> hardware M3 OUT2: P1_3  / ADC0_A19 */
#define M2_CUR_A_ADC1_CHANNEL_NUMBER (21U) /* logical M2 -> hardware M4 OUT1: P3_30 / ADC1_A21 */
#define M2_CUR_B_ADC0_CHANNEL_NUMBER (1U)  /* logical M2 -> hardware M4 OUT2: P2_4  / ADC0_A1 */
#else
#error "Unsupported DENGFOC_BOARD_MOTOR_PAIR ADC channel selection"
#endif

#if (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_SINGLE_M2)
#define CUR_A_CHANNEL_NUMBER M2_CUR_A_ADC1_CHANNEL_NUMBER
#define CUR_B_CHANNEL_NUMBER M2_CUR_B_ADC0_CHANNEL_NUMBER
#else
#define CUR_A_CHANNEL_NUMBER M1_CUR_A_ADC1_CHANNEL_NUMBER
#define CUR_B_CHANNEL_NUMBER M1_CUR_B_ADC0_CHANNEL_NUMBER
#endif
#define CUR_C_CHANNEL_NUMBER    (21U) /* Not directly sampled in this 2-shunt path */

/******************************************************************************
 * Define motor ADC control functions
 ******************************************************************************/
#define M1_MCDRV_CURR_3PH_VOLT_DCB_GET(par) MCDRV_CurrGet(par);
#define M1_MCDRV_CURR_3PH_CHAN_ASSIGN(par)
#define M1_MCDRV_CURR_3PH_CALIB_INIT(par) (MCDRV_Curr3Ph2ShCalibInit(par))
#define M1_MCDRV_CURR_3PH_CALIB(par) (MCDRV_Curr3Ph2ShCalib(par))
#define M1_MCDRV_CURR_3PH_CALIB_SET(par) (MCDRV_Curr3Ph2ShCalibSet(par))
#define M2_MCDRV_CURR_3PH_VOLT_DCB_GET(par) MCDRV_CurrGet(par);
#define M2_MCDRV_CURR_3PH_CHAN_ASSIGN(par)
#define M2_MCDRV_CURR_3PH_CALIB_INIT(par) (MCDRV_Curr3Ph2ShCalibInit(par))
#define M2_MCDRV_CURR_3PH_CALIB(par) (MCDRV_Curr3Ph2ShCalib(par))
#define M2_MCDRV_CURR_3PH_CALIB_SET(par) (MCDRV_Curr3Ph2ShCalibSet(par))
#define M3_MCDRV_CURR_3PH_VOLT_DCB_GET(par) MCDRV_CurrGet(par);
#define M3_MCDRV_CURR_3PH_CHAN_ASSIGN(par)
#define M3_MCDRV_CURR_3PH_CALIB_INIT(par) (MCDRV_Curr3Ph2ShCalibInit(par))
#define M3_MCDRV_CURR_3PH_CALIB(par) (MCDRV_Curr3Ph2ShCalib(par))
#define M3_MCDRV_CURR_3PH_CALIB_SET(par) (MCDRV_Curr3Ph2ShCalibSet(par))
#define M4_MCDRV_CURR_3PH_VOLT_DCB_GET(par) MCDRV_CurrGet(par);
#define M4_MCDRV_CURR_3PH_CHAN_ASSIGN(par)
#define M4_MCDRV_CURR_3PH_CALIB_INIT(par) (MCDRV_Curr3Ph2ShCalibInit(par))
#define M4_MCDRV_CURR_3PH_CALIB(par) (MCDRV_Curr3Ph2ShCalib(par))
#define M4_MCDRV_CURR_3PH_CALIB_SET(par) (MCDRV_Curr3Ph2ShCalibSet(par))

/******************************************************************************
 * Define 3-ph PWM control functions for motor 1
 ******************************************************************************/
#define M1_MCDRV_PWM_PERIPH_INIT() (M1_InitPWM())
#define M1_MCDRV_PWM3PH_SET(par) (MCDRV_eFlexPwm3PhSet(par))
#define M1_MCDRV_PWM3PH_EN(par) (MCDRV_eFlexPwm3PhOutEn(par))
#define M1_MCDRV_PWM3PH_DIS(par) (MCDRV_eFlexPwm3PhOutDis(par))
/* Hardware PWM fault feedback is not used (M1_FAULT_ENABLE = 0), so the
 * FLT_GET macros of all four motors return FALSE. FAULT_I_DCBUS_OVER is set
 * by the software over-current check in main.c (DENGFOC_SW_OC_ENABLE). */
#define M1_MCDRV_PWM3PH_FLT_GET(par) (FALSE)
#define M2_MCDRV_PWM_PERIPH_INIT() (M1_InitPWM())
#define M2_MCDRV_PWM3PH_SET(par) (MCDRV_eFlexPwm3PhSet(par))
#define M2_MCDRV_PWM3PH_EN(par) (MCDRV_eFlexPwm3PhOutEn(par))
#define M2_MCDRV_PWM3PH_DIS(par) (MCDRV_eFlexPwm3PhOutDis(par))
#define M2_MCDRV_PWM3PH_FLT_GET(par) (FALSE)
#define M3_MCDRV_PWM_PERIPH_INIT() (M1_InitPWM())
#define M3_MCDRV_PWM3PH_SET(par) (MCDRV_eFlexPwm3PhSet(par))
#define M3_MCDRV_PWM3PH_EN(par) (MCDRV_eFlexPwm3PhOutEn(par))
#define M3_MCDRV_PWM3PH_DIS(par) (MCDRV_eFlexPwm3PhOutDis(par))
#define M3_MCDRV_PWM3PH_FLT_GET(par) (FALSE)
#define M4_MCDRV_PWM_PERIPH_INIT() (M1_InitPWM())
#define M4_MCDRV_PWM3PH_SET(par) (MCDRV_eFlexPwm3PhSet(par))
#define M4_MCDRV_PWM3PH_EN(par) (MCDRV_eFlexPwm3PhOutEn(par))
#define M4_MCDRV_PWM3PH_DIS(par) (MCDRV_eFlexPwm3PhOutDis(par))
#define M4_MCDRV_PWM3PH_FLT_GET(par) (FALSE)

/* Sensorless control - no encoder is used.
 * The following definitions satisfy the encoder references in the
 * mX_sm_snsless_enc.c state machines. */
#define M1_POSPE_ENC_PULSES     (1000)
#define M1_POSPE_ENC_DIRECTION  (0)
#define M2_POSPE_ENC_PULSES     (1000)
#define M2_POSPE_ENC_DIRECTION  (0)
/* Encoder driver macros are no-ops; g_sMxEnc is never connected to a peripheral. */
#define M1_MCDRV_ENC_GET(par)            ((void)(par))
#define M1_MCDRV_ENC_SET_DIRECTION(par)  ((void)(par))
#define M1_MCDRV_ENC_SET_PULSES(par)     ((void)(par))
#define M1_MCDRV_ENC_CLEAR(par)          ((void)(par))
extern mcdrv_eqd_enc_t g_sM1Enc;
#define M2_MCDRV_ENC_GET(par)            ((void)(par))
#define M2_MCDRV_ENC_SET_DIRECTION(par)  ((void)(par))
#define M2_MCDRV_ENC_SET_PULSES(par)     ((void)(par))
#define M2_MCDRV_ENC_CLEAR(par)          ((void)(par))
extern mcdrv_eqd_enc_t g_sM2Enc;
#define M3_POSPE_ENC_PULSES     (1000)
#define M3_POSPE_ENC_DIRECTION  (0)
#define M4_POSPE_ENC_PULSES     (1000)
#define M4_POSPE_ENC_DIRECTION  (0)
#define M3_MCDRV_ENC_GET(par)            ((void)(par))
#define M3_MCDRV_ENC_SET_DIRECTION(par)  ((void)(par))
#define M3_MCDRV_ENC_SET_PULSES(par)     ((void)(par))
#define M3_MCDRV_ENC_CLEAR(par)          ((void)(par))
extern mcdrv_eqd_enc_t g_sM3Enc;
#define M4_MCDRV_ENC_GET(par)            ((void)(par))
#define M4_MCDRV_ENC_SET_DIRECTION(par)  ((void)(par))
#define M4_MCDRV_ENC_SET_PULSES(par)     ((void)(par))
#define M4_MCDRV_ENC_CLEAR(par)          ((void)(par))
extern mcdrv_eqd_enc_t g_sM4Enc;

#define PI (3.14159265358979323846)

/******************************************************************************
 * Global variable definitions
 ******************************************************************************/
extern mcdrv_pwm3ph_pwma_t g_sM1Pwm3ph;
extern mcdrv_pwm3ph_pwma_t g_sM2Pwm3ph;
extern mcdrv_pwm3ph_pwma_t g_sM3Pwm3ph;
extern mcdrv_pwm3ph_pwma_t g_sM4Pwm3ph;
#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
extern mcdrv_pwm3ph_pwma_t g_sM1Pwm3phMirror;
extern mcdrv_pwm3ph_pwma_t g_sM2Pwm3phMirror;
#endif
extern mcdrv_adc_t g_sM1Curr3phDcBus;
extern mcdrv_adc_t g_sM2Curr3phDcBus;
extern mcdrv_adc_t g_sM3Curr3phDcBus;
extern mcdrv_adc_t g_sM4Curr3phDcBus;
extern clock_setup_t g_sClockSetup;

/*******************************************************************************
 * API
 ******************************************************************************/

void MCDRV_Init_M1(void);
void MCDRV_Calib_ADC(void);

#if defined(__cplusplus)
}
#endif /* __cplusplus */

#endif /* _MC_PERIPH_INIT_H_  */
