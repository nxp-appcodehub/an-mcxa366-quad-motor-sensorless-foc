/*
* Copyright 2016, Freescale Semiconductor, Inc.
* Copyright 2016-2021, 2024-2025 NXP
*
* NXP Proprietary. This software is owned or controlled by NXP and may
* only be used strictly in accordance with the applicable license terms. 
* By expressly accepting such terms or by downloading, installing,
* activating and/or otherwise using the software, you are agreeing that
* you have read, and that you agree to comply with and are bound by,
* such license terms.  If you do not agree to be bound by the applicable
* license terms, then you may not retain, install, activate or otherwise
* use the software.
 */

#include "freemaster.h"
#include "dengfoc_motor_config.h"
#include "freemaster_tsa.h"
#include "mc_periph_init.h"
#include "dengfoc_hmi.h"

#define DENGFOC_HAS_M3_PWM_DIAG \
    ((DENGFOC_MOTOR_MODE_HAS_M3) && (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
#define DENGFOC_HAS_M4_PWM_DIAG \
    ((DENGFOC_MOTOR_MODE_HAS_M4) && (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))

#ifdef PMSM_SNSLESS_ENC
#include "m1_sm_snsless_enc.h"
#if DENGFOC_MOTOR_MODE_HAS_M2
#include "m2_sm_snsless_enc.h"
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
#include "m3_sm_snsless_enc.h"
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
#include "m4_sm_snsless_enc.h"
#endif
#else
#ifdef PMSM_SNSLESS
#include "m1_sm_snsless.h"
#endif
#endif

#if ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) || \
     (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
extern volatile int16_t  g_i16SyncCnt0Master;
extern volatile int16_t  g_i16SyncCnt1Slave;
extern volatile int16_t  g_i16SyncCntDiff;
extern volatile uint16_t g_u16SyncMaxAbsCntDiff;
#endif
extern volatile uint16_t g_u16PwmDiagOuten;

extern volatile uint16_t g_u16PwmDiagMctrl;
extern volatile uint16_t g_u16PwmDiagSm0Ctrl2;
extern volatile uint16_t g_u16PwmDiagSm1Ctrl2;
extern volatile uint16_t g_u16PwmDiagSm2Ctrl2;
extern volatile int16_t g_i16PwmDiagSm0Val2;
extern volatile int16_t g_i16PwmDiagSm0Val3;
extern volatile int16_t g_i16PwmDiagSm0Val4;
extern volatile int16_t g_i16PwmDiagSm0Val5;
extern volatile int16_t g_i16PwmDiagSm1Val2;
extern volatile int16_t g_i16PwmDiagSm1Val3;
extern volatile int16_t g_i16PwmDiagSm1Val4;
extern volatile int16_t g_i16PwmDiagSm1Val5;
extern volatile int16_t g_i16PwmDiagSm2Val2;
extern volatile int16_t g_i16PwmDiagSm2Val3;
extern volatile int16_t g_i16PwmDiagSm2Val4;
extern volatile int16_t g_i16PwmDiagSm2Val5;
extern volatile uint32_t g_u32PwmDiagM2PsUabcAddr;
extern volatile uint32_t g_u32PwmDiagM2DutyAddr;
extern volatile uint16_t g_u16PwmDiagM2OutputSide;
extern volatile uint16_t g_u16PwmDiagM2SubNums;
extern volatile int16_t g_i16PwmDiagM2PtrDutyA;
extern volatile int16_t g_i16PwmDiagM2PtrDutyB;
extern volatile int16_t g_i16PwmDiagM2PtrDutyC;
extern volatile uint32_t g_u32PwmDiagM2SetCalls;
extern volatile int16_t g_i16PwmDiagM2SetDutyA;
extern volatile int16_t g_i16PwmDiagM2SetDutyB;
extern volatile int16_t g_i16PwmDiagM2SetDutyC;
extern volatile int16_t g_i16PwmDiagM2CalcVal4A;
extern volatile int16_t g_i16PwmDiagM2CalcVal5A;
extern volatile int16_t g_i16PwmDiagM2CalcVal4B;
extern volatile int16_t g_i16PwmDiagM2CalcVal5B;
extern volatile int16_t g_i16PwmDiagM2CalcVal4C;
extern volatile int16_t g_i16PwmDiagM2CalcVal5C;
extern volatile int16_t g_i16PwmDiagM2RbVal4A;
extern volatile int16_t g_i16PwmDiagM2RbVal5A;
extern volatile int16_t g_i16PwmDiagM2RbVal4B;
extern volatile int16_t g_i16PwmDiagM2RbVal5B;
extern volatile int16_t g_i16PwmDiagM2RbVal4C;
extern volatile int16_t g_i16PwmDiagM2RbVal5C;
#if DENGFOC_HAS_M3_PWM_DIAG
extern volatile uint32_t g_u32PwmDiagM3PsUabcAddr;
extern volatile uint32_t g_u32PwmDiagM3DutyAddr;
extern volatile uint16_t g_u16PwmDiagM3OutputSide;
extern volatile uint16_t g_u16PwmDiagM3SubNums;
extern volatile int16_t g_i16PwmDiagM3PtrDutyA;
extern volatile int16_t g_i16PwmDiagM3PtrDutyB;
extern volatile int16_t g_i16PwmDiagM3PtrDutyC;
extern volatile uint32_t g_u32PwmDiagM3SetCalls;
extern volatile int16_t g_i16PwmDiagM3SetDutyA;
extern volatile int16_t g_i16PwmDiagM3SetDutyB;
extern volatile int16_t g_i16PwmDiagM3SetDutyC;
extern volatile int16_t g_i16PwmDiagM3CalcVal4A;
extern volatile int16_t g_i16PwmDiagM3CalcVal5A;
extern volatile int16_t g_i16PwmDiagM3CalcVal4B;
extern volatile int16_t g_i16PwmDiagM3CalcVal5B;
extern volatile int16_t g_i16PwmDiagM3CalcVal4C;
extern volatile int16_t g_i16PwmDiagM3CalcVal5C;
extern volatile int16_t g_i16PwmDiagM3RbVal4A;
extern volatile int16_t g_i16PwmDiagM3RbVal5A;
extern volatile int16_t g_i16PwmDiagM3RbVal4B;
extern volatile int16_t g_i16PwmDiagM3RbVal5B;
extern volatile int16_t g_i16PwmDiagM3RbVal4C;
extern volatile int16_t g_i16PwmDiagM3RbVal5C;
#endif
#if DENGFOC_HAS_M4_PWM_DIAG
extern volatile uint32_t g_u32PwmDiagM4PsUabcAddr;
extern volatile uint32_t g_u32PwmDiagM4DutyAddr;
extern volatile uint16_t g_u16PwmDiagM4OutputSide;
extern volatile uint16_t g_u16PwmDiagM4SubNums;
extern volatile int16_t g_i16PwmDiagM4PtrDutyA;
extern volatile int16_t g_i16PwmDiagM4PtrDutyB;
extern volatile int16_t g_i16PwmDiagM4PtrDutyC;
extern volatile uint32_t g_u32PwmDiagM4SetCalls;
extern volatile int16_t g_i16PwmDiagM4SetDutyA;
extern volatile int16_t g_i16PwmDiagM4SetDutyB;
extern volatile int16_t g_i16PwmDiagM4SetDutyC;
extern volatile int16_t g_i16PwmDiagM4CalcVal4A;
extern volatile int16_t g_i16PwmDiagM4CalcVal5A;
extern volatile int16_t g_i16PwmDiagM4CalcVal4B;
extern volatile int16_t g_i16PwmDiagM4CalcVal5B;
extern volatile int16_t g_i16PwmDiagM4CalcVal4C;
extern volatile int16_t g_i16PwmDiagM4CalcVal5C;
extern volatile int16_t g_i16PwmDiagM4RbVal4A;
extern volatile int16_t g_i16PwmDiagM4RbVal5A;
extern volatile int16_t g_i16PwmDiagM4RbVal4B;
extern volatile int16_t g_i16PwmDiagM4RbVal5B;
extern volatile int16_t g_i16PwmDiagM4RbVal4C;
extern volatile int16_t g_i16PwmDiagM4RbVal5C;
#endif
#if (DENGFOC_SW_OC_ENABLE != 0U)
extern volatile uint32_t g_u32SwOcTripCount;
extern volatile uint16_t g_u16SwOcTripMotor;
extern volatile float    g_fltSwOcTripCurrent;
extern volatile uint16_t g_u16SwOcHoldMs;
#endif

#ifdef MID_EN
#include "mid_sm_states.h"
#endif

#if ENABLE_FLASH_PARAM_UPDATE
#if MCDRV_FLASH_LPC55S36
#include "mcdrv_flash_lpc55s36.h"
#endif
#endif

/*******************************************************************************
 * Definitions
 ******************************************************************************/

/*******************************************************************************
 * Prototypes
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/
/* global control variables */

#ifdef MC_EXAMPLE
/* global used misc variables */
extern uint32_t g_ui32NumberOfCycles;
extern uint32_t g_ui32MaxNumberOfCycles;

/* Whole-ADC1-ISR execution time and its latched maximum (four per-motor state
 * machines plus the shared overhead), and the ISR execution counter. Every
 * variable read by FreeMASTER must be registered in a TSA table, otherwise
 * FMSTR_USE_TSA_SAFETY rejects the access (error 0x80000089). */
extern volatile uint32_t g_ui32IsrNumberOfCycles;
extern volatile uint32_t g_ui32IsrMaxNumberOfCycles;

/* Copies of SYSCON->NVM_CTRL and SYSCON->LPCAC_CTRL taken in MCDRV_Init_M1().
 * The application does not change these registers, so the Before and After
 * copies are identical; they make the flash/cache configuration readable from
 * FreeMASTER. */
extern volatile uint32_t g_ui32DbgNvmCtrlBefore;
extern volatile uint32_t g_ui32DbgNvmCtrlAfter;
extern volatile uint32_t g_ui32DbgLpcacCtrlBefore;
extern volatile uint32_t g_ui32DbgLpcacCtrlAfter;
extern volatile uint32_t g_ui32Adc1IsrCnt;

/* Slow-loop (1 ms CTIMER0) CPU load: whole-slow-ISR timing, its execution
 * counter, and the four per-motor slow state machine timings. */
extern volatile uint32_t g_ui32SlowIsrNumberOfCycles;
extern volatile uint32_t g_ui32SlowIsrMaxNumberOfCycles;
extern volatile uint32_t g_ui32Ctimer0IsrCnt;
extern volatile uint32_t g_ui32M1SlowNumberOfCycles;
extern volatile uint32_t g_ui32M1SlowMaxNumberOfCycles;
extern volatile uint32_t g_ui32M2SlowNumberOfCycles;
extern volatile uint32_t g_ui32M2SlowMaxNumberOfCycles;
extern volatile uint32_t g_ui32M3SlowNumberOfCycles;
extern volatile uint32_t g_ui32M3SlowMaxNumberOfCycles;
extern volatile uint32_t g_ui32M4SlowNumberOfCycles;
extern volatile uint32_t g_ui32M4SlowMaxNumberOfCycles;

/* ADC result-fetch timing per motor, defined in mcdrv_adc_mcxa20.c. It
 * separates the time spent reading the pop-on-read RESFIFO registers from the
 * FOC math. */
extern volatile uint32_t g_ui32M1AdcFetchCycles;
extern volatile uint32_t g_ui32M1AdcFetchMaxCycles;
extern volatile uint32_t g_ui32M2AdcFetchCycles;
extern volatile uint32_t g_ui32M2AdcFetchMaxCycles;
extern volatile uint32_t g_ui32M3AdcFetchCycles;
extern volatile uint32_t g_ui32M3AdcFetchMaxCycles;
extern volatile uint32_t g_ui32M4AdcFetchCycles;
extern volatile uint32_t g_ui32M4AdcFetchMaxCycles;

/* Application and board ID  */
extern app_ver_t g_sAppIdFM;

extern ctrl_m1_mid_t g_sSpinMidSwitch;
extern bool_t bDemoModeSpeed;

#ifdef PMSM_SNSLESS_ENC
extern bool_t bDemoModePosition;
#endif

/* Extern variables for additional motor application instances */
#if DENGFOC_MOTOR_MODE_HAS_M2
extern bool_t bM2DemoModeSpeed;
extern uint32_t g_ui32M2NumberOfCycles;
extern uint32_t g_ui32M2MaxNumberOfCycles;
  #ifdef PMSM_SNSLESS_ENC
  extern bool_t bM2DemoModePosition;
  #endif
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
extern bool_t bM3DemoModeSpeed;
extern uint32_t g_ui32M3NumberOfCycles;
extern uint32_t g_ui32M3MaxNumberOfCycles;
  #ifdef PMSM_SNSLESS_ENC
  extern bool_t bM3DemoModePosition;
  #endif
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
extern bool_t bM4DemoModeSpeed;
extern uint32_t g_ui32M4NumberOfCycles;
extern uint32_t g_ui32M4MaxNumberOfCycles;
  #ifdef PMSM_SNSLESS_ENC
  extern bool_t bM4DemoModePosition;
  #endif
#endif

#ifdef MID_EN
/* MID 2.0 control commands */
extern mid_app_cmd_t g_eMidCmd;
#endif

#endif


/*******************************************************************************
 * Code
 ******************************************************************************/

#ifdef PMSM_SNSLESS
/*!
 * @brief g_sM1Drive table structure
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsM1Drive_table)

/* gsM1Drive structure definition */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultIdEnable, FMSTR_TSA_UINT16)       /* M1 Fault Enable */
FMSTR_TSA_RW_VAR(g_sM1Drive.bFaultClearMan, FMSTR_TSA_UINT16)       /* M1 Fault Clear */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultIdCaptured, FMSTR_TSA_UINT16)     /* M1 Captured Fault */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultIdPending, FMSTR_TSA_UINT16)      /* M1 Pending Fault */
FMSTR_TSA_RW_VAR(g_sM1Drive.eControl, FMSTR_TSA_UINT16)             /* M1 MCAT Control */
FMSTR_TSA_RW_VAR(g_sM1Drive.ui16SlowCtrlLoopFreq, FMSTR_TSA_UINT16) /* M1 Slow Control Loop Frequency */
FMSTR_TSA_RW_VAR(g_sM1Drive.ui16FastCtrlLoopFreq, FMSTR_TSA_UINT16) /* M1 Fast Control Loop Frequency */

/* gsM1Drive.sOpenloop structure definition */
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.fltFreqReq, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.sUDQReq.fltQ, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.sUDQReq.fltD, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.sIDQReq.fltQ, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.sIDQReq.fltD, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.bCurrentControl, FMSTR_TSA_UINT16)
FMSTR_TSA_RW_VAR(g_sM1Drive.sOpenloop.f16Theta, FMSTR_TSA_FRAC16)


/* gsM1Drive.sSpeed structure definition */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.fltSpeedFilt, FMSTR_TSA_FLOAT) /* M1 Speed filtered */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.fltSpeed, FMSTR_TSA_FLOAT)     /* M1 Speed Estimated */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.fltSpeedRamp, FMSTR_TSA_FLOAT) /* M1 Speed Ramp */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.fltSpeedCmd, FMSTR_TSA_FLOAT)  /* M1 Speed Required */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.fltSpeedCmdFilt, FMSTR_TSA_FLOAT)  /* M1 Speed Required Filtered (from zero cancellation) */
FMSTR_TSA_RW_VAR(g_u16M1SpeedFeedbackRejects, FMSTR_TSA_UINT16)     /* M1 Speed Feedback Spike Rejects */
FMSTR_TSA_RW_VAR(g_fltM1SpeedFeedbackRejected, FMSTR_TSA_FLOAT)    /* M1 Speed Feedback Rejected Raw */

/* sSpeed.sSpeedFilter.sSpeedFilter definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M1 Speed Filter A1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M1 Speed Filter B0 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M1 Speed Filter B1 */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M1 Speed Ramp Down */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M1 Speed Ramp Up */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)    /* M1 Speed Loop Ki Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)    /* M1 Speed Loop Kp Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT) /* M1 Speed Loop Limit High */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT) /* M1 Speed Loop Limit Low */

/* ZC filter switch, g_sM1Drive.sSpeed.sSpeedCmdZCFilter */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.bSpeedZCOn, FMSTR_TSA_UINT16)                                /* M1 Speed ZC Filter Switch */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)          /* M1 Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)          /* M1 Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)          /* M1 Speed ZC Filter B1 */

/* sSpeed.sAlignment definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sAlignment.ui16Time, FMSTR_TSA_UINT16) /* M1 Alignment Duration */
FMSTR_TSA_RW_VAR(g_sM1Drive.sAlignment.fltUdReq, FMSTR_TSA_FLOAT)  /* M1 Alignment Voltage */

/* gsM1Drive.sFocPMSM structure definition */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.fltDutyCycleLimit, FMSTR_TSA_FLOAT) /* M1 Current Loop Limit */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.fltUDcBus, FMSTR_TSA_FLOAT)         /* M1 DCB Voltage */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.fltUDcBusFilt, FMSTR_TSA_FLOAT)     /* M1 DCB Voltage Filtered */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.f16PosElExt, FMSTR_TSA_UINT16)      /* M1 Position External */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.f16PosEl, FMSTR_TSA_UINT16)         /* M1 Position Electrical */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.f16PosElEst, FMSTR_TSA_UINT16)      /* M1 Position Estimated */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.ui16SectorSVM, FMSTR_TSA_UINT16)    /* M1 SVM Sector */

/* sFocPMSM.sIAlBe definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIAlBe.fltAlpha, FMSTR_TSA_FLOAT) /* M1 I alpha */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIAlBe.fltBeta, FMSTR_TSA_FLOAT)  /* M1 I beta */

/* sFocPMSM.sIDQ definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIDQ.fltD, FMSTR_TSA_FLOAT) /* M1 Id */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIDQ.fltQ, FMSTR_TSA_FLOAT) /* M1 Iq */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIDQReq.fltD, FMSTR_TSA_FLOAT) /* M1 Id req */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIDQReq.fltQ, FMSTR_TSA_FLOAT) /* M1 Iq req */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sUDQReq.fltD, FMSTR_TSA_FLOAT) /* M1 Ud req */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sUDQReq.fltQ, FMSTR_TSA_FLOAT) /* M1 Uq req */

/* sFocPMSM.sIdPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIdPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M1 Id Ki Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIdPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M1 Id Kp Gain */

/* sFocPMSM.sBemfObsrv definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sBemfObsrv.fltEGain, FMSTR_TSA_FLOAT)       /* M1 Obsrv E gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sBemfObsrv.fltIGain, FMSTR_TSA_FLOAT)       /* M1 Obsrv I gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain, FMSTR_TSA_FLOAT) /* M1 Obsrv Ki gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain, FMSTR_TSA_FLOAT) /* M1 Obsrv Kp gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sBemfObsrv.fltUGain, FMSTR_TSA_FLOAT)       /* M1 Obsrv U gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sBemfObsrv.fltWIGain, FMSTR_TSA_FLOAT)      /* M1 Obsrv WI gain */

/* sFocPMSM.sTo definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sTo.fltIGain, FMSTR_TSA_FLOAT)  /* M1 Obsrv To Ki gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sTo.fltPGain, FMSTR_TSA_FLOAT)  /* M1 Obsrv To Kp gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sTo.fltThGain, FMSTR_TSA_FLOAT) /* M1 Obsrv To Theta gain */

/* sFocPMSM.sIqPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIqPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M1 Iq Ki Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIqPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M1 Iq Kp Gain */

/* g_sM1Drive.sFocPMSM.sIqReqZCFilter.sFltCoef */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)           /* M1 Iq ZC B0 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)           /* M1 Iq ZC B1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)           /* M1 Iq ZC A1 */

/* sFocPMSM.sIABC definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIABC.fltA, FMSTR_TSA_FLOAT) /* M1 Phase Current A */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIABC.fltB, FMSTR_TSA_FLOAT) /* M1 Phase Current B */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sIABC.fltC, FMSTR_TSA_FLOAT) /* M1 Phase Current C */

/* sFocPMSM.fltSpeedElEst definition */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.fltSpeedElEst, FMSTR_TSA_FLOAT) /* M1 Speed Estimated */

/* g_sM1Drive.sFocPMSM.sUDcBusFilter.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M1 DcBus IIR B0 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M1 DcBus IIR B1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M1 DcBus IIR A1 */

/* g_sM1Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M1 Obsrv To IIR B0 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M1 Obsrv To IIR B1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M1 Obsrv To IIR A1 */

/* g_sM1Drive.sFocPMSM.sDutyABC */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sDutyABC.f16A, FMSTR_TSA_FRAC16)         /* M1 Duty Cycle A */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sDutyABC.f16B, FMSTR_TSA_FRAC16)         /* M1 Duty Cycle B */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFocPMSM.sDutyABC.f16C, FMSTR_TSA_FRAC16)         /* M1 Duty Cycle C */

/* sFaultThresholds definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltUqBemf, FMSTR_TSA_FLOAT)      /* M1 Fault Threshold BemfBlocked */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltUDcBusOver, FMSTR_TSA_FLOAT)  /* M1 Fault Threshold DcBusOver */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltUDcBusTrip, FMSTR_TSA_FLOAT)  /* M1 Fault Threshold DcBusTrip */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltUDcBusUnder, FMSTR_TSA_FLOAT) /* M1 Fault Threshold DcBusUnder */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltSpeedMin, FMSTR_TSA_FLOAT)    /* M1 Fault Threshold SpeedMin */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltSpeedNom, FMSTR_TSA_FLOAT)    /* M1 Fault Threshold SpeedNom */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.fltSpeedOver, FMSTR_TSA_FLOAT)   /* M1 Fault Threshold SpeedOver */
FMSTR_TSA_RW_VAR(g_sM1Drive.sFaultThresholds.ui16BlockedPerNum, FMSTR_TSA_UINT16)   /* M1 Fault Threshold Blocked rotor period */

/* sStartUp definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.f16CoeffMerging, FMSTR_TSA_FRAC16)     /* M1 Merging Coefficient */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.f16RatioMerging, FMSTR_TSA_FRAC16)     /* M1 Merging Ratio */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M1 Merging Speed Catch Up */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.f16PosGen, FMSTR_TSA_FRAC16)           /* M1 Position Open Loop */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M1 Speed Merging Catch Up  */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.fltSpeedRampOpenLoop, FMSTR_TSA_FLOAT) /* M1 Speed Ramp Open Loop  */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.fltCurrentStartup, FMSTR_TSA_FLOAT)    /* M1 Startup Current  */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.sSpeedIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M1 StartUp Integ Ki */

/* sStartUp.sSpeedRampOpenLoopParams definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampDown, FMSTR_TSA_FLOAT) /* M1 Startup Ramp Dec */
FMSTR_TSA_RW_VAR(g_sM1Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M1 Startup Ramp Inc */

/* sScalarCtrl definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.f16PosElScalar, FMSTR_TSA_FRAC16) /* M1 Position Electrical Scalar */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.fltFreqRamp, FMSTR_TSA_FLOAT)     /* M1 Scalar Frequency Ramp */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.fltFreqCmd, FMSTR_TSA_FLOAT)      /* M1 Scalar speed */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.fltVHzGain, FMSTR_TSA_FLOAT)      /* M1 VHz Factor Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.fltUqMin, FMSTR_TSA_FLOAT)        /* M1 VHz Factor Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.sUDQReq.fltQ, FMSTR_TSA_FLOAT)    /* M1 VHz Factor Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.fltFreqMax, FMSTR_TSA_FLOAT)      /* M1 FMSTR_M1_frequencyScale */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.sFreqIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M1 Scalar Integ Ki */

/* sScalarCtrl.sFreqRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.sFreqRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M1 Scalar Ramp Down */
FMSTR_TSA_RW_VAR(g_sM1Drive.sScalarCtrl.sFreqRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M1 Scalar Ramp Up */

/* sMCATctrl definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sMCATctrl.ui16PospeSensor, FMSTR_TSA_UINT16) /* M1 MCAT POSPE Sensor */

/* sMCATctrl.sIDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sMCATctrl.sIDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M1 MCAT Id Required */
FMSTR_TSA_RW_VAR(g_sM1Drive.sMCATctrl.sIDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M1 MCAT Iq Required */

/* sMCATctrl.sUDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM1Drive.sMCATctrl.sUDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M1 MCAT Ud Required */
FMSTR_TSA_RW_VAR(g_sM1Drive.sMCATctrl.sUDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M1 MCAT Uq Required */

#ifdef PMSM_SNSLESS_ENC
/* gsM1Drive.sPosition structure definition */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.a32Position, FMSTR_TSA_FRAC32)      /* M1 Position Actual */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.a32PositionError, FMSTR_TSA_FRAC32) /* M1 Position Error */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.a32PositionCmd, FMSTR_TSA_FRAC32)   /* M1 Position Required */

FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.bFeedFrwdOn, FMSTR_TSA_UINT16)                            /* M1 Servo Control - Feed Forward Switch */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.fltFeedFrwdK1, FMSTR_TSA_FLOAT)                           /* M1 Servo Control - Feed Forward K1 Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.fltFeedFrwdK2, FMSTR_TSA_FLOAT)                           /* M1 Servo Control - Feed Forward K2 Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)                 /* M1 Servo Control - Speed PI controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)                 /* M1 Servo Control - Speed PI controller Ki Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT)              /* M1 Servo Control - Speed PI controller High Limit */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT)              /* M1 Servo Control - Speed PI controller Low Limit */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)       /* M1 Servo Control - Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)       /* M1 Servo Control - Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)       /* M1 Servo Control - Speed ZC Filter B1 */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sPositionPiParams.fltPGain, FMSTR_TSA_FLOAT)              /* M1 Servo Control - Position P controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sPositionPiParams.fltUpperLim, FMSTR_TSA_FLOAT)           /* M1 Servo Control - Position P controller High Limit */
FMSTR_TSA_RW_VAR(g_sM1Drive.sPosition.sPositionPiParams.fltLowerLim, FMSTR_TSA_FLOAT)           /* M1 Servo Control - Position P controller Low Limit */

FMSTR_TSA_RW_VAR(g_sM1Drive.fltSpeedEnc, FMSTR_TSA_FLOAT)               /* M1 Speed from encoder */
FMSTR_TSA_RW_VAR(g_sM1Drive.ui32CpuFrequency, FMSTR_TSA_UINT32)         /* M1 CPU Frequency */
#endif

/* M1 raw ADC samples, for direct observation in FreeMASTER */
FMSTR_TSA_RO_VAR(g_sM1Curr3phDcBus.ui16AdcCurrA, FMSTR_TSA_UINT16)     /* M1 ADC Raw CurrA slot */
FMSTR_TSA_RO_VAR(g_sM1Curr3phDcBus.ui16AdcCurrB, FMSTR_TSA_UINT16)     /* M1 ADC Raw CurrB slot */
FMSTR_TSA_RO_VAR(g_sM1Curr3phDcBus.ui16AdcDCBVolt, FMSTR_TSA_UINT16)   /* M1 ADC Raw DCBus Volt    */

FMSTR_TSA_TABLE_END()

#endif /* PMSM_SNSLESS */

#if DENGFOC_MOTOR_MODE_HAS_M2
/*!
 * @brief g_sM2Drive table structure
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsM2Drive_table)

/* gsM2Drive structure definition */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultIdEnable, FMSTR_TSA_UINT16)       /* M2 Fault Enable */
FMSTR_TSA_RW_VAR(g_sM2Drive.bFaultClearMan, FMSTR_TSA_UINT16)       /* M2 Fault Clear */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultIdCaptured, FMSTR_TSA_UINT16)     /* M2 Captured Fault */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultIdPending, FMSTR_TSA_UINT16)      /* M2 Pending Fault */
FMSTR_TSA_RW_VAR(g_sM2Drive.eControl, FMSTR_TSA_UINT16)             /* M2 MCAT Control */
FMSTR_TSA_RW_VAR(g_sM2Drive.ui16SlowCtrlLoopFreq, FMSTR_TSA_UINT16) /* M2 Slow Control Loop Frequency */
FMSTR_TSA_RW_VAR(g_sM2Drive.ui16FastCtrlLoopFreq, FMSTR_TSA_UINT16) /* M2 Fast Control Loop Frequency */

/* gsM2Drive.sSpeed structure definition */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.fltSpeedFilt, FMSTR_TSA_FLOAT) /* M2 Speed filtered */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.fltSpeed, FMSTR_TSA_FLOAT)     /* M2 Speed Estimated */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.fltSpeedRamp, FMSTR_TSA_FLOAT) /* M2 Speed Ramp */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.fltSpeedCmd, FMSTR_TSA_FLOAT)  /* M2 Speed Required */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.fltSpeedCmdFilt, FMSTR_TSA_FLOAT)  /* M2 Speed Required Filtered (from zero cancellation) */
FMSTR_TSA_RW_VAR(g_u16M2SpeedFeedbackRejects, FMSTR_TSA_UINT16)     /* M2 Speed Feedback Spike Rejects */
FMSTR_TSA_RW_VAR(g_fltM2SpeedFeedbackRejected, FMSTR_TSA_FLOAT)    /* M2 Speed Feedback Rejected Raw */

/* sSpeed.sSpeedFilter.sSpeedFilter definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M2 Speed Filter A1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M2 Speed Filter B0 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M2 Speed Filter B1 */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M2 Speed Ramp Down */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M2 Speed Ramp Up */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)    /* M2 Speed Loop Ki Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)    /* M2 Speed Loop Kp Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT) /* M2 Speed Loop Limit High */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT) /* M2 Speed Loop Limit Low */

/* ZC filter switch, g_sM2Drive.sSpeed.sSpeedCmdZCFilter */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.bSpeedZCOn, FMSTR_TSA_UINT16)                                /* M2 Speed ZC Filter Switch */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)          /* M2 Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)          /* M2 Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)          /* M2 Speed ZC Filter B1 */

/* sSpeed.sAlignment definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sAlignment.ui16Time, FMSTR_TSA_UINT16) /* M2 Alignment Duration */
FMSTR_TSA_RW_VAR(g_sM2Drive.sAlignment.fltUdReq, FMSTR_TSA_FLOAT)  /* M2 Alignment Voltage */

/* gsM1Drive.sFocPMSM structure definition */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.fltDutyCycleLimit, FMSTR_TSA_FLOAT) /* M2 Current Loop Limit */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.fltUDcBus, FMSTR_TSA_FLOAT)         /* M2 DCB Voltage */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.fltUDcBusFilt, FMSTR_TSA_FLOAT)     /* M2 DCB Voltage Filtered */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.f16PosElExt, FMSTR_TSA_UINT16)      /* M2 Position External */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.f16PosEl, FMSTR_TSA_UINT16)         /* M2 Position Electrical */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.f16PosElEst, FMSTR_TSA_UINT16)      /* M2 Position Estimated */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.ui16SectorSVM, FMSTR_TSA_UINT16)    /* M2 SVM Sector */

/* sFocPMSM.sIAlBe definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIAlBe.fltAlpha, FMSTR_TSA_FLOAT) /* M2 I alpha */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIAlBe.fltBeta, FMSTR_TSA_FLOAT)  /* M2 I beta */

/* sFocPMSM.sIDQ definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIDQ.fltD, FMSTR_TSA_FLOAT) /* M2 Id */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIDQ.fltQ, FMSTR_TSA_FLOAT) /* M2 Iq */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIDQReq.fltD, FMSTR_TSA_FLOAT) /* M2 Id req */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIDQReq.fltQ, FMSTR_TSA_FLOAT) /* M2 Iq req */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sUDQReq.fltD, FMSTR_TSA_FLOAT) /* M2 Ud req */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sUDQReq.fltQ, FMSTR_TSA_FLOAT) /* M2 Uq req */

/* sFocPMSM.sIdPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIdPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M2 Id Ki Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIdPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M2 Id Kp Gain */

/* sFocPMSM.sBemfObsrv definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sBemfObsrv.fltEGain, FMSTR_TSA_FLOAT)       /* M2 Obsrv E gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sBemfObsrv.fltIGain, FMSTR_TSA_FLOAT)       /* M2 Obsrv I gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain, FMSTR_TSA_FLOAT) /* M2 Obsrv Ki gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain, FMSTR_TSA_FLOAT) /* M2 Obsrv Kp gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sBemfObsrv.fltUGain, FMSTR_TSA_FLOAT)       /* M2 Obsrv U gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sBemfObsrv.fltWIGain, FMSTR_TSA_FLOAT)      /* M2 Obsrv WI gain */

/* sFocPMSM.sTo definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sTo.fltIGain, FMSTR_TSA_FLOAT)  /* M2 Obsrv To Ki gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sTo.fltPGain, FMSTR_TSA_FLOAT)  /* M2 Obsrv To Kp gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sTo.fltThGain, FMSTR_TSA_FLOAT) /* M2 Obsrv To Theta gain */

/* sFocPMSM.sIqPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIqPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M2 Iq Ki Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIqPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M2 Iq Kp Gain */

/* g_sM2Drive.sFocPMSM.sIqReqZCFilter.sFltCoef */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)           /* M2 Iq ZC B0 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)           /* M2 Iq ZC B1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)           /* M2 Iq ZC A1 */

/* sFocPMSM.sIABC definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIABC.fltA, FMSTR_TSA_FLOAT) /* M2 Phase Current A */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIABC.fltB, FMSTR_TSA_FLOAT) /* M2 Phase Current B */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sIABC.fltC, FMSTR_TSA_FLOAT) /* M2 Phase Current C */

/* sFocPMSM.fltSpeedElEst definition */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.fltSpeedElEst, FMSTR_TSA_FLOAT) /* M2 Speed Estimated */

/* g_sM2Drive.sFocPMSM.sUDcBusFilter.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M2 DcBus IIR B0 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M2 DcBus IIR B1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M2 DcBus IIR A1 */

/* g_sM2Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M2 Obsrv To IIR B0 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M2 Obsrv To IIR B1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M2 Obsrv To IIR A1 */

/* g_sM2Drive.sFocPMSM.sDutyABC */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sDutyABC.f16A, FMSTR_TSA_FRAC16)         /* M2 Duty Cycle A */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sDutyABC.f16B, FMSTR_TSA_FRAC16)         /* M2 Duty Cycle B */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFocPMSM.sDutyABC.f16C, FMSTR_TSA_FRAC16)         /* M2 Duty Cycle C */

/* sFaultThresholds definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltUqBemf, FMSTR_TSA_FLOAT)      /* M2 Fault Threshold BemfBlocked */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltUDcBusOver, FMSTR_TSA_FLOAT)  /* M2 Fault Threshold DcBusOver */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltUDcBusTrip, FMSTR_TSA_FLOAT)  /* M2 Fault Threshold DcBusTrip */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltUDcBusUnder, FMSTR_TSA_FLOAT) /* M2 Fault Threshold DcBusUnder */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltSpeedMin, FMSTR_TSA_FLOAT)    /* M2 Fault Threshold SpeedMin */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltSpeedNom, FMSTR_TSA_FLOAT)    /* M2 Fault Threshold SpeedNom */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.fltSpeedOver, FMSTR_TSA_FLOAT)   /* M2 Fault Threshold SpeedOver */
FMSTR_TSA_RW_VAR(g_sM2Drive.sFaultThresholds.ui16BlockedPerNum, FMSTR_TSA_UINT16)   /* M2 Fault Threshold Blocked rotor period */

/* sStartUp definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.f16CoeffMerging, FMSTR_TSA_FRAC16)     /* M2 Merging Coefficient */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.f16RatioMerging, FMSTR_TSA_FRAC16)     /* M2 Merging Ratio */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M2 Merging Speed Catch Up */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.f16PosGen, FMSTR_TSA_FRAC16)           /* M2 Position Open Loop */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M2 Speed Merging Catch Up  */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.fltSpeedRampOpenLoop, FMSTR_TSA_FLOAT) /* M2 Speed Ramp Open Loop  */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.fltCurrentStartup, FMSTR_TSA_FLOAT)    /* M2 Startup Current  */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.sSpeedIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M2 StartUp Integ Ki */

/* sStartUp.sSpeedRampOpenLoopParams definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampDown, FMSTR_TSA_FLOAT) /* M2 Startup Ramp Dec */
FMSTR_TSA_RW_VAR(g_sM2Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M2 Startup Ramp Inc */

/* sScalarCtrl definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.f16PosElScalar, FMSTR_TSA_FRAC16) /* M2 Position Electrical Scalar */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.fltFreqRamp, FMSTR_TSA_FLOAT)     /* M2 Scalar Frequency Ramp */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.fltFreqCmd, FMSTR_TSA_FLOAT)      /* M2 Scalar speed */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.fltVHzGain, FMSTR_TSA_FLOAT)      /* M2 VHz Factor Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.fltUqMin, FMSTR_TSA_FLOAT)        /* M2 Uq minimal */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.sUDQReq.fltQ, FMSTR_TSA_FLOAT)    /* M2 Required voltage in q-axis */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.fltFreqMax, FMSTR_TSA_FLOAT)      /* M2 FMSTR_M2_frequencyScale */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.sFreqIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M2 Scalar Integ Ki */

/* sScalarCtrl.sFreqRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.sFreqRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M2 Scalar Ramp Down */
FMSTR_TSA_RW_VAR(g_sM2Drive.sScalarCtrl.sFreqRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M2 Scalar Ramp Up */

/* sOpenloop definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.fltFreqReq, FMSTR_TSA_FLOAT)          /* M2 Openloop Required Frequency Electrical */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.sIDQReq.fltD, FMSTR_TSA_FLOAT)       /* M2 Openloop Required Id */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.sUDQReq.fltD, FMSTR_TSA_FLOAT)       /* M2 Openloop Required Ud */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.f16Theta, FMSTR_TSA_FRAC16)          /* M2 Openloop Theta Electrical */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.bCurrentControl, FMSTR_TSA_UINT16)   /* M2 Openloop Use I Control */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.sIDQReq.fltQ, FMSTR_TSA_FLOAT)       /* M2 Openloop Required Iq */
FMSTR_TSA_RW_VAR(g_sM2Drive.sOpenloop.sUDQReq.fltQ, FMSTR_TSA_FLOAT)       /* M2 Openloop Required Uq */

/* sMCATctrl definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sMCATctrl.ui16PospeSensor, FMSTR_TSA_UINT16) /* M2 MCAT POSPE Sensor */

/* sMCATctrl.sIDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sMCATctrl.sIDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M2 MCAT Id Required */
FMSTR_TSA_RW_VAR(g_sM2Drive.sMCATctrl.sIDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M2 MCAT Iq Required */

/* sMCATctrl.sUDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM2Drive.sMCATctrl.sUDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M2 MCAT Ud Required */
FMSTR_TSA_RW_VAR(g_sM2Drive.sMCATctrl.sUDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M2 MCAT Uq Required */

#ifdef PMSM_SNSLESS_ENC
/* gsM2Drive.sPosition structure definition */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.a32Position, FMSTR_TSA_FRAC32)      /* M2 Position Actual */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.a32PositionError, FMSTR_TSA_FRAC32) /* M2 Position Error */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.a32PositionCmd, FMSTR_TSA_FRAC32)   /* M2 Position Required */

FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.bFeedFrwdOn, FMSTR_TSA_UINT16)                            /* M2 Servo Control - Feed Forward Switch */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.fltFeedFrwdK1, FMSTR_TSA_FLOAT)                           /* M2 Servo Control - Feed Forward K1 Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.fltFeedFrwdK2, FMSTR_TSA_FLOAT)                           /* M2 Servo Control - Feed Forward K2 Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)                 /* M2 Servo Control - Speed PI controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)                 /* M2 Servo Control - Speed PI controller Ki Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT)              /* M2 Servo Control - Speed PI controller High Limit */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT)              /* M2 Servo Control - Speed PI controller Low Limit */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)       /* M2 Servo Control - Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)       /* M2 Servo Control - Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)       /* M2 Servo Control - Speed ZC Filter B1 */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sPositionPiParams.fltPGain, FMSTR_TSA_FLOAT)              /* M2 Servo Control - Position P controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sPositionPiParams.fltUpperLim, FMSTR_TSA_FLOAT)           /* M2 Servo Control - Position P controller High Limit */
FMSTR_TSA_RW_VAR(g_sM2Drive.sPosition.sPositionPiParams.fltLowerLim, FMSTR_TSA_FLOAT)           /* M2 Servo Control - Position P controller Low Limit */

FMSTR_TSA_RW_VAR(g_sM2Drive.fltSpeedEnc, FMSTR_TSA_FLOAT)               /* M2 Speed from encoder */
FMSTR_TSA_RW_VAR(g_sM2Drive.ui32CpuFrequency, FMSTR_TSA_UINT32)         /* M2 CPU Frequency */
#endif

FMSTR_TSA_TABLE_END()

#endif

#if DENGFOC_MOTOR_MODE_HAS_M3
/*!
 * @brief g_sM3Drive table structure
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsM3Drive_table)

/* gsM3Drive structure definition */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultIdEnable, FMSTR_TSA_UINT16)       /* M3 Fault Enable */
FMSTR_TSA_RW_VAR(g_sM3Drive.bFaultClearMan, FMSTR_TSA_UINT16)       /* M3 Fault Clear */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultIdCaptured, FMSTR_TSA_UINT16)     /* M3 Captured Fault */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultIdPending, FMSTR_TSA_UINT16)      /* M3 Pending Fault */
FMSTR_TSA_RW_VAR(g_sM3Drive.eControl, FMSTR_TSA_UINT16)             /* M3 MCAT Control */
FMSTR_TSA_RW_VAR(g_sM3Drive.ui16SlowCtrlLoopFreq, FMSTR_TSA_UINT16) /* M3 Slow Control Loop Frequency */
FMSTR_TSA_RW_VAR(g_sM3Drive.ui16FastCtrlLoopFreq, FMSTR_TSA_UINT16) /* M3 Fast Control Loop Frequency */

/* gsM3Drive.sSpeed structure definition */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.fltSpeedFilt, FMSTR_TSA_FLOAT) /* M3 Speed filtered */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.fltSpeed, FMSTR_TSA_FLOAT)     /* M3 Speed Estimated */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.fltSpeedRamp, FMSTR_TSA_FLOAT) /* M3 Speed Ramp */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.fltSpeedCmd, FMSTR_TSA_FLOAT)  /* M3 Speed Required */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.fltSpeedCmdFilt, FMSTR_TSA_FLOAT)  /* M3 Speed Required Filtered (from zero cancellation) */
FMSTR_TSA_RW_VAR(g_u16M3SpeedFeedbackRejects, FMSTR_TSA_UINT16)     /* M3 Speed Feedback Spike Rejects */
FMSTR_TSA_RW_VAR(g_fltM3SpeedFeedbackRejected, FMSTR_TSA_FLOAT)    /* M3 Speed Feedback Rejected Raw */

/* sSpeed.sSpeedFilter.sSpeedFilter definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M3 Speed Filter A1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M3 Speed Filter B0 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M3 Speed Filter B1 */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M3 Speed Ramp Down */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M3 Speed Ramp Up */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)    /* M3 Speed Loop Ki Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)    /* M3 Speed Loop Kp Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT) /* M3 Speed Loop Limit High */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT) /* M3 Speed Loop Limit Low */

/* ZC filter switch, g_sM3Drive.sSpeed.sSpeedCmdZCFilter */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.bSpeedZCOn, FMSTR_TSA_UINT16)                                /* M3 Speed ZC Filter Switch */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)          /* M3 Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)          /* M3 Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)          /* M3 Speed ZC Filter B1 */

/* sSpeed.sAlignment definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sAlignment.ui16Time, FMSTR_TSA_UINT16) /* M3 Alignment Duration */
FMSTR_TSA_RW_VAR(g_sM3Drive.sAlignment.fltUdReq, FMSTR_TSA_FLOAT)  /* M3 Alignment Voltage */

/* gsM1Drive.sFocPMSM structure definition */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.fltDutyCycleLimit, FMSTR_TSA_FLOAT) /* M3 Current Loop Limit */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.fltUDcBus, FMSTR_TSA_FLOAT)         /* M3 DCB Voltage */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.fltUDcBusFilt, FMSTR_TSA_FLOAT)     /* M3 DCB Voltage Filtered */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.f16PosElExt, FMSTR_TSA_UINT16)      /* M3 Position External */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.f16PosEl, FMSTR_TSA_UINT16)         /* M3 Position Electrical */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.f16PosElEst, FMSTR_TSA_UINT16)      /* M3 Position Estimated */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.ui16SectorSVM, FMSTR_TSA_UINT16)    /* M3 SVM Sector */

/* sFocPMSM.sIAlBe definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIAlBe.fltAlpha, FMSTR_TSA_FLOAT) /* M3 I alpha */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIAlBe.fltBeta, FMSTR_TSA_FLOAT)  /* M3 I beta */

/* sFocPMSM.sIDQ definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIDQ.fltD, FMSTR_TSA_FLOAT) /* M3 Id */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIDQ.fltQ, FMSTR_TSA_FLOAT) /* M3 Iq */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIDQReq.fltD, FMSTR_TSA_FLOAT) /* M3 Id req */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIDQReq.fltQ, FMSTR_TSA_FLOAT) /* M3 Iq req */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sUDQReq.fltD, FMSTR_TSA_FLOAT) /* M3 Ud req */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sUDQReq.fltQ, FMSTR_TSA_FLOAT) /* M3 Uq req */

/* sFocPMSM.sIdPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIdPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M3 Id Ki Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIdPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M3 Id Kp Gain */

/* sFocPMSM.sBemfObsrv definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sBemfObsrv.fltEGain, FMSTR_TSA_FLOAT)       /* M3 Obsrv E gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sBemfObsrv.fltIGain, FMSTR_TSA_FLOAT)       /* M3 Obsrv I gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain, FMSTR_TSA_FLOAT) /* M3 Obsrv Ki gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain, FMSTR_TSA_FLOAT) /* M3 Obsrv Kp gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sBemfObsrv.fltUGain, FMSTR_TSA_FLOAT)       /* M3 Obsrv U gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sBemfObsrv.fltWIGain, FMSTR_TSA_FLOAT)      /* M3 Obsrv WI gain */

/* sFocPMSM.sTo definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sTo.fltIGain, FMSTR_TSA_FLOAT)  /* M3 Obsrv To Ki gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sTo.fltPGain, FMSTR_TSA_FLOAT)  /* M3 Obsrv To Kp gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sTo.fltThGain, FMSTR_TSA_FLOAT) /* M3 Obsrv To Theta gain */

/* sFocPMSM.sIqPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIqPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M3 Iq Ki Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIqPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M3 Iq Kp Gain */

/* g_sM3Drive.sFocPMSM.sIqReqZCFilter.sFltCoef */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)           /* M3 Iq ZC B0 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)           /* M3 Iq ZC B1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)           /* M3 Iq ZC A1 */

/* sFocPMSM.sIABC definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIABC.fltA, FMSTR_TSA_FLOAT) /* M3 Phase Current A */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIABC.fltB, FMSTR_TSA_FLOAT) /* M3 Phase Current B */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sIABC.fltC, FMSTR_TSA_FLOAT) /* M3 Phase Current C */

/* sFocPMSM.fltSpeedElEst definition */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.fltSpeedElEst, FMSTR_TSA_FLOAT) /* M3 Speed Estimated */

/* g_sM3Drive.sFocPMSM.sUDcBusFilter.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M3 DcBus IIR B0 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M3 DcBus IIR B1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M3 DcBus IIR A1 */

/* g_sM3Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M3 Obsrv To IIR B0 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M3 Obsrv To IIR B1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M3 Obsrv To IIR A1 */

/* g_sM3Drive.sFocPMSM.sDutyABC */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sDutyABC.f16A, FMSTR_TSA_FRAC16)         /* M3 Duty Cycle A */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sDutyABC.f16B, FMSTR_TSA_FRAC16)         /* M3 Duty Cycle B */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFocPMSM.sDutyABC.f16C, FMSTR_TSA_FRAC16)         /* M3 Duty Cycle C */

/* sFaultThresholds definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltUqBemf, FMSTR_TSA_FLOAT)      /* M3 Fault Threshold BemfBlocked */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltUDcBusOver, FMSTR_TSA_FLOAT)  /* M3 Fault Threshold DcBusOver */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltUDcBusTrip, FMSTR_TSA_FLOAT)  /* M3 Fault Threshold DcBusTrip */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltUDcBusUnder, FMSTR_TSA_FLOAT) /* M3 Fault Threshold DcBusUnder */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltSpeedMin, FMSTR_TSA_FLOAT)    /* M3 Fault Threshold SpeedMin */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltSpeedNom, FMSTR_TSA_FLOAT)    /* M3 Fault Threshold SpeedNom */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.fltSpeedOver, FMSTR_TSA_FLOAT)   /* M3 Fault Threshold SpeedOver */
FMSTR_TSA_RW_VAR(g_sM3Drive.sFaultThresholds.ui16BlockedPerNum, FMSTR_TSA_UINT16)   /* M3 Fault Threshold Blocked rotor period */

/* sStartUp definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.f16CoeffMerging, FMSTR_TSA_FRAC16)     /* M3 Merging Coefficient */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.f16RatioMerging, FMSTR_TSA_FRAC16)     /* M3 Merging Ratio */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M3 Merging Speed Catch Up */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.f16PosGen, FMSTR_TSA_FRAC16)           /* M3 Position Open Loop */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M3 Speed Merging Catch Up  */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.fltSpeedRampOpenLoop, FMSTR_TSA_FLOAT) /* M3 Speed Ramp Open Loop  */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.fltCurrentStartup, FMSTR_TSA_FLOAT)    /* M3 Startup Current  */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.sSpeedIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M3 StartUp Integ Ki */

/* sStartUp.sSpeedRampOpenLoopParams definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampDown, FMSTR_TSA_FLOAT) /* M3 Startup Ramp Dec */
FMSTR_TSA_RW_VAR(g_sM3Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M3 Startup Ramp Inc */

/* sScalarCtrl definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.f16PosElScalar, FMSTR_TSA_FRAC16) /* M3 Position Electrical Scalar */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.fltFreqRamp, FMSTR_TSA_FLOAT)     /* M3 Scalar Frequency Ramp */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.fltFreqCmd, FMSTR_TSA_FLOAT)      /* M3 Scalar speed */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.fltVHzGain, FMSTR_TSA_FLOAT)      /* M3 VHz Factor Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.fltUqMin, FMSTR_TSA_FLOAT)        /* M3 Uq minimal */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.sUDQReq.fltQ, FMSTR_TSA_FLOAT)    /* M3 Required voltage in q-axis */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.fltFreqMax, FMSTR_TSA_FLOAT)      /* M3 FMSTR_M3_frequencyScale */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.sFreqIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M3 Scalar Integ Ki */

/* sScalarCtrl.sFreqRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.sFreqRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M3 Scalar Ramp Down */
FMSTR_TSA_RW_VAR(g_sM3Drive.sScalarCtrl.sFreqRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M3 Scalar Ramp Up */

/* sOpenloop definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.fltFreqReq, FMSTR_TSA_FLOAT)          /* M3 Openloop Required Frequency Electrical */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.sIDQReq.fltD, FMSTR_TSA_FLOAT)       /* M3 Openloop Required Id */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.sUDQReq.fltD, FMSTR_TSA_FLOAT)       /* M3 Openloop Required Ud */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.f16Theta, FMSTR_TSA_FRAC16)          /* M3 Openloop Theta Electrical */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.bCurrentControl, FMSTR_TSA_UINT16)   /* M3 Openloop Use I Control */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.sIDQReq.fltQ, FMSTR_TSA_FLOAT)       /* M3 Openloop Required Iq */
FMSTR_TSA_RW_VAR(g_sM3Drive.sOpenloop.sUDQReq.fltQ, FMSTR_TSA_FLOAT)       /* M3 Openloop Required Uq */

/* sMCATctrl definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sMCATctrl.ui16PospeSensor, FMSTR_TSA_UINT16) /* M3 MCAT POSPE Sensor */

/* sMCATctrl.sIDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sMCATctrl.sIDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M3 MCAT Id Required */
FMSTR_TSA_RW_VAR(g_sM3Drive.sMCATctrl.sIDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M3 MCAT Iq Required */

/* sMCATctrl.sUDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM3Drive.sMCATctrl.sUDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M3 MCAT Ud Required */
FMSTR_TSA_RW_VAR(g_sM3Drive.sMCATctrl.sUDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M3 MCAT Uq Required */

#ifdef PMSM_SNSLESS_ENC
/* gsM3Drive.sPosition structure definition */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.a32Position, FMSTR_TSA_FRAC32)      /* M3 Position Actual */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.a32PositionError, FMSTR_TSA_FRAC32) /* M3 Position Error */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.a32PositionCmd, FMSTR_TSA_FRAC32)   /* M3 Position Required */

FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.bFeedFrwdOn, FMSTR_TSA_UINT16)                            /* M3 Servo Control - Feed Forward Switch */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.fltFeedFrwdK1, FMSTR_TSA_FLOAT)                           /* M3 Servo Control - Feed Forward K1 Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.fltFeedFrwdK2, FMSTR_TSA_FLOAT)                           /* M3 Servo Control - Feed Forward K2 Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)                 /* M3 Servo Control - Speed PI controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)                 /* M3 Servo Control - Speed PI controller Ki Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT)              /* M3 Servo Control - Speed PI controller High Limit */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT)              /* M3 Servo Control - Speed PI controller Low Limit */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)       /* M3 Servo Control - Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)       /* M3 Servo Control - Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)       /* M3 Servo Control - Speed ZC Filter B1 */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sPositionPiParams.fltPGain, FMSTR_TSA_FLOAT)              /* M3 Servo Control - Position P controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sPositionPiParams.fltUpperLim, FMSTR_TSA_FLOAT)           /* M3 Servo Control - Position P controller High Limit */
FMSTR_TSA_RW_VAR(g_sM3Drive.sPosition.sPositionPiParams.fltLowerLim, FMSTR_TSA_FLOAT)           /* M3 Servo Control - Position P controller Low Limit */

FMSTR_TSA_RW_VAR(g_sM3Drive.fltSpeedEnc, FMSTR_TSA_FLOAT)               /* M3 Speed from encoder */
FMSTR_TSA_RW_VAR(g_sM3Drive.ui32CpuFrequency, FMSTR_TSA_UINT32)         /* M3 CPU Frequency */
#endif

FMSTR_TSA_TABLE_END()

#endif

#if DENGFOC_MOTOR_MODE_HAS_M4
/*!
 * @brief g_sM4Drive table structure
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsM4Drive_table)

/* gsM4Drive structure definition */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultIdEnable, FMSTR_TSA_UINT16)       /* M4 Fault Enable */
FMSTR_TSA_RW_VAR(g_sM4Drive.bFaultClearMan, FMSTR_TSA_UINT16)       /* M4 Fault Clear */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultIdCaptured, FMSTR_TSA_UINT16)     /* M4 Captured Fault */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultIdPending, FMSTR_TSA_UINT16)      /* M4 Pending Fault */
FMSTR_TSA_RW_VAR(g_sM4Drive.eControl, FMSTR_TSA_UINT16)             /* M4 MCAT Control */
FMSTR_TSA_RW_VAR(g_sM4Drive.ui16SlowCtrlLoopFreq, FMSTR_TSA_UINT16) /* M4 Slow Control Loop Frequency */
FMSTR_TSA_RW_VAR(g_sM4Drive.ui16FastCtrlLoopFreq, FMSTR_TSA_UINT16) /* M4 Fast Control Loop Frequency */

/* gsM4Drive.sSpeed structure definition */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.fltSpeedFilt, FMSTR_TSA_FLOAT) /* M4 Speed filtered */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.fltSpeed, FMSTR_TSA_FLOAT)     /* M4 Speed Estimated */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.fltSpeedRamp, FMSTR_TSA_FLOAT) /* M4 Speed Ramp */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.fltSpeedCmd, FMSTR_TSA_FLOAT)  /* M4 Speed Required */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.fltSpeedCmdFilt, FMSTR_TSA_FLOAT)  /* M4 Speed Required Filtered (from zero cancellation) */
FMSTR_TSA_RW_VAR(g_u16M4SpeedFeedbackRejects, FMSTR_TSA_UINT16)     /* M4 Speed Feedback Spike Rejects */
FMSTR_TSA_RW_VAR(g_fltM4SpeedFeedbackRejected, FMSTR_TSA_FLOAT)    /* M4 Speed Feedback Rejected Raw */

/* sSpeed.sSpeedFilter.sSpeedFilter definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M4 Speed Filter A1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M4 Speed Filter B0 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M4 Speed Filter B1 */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M4 Speed Ramp Down */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M4 Speed Ramp Up */

/* sSpeed.sSpeedFilter.sSpeedRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)    /* M4 Speed Loop Ki Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)    /* M4 Speed Loop Kp Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT) /* M4 Speed Loop Limit High */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT) /* M4 Speed Loop Limit Low */

/* ZC filter switch, g_sM4Drive.sSpeed.sSpeedCmdZCFilter */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.bSpeedZCOn, FMSTR_TSA_UINT16)                                /* M4 Speed ZC Filter Switch */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)          /* M4 Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)          /* M4 Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)          /* M4 Speed ZC Filter B1 */

/* sSpeed.sAlignment definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sAlignment.ui16Time, FMSTR_TSA_UINT16) /* M4 Alignment Duration */
FMSTR_TSA_RW_VAR(g_sM4Drive.sAlignment.fltUdReq, FMSTR_TSA_FLOAT)  /* M4 Alignment Voltage */

/* gsM1Drive.sFocPMSM structure definition */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.fltDutyCycleLimit, FMSTR_TSA_FLOAT) /* M4 Current Loop Limit */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.fltUDcBus, FMSTR_TSA_FLOAT)         /* M4 DCB Voltage */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.fltUDcBusFilt, FMSTR_TSA_FLOAT)     /* M4 DCB Voltage Filtered */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.f16PosElExt, FMSTR_TSA_UINT16)      /* M4 Position External */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.f16PosEl, FMSTR_TSA_UINT16)         /* M4 Position Electrical */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.f16PosElEst, FMSTR_TSA_UINT16)      /* M4 Position Estimated */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.ui16SectorSVM, FMSTR_TSA_UINT16)    /* M4 SVM Sector */

/* sFocPMSM.sIAlBe definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIAlBe.fltAlpha, FMSTR_TSA_FLOAT) /* M4 I alpha */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIAlBe.fltBeta, FMSTR_TSA_FLOAT)  /* M4 I beta */

/* sFocPMSM.sIDQ definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIDQ.fltD, FMSTR_TSA_FLOAT) /* M4 Id */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIDQ.fltQ, FMSTR_TSA_FLOAT) /* M4 Iq */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIDQReq.fltD, FMSTR_TSA_FLOAT) /* M4 Id req */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIDQReq.fltQ, FMSTR_TSA_FLOAT) /* M4 Iq req */

/* sFocPMSM.sIDQReq definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sUDQReq.fltD, FMSTR_TSA_FLOAT) /* M4 Ud req */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sUDQReq.fltQ, FMSTR_TSA_FLOAT) /* M4 Uq req */

/* sFocPMSM.sIdPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIdPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M4 Id Ki Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIdPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M4 Id Kp Gain */

/* sFocPMSM.sBemfObsrv definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sBemfObsrv.fltEGain, FMSTR_TSA_FLOAT)       /* M4 Obsrv E gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sBemfObsrv.fltIGain, FMSTR_TSA_FLOAT)       /* M4 Obsrv I gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain, FMSTR_TSA_FLOAT) /* M4 Obsrv Ki gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain, FMSTR_TSA_FLOAT) /* M4 Obsrv Kp gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sBemfObsrv.fltUGain, FMSTR_TSA_FLOAT)       /* M4 Obsrv U gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sBemfObsrv.fltWIGain, FMSTR_TSA_FLOAT)      /* M4 Obsrv WI gain */

/* sFocPMSM.sTo definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sTo.fltIGain, FMSTR_TSA_FLOAT)  /* M4 Obsrv To Ki gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sTo.fltPGain, FMSTR_TSA_FLOAT)  /* M4 Obsrv To Kp gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sTo.fltThGain, FMSTR_TSA_FLOAT) /* M4 Obsrv To Theta gain */

/* sFocPMSM.sIqPiParams definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIqPiParams.fltIGain, FMSTR_TSA_FLOAT) /* M4 Iq Ki Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIqPiParams.fltPGain, FMSTR_TSA_FLOAT) /* M4 Iq Kp Gain */

/* g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoef */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)           /* M4 Iq ZC B0 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)           /* M4 Iq ZC B1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)           /* M4 Iq ZC A1 */

/* sFocPMSM.sIABC definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIABC.fltA, FMSTR_TSA_FLOAT) /* M4 Phase Current A */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIABC.fltB, FMSTR_TSA_FLOAT) /* M4 Phase Current B */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sIABC.fltC, FMSTR_TSA_FLOAT) /* M4 Phase Current C */

/* sFocPMSM.fltSpeedElEst definition */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.fltSpeedElEst, FMSTR_TSA_FLOAT) /* M4 Speed Estimated */

/* g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M4 DcBus IIR B0 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M4 DcBus IIR B1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M4 DcBus IIR A1 */

/* g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB0, FMSTR_TSA_FLOAT) /* M4 Obsrv To IIR B0 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB1, FMSTR_TSA_FLOAT) /* M4 Obsrv To IIR B1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltA1, FMSTR_TSA_FLOAT) /* M4 Obsrv To IIR A1 */

/* g_sM4Drive.sFocPMSM.sDutyABC */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sDutyABC.f16A, FMSTR_TSA_FRAC16)         /* M4 Duty Cycle A */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sDutyABC.f16B, FMSTR_TSA_FRAC16)         /* M4 Duty Cycle B */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFocPMSM.sDutyABC.f16C, FMSTR_TSA_FRAC16)         /* M4 Duty Cycle C */

/* sFaultThresholds definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltUqBemf, FMSTR_TSA_FLOAT)      /* M4 Fault Threshold BemfBlocked */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltUDcBusOver, FMSTR_TSA_FLOAT)  /* M4 Fault Threshold DcBusOver */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltUDcBusTrip, FMSTR_TSA_FLOAT)  /* M4 Fault Threshold DcBusTrip */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltUDcBusUnder, FMSTR_TSA_FLOAT) /* M4 Fault Threshold DcBusUnder */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltSpeedMin, FMSTR_TSA_FLOAT)    /* M4 Fault Threshold SpeedMin */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltSpeedNom, FMSTR_TSA_FLOAT)    /* M4 Fault Threshold SpeedNom */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.fltSpeedOver, FMSTR_TSA_FLOAT)   /* M4 Fault Threshold SpeedOver */
FMSTR_TSA_RW_VAR(g_sM4Drive.sFaultThresholds.ui16BlockedPerNum, FMSTR_TSA_UINT16)   /* M4 Fault Threshold Blocked rotor period */

/* sStartUp definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.f16CoeffMerging, FMSTR_TSA_FRAC16)     /* M4 Merging Coefficient */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.f16RatioMerging, FMSTR_TSA_FRAC16)     /* M4 Merging Ratio */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M4 Merging Speed Catch Up */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.f16PosGen, FMSTR_TSA_FRAC16)           /* M4 Position Open Loop */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.fltSpeedCatchUp, FMSTR_TSA_FLOAT)      /* M4 Speed Merging Catch Up  */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.fltSpeedRampOpenLoop, FMSTR_TSA_FLOAT) /* M4 Speed Ramp Open Loop  */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.fltCurrentStartup, FMSTR_TSA_FLOAT)    /* M4 Startup Current  */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.sSpeedIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M4 StartUp Integ Ki */

/* sStartUp.sSpeedRampOpenLoopParams definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampDown, FMSTR_TSA_FLOAT) /* M4 Startup Ramp Dec */
FMSTR_TSA_RW_VAR(g_sM4Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M4 Startup Ramp Inc */

/* sScalarCtrl definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.f16PosElScalar, FMSTR_TSA_FRAC16) /* M4 Position Electrical Scalar */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.fltFreqRamp, FMSTR_TSA_FLOAT)     /* M4 Scalar Frequency Ramp */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.fltFreqCmd, FMSTR_TSA_FLOAT)      /* M4 Scalar speed */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.fltVHzGain, FMSTR_TSA_FLOAT)      /* M4 VHz Factor Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.fltUqMin, FMSTR_TSA_FLOAT)        /* M4 Uq minimal */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.sUDQReq.fltQ, FMSTR_TSA_FLOAT)    /* M4 Required voltage in q-axis */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.fltFreqMax, FMSTR_TSA_FLOAT)      /* M4 FMSTR_M4_frequencyScale */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.sFreqIntegrator.a32Gain, FMSTR_TSA_FRAC32)      /* M4 Scalar Integ Ki */

/* sScalarCtrl.sFreqRampParams definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.sFreqRampParams.fltRampDown, FMSTR_TSA_FLOAT) /* M4 Scalar Ramp Down */
FMSTR_TSA_RW_VAR(g_sM4Drive.sScalarCtrl.sFreqRampParams.fltRampUp, FMSTR_TSA_FLOAT)   /* M4 Scalar Ramp Up */

/* sOpenloop definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.fltFreqReq, FMSTR_TSA_FLOAT)          /* M4 Openloop Required Frequency Electrical */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.sIDQReq.fltD, FMSTR_TSA_FLOAT)       /* M4 Openloop Required Id */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.sUDQReq.fltD, FMSTR_TSA_FLOAT)       /* M4 Openloop Required Ud */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.f16Theta, FMSTR_TSA_FRAC16)          /* M4 Openloop Theta Electrical */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.bCurrentControl, FMSTR_TSA_UINT16)   /* M4 Openloop Use I Control */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.sIDQReq.fltQ, FMSTR_TSA_FLOAT)       /* M4 Openloop Required Iq */
FMSTR_TSA_RW_VAR(g_sM4Drive.sOpenloop.sUDQReq.fltQ, FMSTR_TSA_FLOAT)       /* M4 Openloop Required Uq */

/* sMCATctrl definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sMCATctrl.ui16PospeSensor, FMSTR_TSA_UINT16) /* M4 MCAT POSPE Sensor */

/* sMCATctrl.sIDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M4 MCAT Id Required */
FMSTR_TSA_RW_VAR(g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M4 MCAT Iq Required */

/* sMCATctrl.sUDQReqMCAT definitions */
FMSTR_TSA_RW_VAR(g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltD, FMSTR_TSA_FLOAT) /* M4 MCAT Ud Required */
FMSTR_TSA_RW_VAR(g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ, FMSTR_TSA_FLOAT) /* M4 MCAT Uq Required */

#ifdef PMSM_SNSLESS_ENC
/* gsM4Drive.sPosition structure definition */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.a32Position, FMSTR_TSA_FRAC32)      /* M4 Position Actual */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.a32PositionError, FMSTR_TSA_FRAC32) /* M4 Position Error */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.a32PositionCmd, FMSTR_TSA_FRAC32)   /* M4 Position Required */

FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.bFeedFrwdOn, FMSTR_TSA_UINT16)                            /* M4 Servo Control - Feed Forward Switch */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.fltFeedFrwdK1, FMSTR_TSA_FLOAT)                           /* M4 Servo Control - Feed Forward K1 Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.fltFeedFrwdK2, FMSTR_TSA_FLOAT)                           /* M4 Servo Control - Feed Forward K2 Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedPiParams.fltPGain, FMSTR_TSA_FLOAT)                 /* M4 Servo Control - Speed PI controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedPiParams.fltIGain, FMSTR_TSA_FLOAT)                 /* M4 Servo Control - Speed PI controller Ki Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedPiParams.fltUpperLim, FMSTR_TSA_FLOAT)              /* M4 Servo Control - Speed PI controller High Limit */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedPiParams.fltLowerLim, FMSTR_TSA_FLOAT)              /* M4 Servo Control - Speed PI controller Low Limit */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltA1, FMSTR_TSA_FLOAT)       /* M4 Servo Control - Speed ZC Filter A1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB0, FMSTR_TSA_FLOAT)       /* M4 Servo Control - Speed ZC Filter B0 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB1, FMSTR_TSA_FLOAT)       /* M4 Servo Control - Speed ZC Filter B1 */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sPositionPiParams.fltPGain, FMSTR_TSA_FLOAT)              /* M4 Servo Control - Position P controller Kp Gain */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sPositionPiParams.fltUpperLim, FMSTR_TSA_FLOAT)           /* M4 Servo Control - Position P controller High Limit */
FMSTR_TSA_RW_VAR(g_sM4Drive.sPosition.sPositionPiParams.fltLowerLim, FMSTR_TSA_FLOAT)           /* M4 Servo Control - Position P controller Low Limit */

FMSTR_TSA_RW_VAR(g_sM4Drive.fltSpeedEnc, FMSTR_TSA_FLOAT)               /* M4 Speed from encoder */
FMSTR_TSA_RW_VAR(g_sM4Drive.ui32CpuFrequency, FMSTR_TSA_UINT32)         /* M4 CPU Frequency */
#endif

FMSTR_TSA_TABLE_END()

#endif

/*!
 * @brief g_sM1Enc driver structure
 *
 * @param None
 *
 * @return None
 */
#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_TABLE_BEGIN(gsM1PoSpeSensor_table)

/* gsM1Enc structure definition */
FMSTR_TSA_RW_VAR(g_sM1Enc.fltSpdMeEst, FMSTR_TSA_FLOAT)   /* M1 Speed Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM1Enc.f16PosMe, FMSTR_TSA_FRAC16)     /* M1 Position Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM1Enc.ui16Pp, FMSTR_TSA_UINT16)       /* M1 Pole pairs */

FMSTR_TSA_TABLE_END()
#endif

#if DENGFOC_MOTOR_MODE_HAS_M2

/*!
 * @brief g_sM2Enc driver structure
 *
 * @param None
 *
 * @return None
 */
#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_TABLE_BEGIN(gsM2Enc_table)

/* gsM2Enc structure definition */
FMSTR_TSA_RW_VAR(g_sM2Enc.fltSpdMeEst, FMSTR_TSA_FLOAT)   /* M2 Speed Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM2Enc.f16PosMe, FMSTR_TSA_FRAC16)     /* M2 Position Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM2Enc.ui16Pp, FMSTR_TSA_UINT16)       /* M2 Pole pairs */

FMSTR_TSA_TABLE_END()
#endif

#endif
#if DENGFOC_MOTOR_MODE_HAS_M3

/*!
 * @brief g_sM3Enc driver structure
 *
 * @param None
 *
 * @return None
 */
#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_TABLE_BEGIN(gsM3Enc_table)

/* gsM3Enc structure definition */
FMSTR_TSA_RW_VAR(g_sM3Enc.fltSpdMeEst, FMSTR_TSA_FLOAT)   /* M3 Speed Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM3Enc.f16PosMe, FMSTR_TSA_FRAC16)     /* M3 Position Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM3Enc.ui16Pp, FMSTR_TSA_UINT16)       /* M3 Pole pairs */

FMSTR_TSA_TABLE_END()
#endif

#endif
#if DENGFOC_MOTOR_MODE_HAS_M4

/*!
 * @brief g_sM4Enc driver structure
 *
 * @param None
 *
 * @return None
 */
#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_TABLE_BEGIN(gsM4Enc_table)

/* gsM4Enc structure definition */
FMSTR_TSA_RW_VAR(g_sM4Enc.fltSpdMeEst, FMSTR_TSA_FLOAT)   /* M4 Speed Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM4Enc.f16PosMe, FMSTR_TSA_FRAC16)     /* M4 Position Mechanical Encoder */
FMSTR_TSA_RW_VAR(g_sM4Enc.ui16Pp, FMSTR_TSA_UINT16)       /* M4 Pole pairs */

FMSTR_TSA_TABLE_END()
#endif

#endif

/*!
 * @brief Global table with global variables used in TSA
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(global_table)
#if (DENGFOC_SW_OC_ENABLE != 0U)
FMSTR_TSA_RO_VAR(g_u32SwOcTripCount, FMSTR_TSA_UINT32)     /* Software over-current trip count */
FMSTR_TSA_RO_VAR(g_u16SwOcTripMotor, FMSTR_TSA_UINT16)     /* Motor (1..4) of the last trip */
FMSTR_TSA_RO_VAR(g_fltSwOcTripCurrent, FMSTR_TSA_FLOAT)    /* Peak phase current at the last trip, A */
FMSTR_TSA_RO_VAR(g_u16SwOcHoldMs, FMSTR_TSA_UINT16)        /* Remaining MOTOR_EN off time, ms */
#endif

#ifdef MC_EXAMPLE
/* global variables & control */
FMSTR_TSA_RW_VAR(g_ui32NumberOfCycles, FMSTR_TSA_UINT32)    /* Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32MaxNumberOfCycles, FMSTR_TSA_UINT32) /* Cycle Number Maximum */
/* Whole-ISR CPU load. RW so the latched maximum can be cleared from FreeMASTER
 * to start a new measurement window. */
FMSTR_TSA_RW_VAR(g_ui32IsrNumberOfCycles, FMSTR_TSA_UINT32)    /* Whole ISR Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32IsrMaxNumberOfCycles, FMSTR_TSA_UINT32) /* Whole ISR Cycle Number Maximum */
FMSTR_TSA_RW_VAR(g_ui32Adc1IsrCnt, FMSTR_TSA_UINT32)           /* ADC1 ISR Execution Counter */
/* Flash access path configuration (read-only copies of SYSCON registers). */
FMSTR_TSA_RO_VAR(g_ui32DbgNvmCtrlBefore, FMSTR_TSA_UINT32)     /* NVM_CTRL, first copy */
FMSTR_TSA_RO_VAR(g_ui32DbgNvmCtrlAfter, FMSTR_TSA_UINT32)      /* NVM_CTRL, second copy */
FMSTR_TSA_RO_VAR(g_ui32DbgLpcacCtrlBefore, FMSTR_TSA_UINT32)   /* LPCAC_CTRL, first copy */
FMSTR_TSA_RO_VAR(g_ui32DbgLpcacCtrlAfter, FMSTR_TSA_UINT32)    /* LPCAC_CTRL, second copy */
/* Slow loop (1 ms) CPU load. RW so the latched maxima can be cleared from
 * FreeMASTER to start a new measurement window. */
FMSTR_TSA_RW_VAR(g_ui32SlowIsrNumberOfCycles, FMSTR_TSA_UINT32)    /* Whole Slow ISR Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32SlowIsrMaxNumberOfCycles, FMSTR_TSA_UINT32) /* Whole Slow ISR Cycle Number Maximum */
FMSTR_TSA_RW_VAR(g_ui32Ctimer0IsrCnt, FMSTR_TSA_UINT32)            /* CTIMER0 Slow ISR Execution Counter */
FMSTR_TSA_RW_VAR(g_ui32M1SlowNumberOfCycles, FMSTR_TSA_UINT32)     /* M1 Slow Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M1SlowMaxNumberOfCycles, FMSTR_TSA_UINT32)  /* M1 Slow Cycle Number Maximum */
FMSTR_TSA_RW_VAR(g_ui32M2SlowNumberOfCycles, FMSTR_TSA_UINT32)     /* M2 Slow Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M2SlowMaxNumberOfCycles, FMSTR_TSA_UINT32)  /* M2 Slow Cycle Number Maximum */
FMSTR_TSA_RW_VAR(g_ui32M3SlowNumberOfCycles, FMSTR_TSA_UINT32)     /* M3 Slow Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M3SlowMaxNumberOfCycles, FMSTR_TSA_UINT32)  /* M3 Slow Cycle Number Maximum */
FMSTR_TSA_RW_VAR(g_ui32M4SlowNumberOfCycles, FMSTR_TSA_UINT32)     /* M4 Slow Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M4SlowMaxNumberOfCycles, FMSTR_TSA_UINT32)  /* M4 Slow Cycle Number Maximum */
/* Per-motor ADC result-fetch cost. RW so the latched maxima can be cleared. */
FMSTR_TSA_RW_VAR(g_ui32M1AdcFetchCycles, FMSTR_TSA_UINT32)     /* M1 ADC Fetch Cycles */
FMSTR_TSA_RW_VAR(g_ui32M1AdcFetchMaxCycles, FMSTR_TSA_UINT32)  /* M1 ADC Fetch Cycles Maximum */
FMSTR_TSA_RW_VAR(g_ui32M2AdcFetchCycles, FMSTR_TSA_UINT32)     /* M2 ADC Fetch Cycles */
FMSTR_TSA_RW_VAR(g_ui32M2AdcFetchMaxCycles, FMSTR_TSA_UINT32)  /* M2 ADC Fetch Cycles Maximum */
FMSTR_TSA_RW_VAR(g_ui32M3AdcFetchCycles, FMSTR_TSA_UINT32)     /* M3 ADC Fetch Cycles */
FMSTR_TSA_RW_VAR(g_ui32M3AdcFetchMaxCycles, FMSTR_TSA_UINT32)  /* M3 ADC Fetch Cycles Maximum */
FMSTR_TSA_RW_VAR(g_ui32M4AdcFetchCycles, FMSTR_TSA_UINT32)     /* M4 ADC Fetch Cycles */
FMSTR_TSA_RW_VAR(g_ui32M4AdcFetchMaxCycles, FMSTR_TSA_UINT32)  /* M4 ADC Fetch Cycles Maximum */
FMSTR_TSA_RW_VAR(bDemoModeSpeed, FMSTR_TSA_UINT16)          /* Demo Mode Speed */
FMSTR_TSA_RW_VAR(g_u16HmiEnabled, FMSTR_TSA_UINT16)          /* HMI Enable */
FMSTR_TSA_RW_VAR(g_u16HmiControlOwner, FMSTR_TSA_UINT16)     /* HMI Control Owner: 0 FM, 1 Button */
FMSTR_TSA_RW_VAR(g_u16HmiSelectedMotor, FMSTR_TSA_UINT16)    /* HMI Selected Motor: 0 All, 1..4 */
FMSTR_TSA_RW_VAR(g_u16HmiSpeedPresetIndex, FMSTR_TSA_UINT16) /* HMI Speed Preset Index */
FMSTR_TSA_RW_VAR(g_u16HmiRunRequest, FMSTR_TSA_UINT16)       /* HMI Local Run Request */
FMSTR_TSA_RO_VAR(g_u16HmiLastButtonEvent, FMSTR_TSA_UINT16)  /* HMI Last Button Event */
FMSTR_TSA_RO_VAR(g_u32HmiFmOverrideCount, FMSTR_TSA_UINT32) /* HMI FreeMASTER Override Count */
FMSTR_TSA_RO_VAR(g_u16HmiSlcdInitialized, FMSTR_TSA_UINT16) /* HMI SLCD Initialized */
FMSTR_TSA_RO_VAR(g_fltHmiSpeedPresetRpm, FMSTR_TSA_FLOAT)   /* HMI Speed Preset rpm */
FMSTR_TSA_RO_VAR(g_u16PowerAdcRaw, FMSTR_TSA_UINT16)        /* POWER_ADC raw, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u16PowerAdcValid, FMSTR_TSA_UINT16)      /* POWER_ADC valid flag, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u16PowerAdcCmdSource, FMSTR_TSA_UINT16)  /* POWER_ADC RESFIFO CMDSRC, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u16PowerAdcTriggerSource, FMSTR_TSA_UINT16) /* POWER_ADC RESFIFO TSRC, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u16PowerAdcLoopCount, FMSTR_TSA_UINT16)  /* POWER_ADC RESFIFO LOOPCNT, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u32PowerAdcResfifoWord, FMSTR_TSA_UINT32)/* POWER_ADC RESFIFO word, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u32PowerAdcSampleCount, FMSTR_TSA_UINT32)/* POWER_ADC sample count, 0 when disabled */
FMSTR_TSA_RO_VAR(g_u32PowerAdcMissCount, FMSTR_TSA_UINT32)  /* POWER_ADC miss count, 0 when disabled */
FMSTR_TSA_RO_VAR(g_fltPowerAdcBusVoltage, FMSTR_TSA_FLOAT)  /* DC-bus voltage in V (12 V when POWER_ADC is disabled) */
FMSTR_TSA_RW_VAR(g_fltPowerAdcBusVoltageScale, FMSTR_TSA_FLOAT) /* POWER_ADC full scale in V */

#ifdef MID_EN
/* MID control - variable is used only in main.c */
FMSTR_TSA_RW_VAR(g_eMidCmd,     FMSTR_TSA_UINT16)
#endif

#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_RW_VAR(bDemoModePosition, FMSTR_TSA_UINT16) /* Demo Mode Position */
#endif

#endif

#if DENGFOC_MOTOR_MODE_HAS_M2
FMSTR_TSA_RW_VAR(g_ui32M2NumberOfCycles, FMSTR_TSA_UINT32)    /* M2 Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M2MaxNumberOfCycles, FMSTR_TSA_UINT32) /* M2 Cycle Number Maximum */
FMSTR_TSA_RW_VAR(bM2DemoModeSpeed, FMSTR_TSA_UINT16)          /* M2 Demo Mode Speed */

#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_RW_VAR(bM2DemoModePosition, FMSTR_TSA_UINT16) /* M2 Demo Mode Position */
#endif

#endif

#if DENGFOC_MOTOR_MODE_HAS_M3
FMSTR_TSA_RW_VAR(g_ui32M3NumberOfCycles, FMSTR_TSA_UINT32)    /* M3 Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M3MaxNumberOfCycles, FMSTR_TSA_UINT32) /* M3 Cycle Number Maximum */
FMSTR_TSA_RW_VAR(bM3DemoModeSpeed, FMSTR_TSA_UINT16)          /* M3 Demo Mode Speed */

#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_RW_VAR(bM3DemoModePosition, FMSTR_TSA_UINT16) /* M3 Demo Mode Position */
#endif

#endif

#if DENGFOC_MOTOR_MODE_HAS_M4
FMSTR_TSA_RW_VAR(g_ui32M4NumberOfCycles, FMSTR_TSA_UINT32)    /* M4 Cycle Number */
FMSTR_TSA_RW_VAR(g_ui32M4MaxNumberOfCycles, FMSTR_TSA_UINT32) /* M4 Cycle Number Maximum */
FMSTR_TSA_RW_VAR(bM4DemoModeSpeed, FMSTR_TSA_UINT16)          /* M4 Demo Mode Speed */

#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_RW_VAR(bM4DemoModePosition, FMSTR_TSA_UINT16) /* M4 Demo Mode Position */
#endif

#endif

#if ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) || \
     (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
/* Cross-block PWM synchronization monitor (sampled at ADC1 ISR entry in main.c). */
FMSTR_TSA_RO_VAR(g_i16SyncCnt0Master, FMSTR_TSA_SINT16)    /* Sync FLEXPWM0 SM0 CNT master */
FMSTR_TSA_RO_VAR(g_i16SyncCnt1Slave, FMSTR_TSA_SINT16)     /* Sync FLEXPWM1 SM0 CNT slave */
FMSTR_TSA_RO_VAR(g_i16SyncCntDiff, FMSTR_TSA_SINT16)       /* Sync slave-master signed clocks */
FMSTR_TSA_RO_VAR(g_u16SyncMaxAbsCntDiff, FMSTR_TSA_UINT16) /* Sync running max abs diff */
#endif

/* PWM register copies of FLEXPWM0, refreshed by UpdatePwmDiagnosticSnapshot(). */
FMSTR_TSA_RO_VAR(g_u16PwmDiagOuten, FMSTR_TSA_UINT16)    /* PWM Diag OUTEN */

FMSTR_TSA_RO_VAR(g_u16PwmDiagMctrl, FMSTR_TSA_UINT16)    /* PWM Diag MCTRL */
FMSTR_TSA_RO_VAR(g_u16PwmDiagSm0Ctrl2, FMSTR_TSA_UINT16) /* PWM Diag SM0 CTRL2 */
FMSTR_TSA_RO_VAR(g_u16PwmDiagSm1Ctrl2, FMSTR_TSA_UINT16) /* PWM Diag SM1 CTRL2 */
FMSTR_TSA_RO_VAR(g_u16PwmDiagSm2Ctrl2, FMSTR_TSA_UINT16) /* PWM Diag SM2 CTRL2 */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm0Val2, FMSTR_TSA_SINT16)  /* PWM Diag SM0 VAL2 A-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm0Val3, FMSTR_TSA_SINT16)  /* PWM Diag SM0 VAL3 A-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm0Val4, FMSTR_TSA_SINT16)  /* PWM Diag SM0 VAL4 B-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm0Val5, FMSTR_TSA_SINT16)  /* PWM Diag SM0 VAL5 B-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm1Val2, FMSTR_TSA_SINT16)  /* PWM Diag SM1 VAL2 A-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm1Val3, FMSTR_TSA_SINT16)  /* PWM Diag SM1 VAL3 A-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm1Val4, FMSTR_TSA_SINT16)  /* PWM Diag SM1 VAL4 B-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm1Val5, FMSTR_TSA_SINT16)  /* PWM Diag SM1 VAL5 B-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm2Val2, FMSTR_TSA_SINT16)  /* PWM Diag SM2 VAL2 A-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm2Val3, FMSTR_TSA_SINT16)  /* PWM Diag SM2 VAL3 A-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm2Val4, FMSTR_TSA_SINT16)  /* PWM Diag SM2 VAL4 B-side */
FMSTR_TSA_RO_VAR(g_i16PwmDiagSm2Val5, FMSTR_TSA_SINT16)  /* PWM Diag SM2 VAL5 B-side */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM2PsUabcAddr, FMSTR_TSA_UINT32) /* PWM Diag M2 psUABC addr */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM2DutyAddr, FMSTR_TSA_UINT32)   /* PWM Diag M2 duty addr */
FMSTR_TSA_RO_VAR(g_u16PwmDiagM2OutputSide, FMSTR_TSA_UINT16) /* PWM Diag M2 output side */
FMSTR_TSA_RO_VAR(g_u16PwmDiagM2SubNums, FMSTR_TSA_UINT16)    /* PWM Diag M2 subnums */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2PtrDutyA, FMSTR_TSA_SINT16)   /* PWM Diag M2 ptr duty A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2PtrDutyB, FMSTR_TSA_SINT16)   /* PWM Diag M2 ptr duty B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2PtrDutyC, FMSTR_TSA_SINT16)   /* PWM Diag M2 ptr duty C */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM2SetCalls, FMSTR_TSA_UINT32)   /* PWM Diag M2 set calls */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2SetDutyA, FMSTR_TSA_SINT16)   /* PWM Diag M2 set duty A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2SetDutyB, FMSTR_TSA_SINT16)   /* PWM Diag M2 set duty B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2SetDutyC, FMSTR_TSA_SINT16)   /* PWM Diag M2 set duty C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2CalcVal4A, FMSTR_TSA_SINT16)  /* PWM Diag M2 calc VAL4 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2CalcVal5A, FMSTR_TSA_SINT16)  /* PWM Diag M2 calc VAL5 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2CalcVal4B, FMSTR_TSA_SINT16)  /* PWM Diag M2 calc VAL4 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2CalcVal5B, FMSTR_TSA_SINT16)  /* PWM Diag M2 calc VAL5 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2CalcVal4C, FMSTR_TSA_SINT16)  /* PWM Diag M2 calc VAL4 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2CalcVal5C, FMSTR_TSA_SINT16)  /* PWM Diag M2 calc VAL5 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2RbVal4A, FMSTR_TSA_SINT16)    /* PWM Diag M2 readback VAL4 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2RbVal5A, FMSTR_TSA_SINT16)    /* PWM Diag M2 readback VAL5 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2RbVal4B, FMSTR_TSA_SINT16)    /* PWM Diag M2 readback VAL4 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2RbVal5B, FMSTR_TSA_SINT16)    /* PWM Diag M2 readback VAL5 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2RbVal4C, FMSTR_TSA_SINT16)    /* PWM Diag M2 readback VAL4 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM2RbVal5C, FMSTR_TSA_SINT16)    /* PWM Diag M2 readback VAL5 C */
#if DENGFOC_HAS_M3_PWM_DIAG
FMSTR_TSA_RO_VAR(g_u32PwmDiagM3PsUabcAddr, FMSTR_TSA_UINT32) /* PWM Diag M3 psUABC addr */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM3DutyAddr, FMSTR_TSA_UINT32)   /* PWM Diag M3 duty addr */
FMSTR_TSA_RO_VAR(g_u16PwmDiagM3OutputSide, FMSTR_TSA_UINT16) /* PWM Diag M3 output side */
FMSTR_TSA_RO_VAR(g_u16PwmDiagM3SubNums, FMSTR_TSA_UINT16)    /* PWM Diag M3 subnums */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3PtrDutyA, FMSTR_TSA_SINT16)   /* PWM Diag M3 ptr duty A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3PtrDutyB, FMSTR_TSA_SINT16)   /* PWM Diag M3 ptr duty B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3PtrDutyC, FMSTR_TSA_SINT16)   /* PWM Diag M3 ptr duty C */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM3SetCalls, FMSTR_TSA_UINT32)   /* PWM Diag M3 set calls */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3SetDutyA, FMSTR_TSA_SINT16)   /* PWM Diag M3 set duty A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3SetDutyB, FMSTR_TSA_SINT16)   /* PWM Diag M3 set duty B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3SetDutyC, FMSTR_TSA_SINT16)   /* PWM Diag M3 set duty C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3CalcVal4A, FMSTR_TSA_SINT16)  /* PWM Diag M3 calc VAL4 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3CalcVal5A, FMSTR_TSA_SINT16)  /* PWM Diag M3 calc VAL5 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3CalcVal4B, FMSTR_TSA_SINT16)  /* PWM Diag M3 calc VAL4 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3CalcVal5B, FMSTR_TSA_SINT16)  /* PWM Diag M3 calc VAL5 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3CalcVal4C, FMSTR_TSA_SINT16)  /* PWM Diag M3 calc VAL4 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3CalcVal5C, FMSTR_TSA_SINT16)  /* PWM Diag M3 calc VAL5 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3RbVal4A, FMSTR_TSA_SINT16)    /* PWM Diag M3 readback VAL4 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3RbVal5A, FMSTR_TSA_SINT16)    /* PWM Diag M3 readback VAL5 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3RbVal4B, FMSTR_TSA_SINT16)    /* PWM Diag M3 readback VAL4 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3RbVal5B, FMSTR_TSA_SINT16)    /* PWM Diag M3 readback VAL5 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3RbVal4C, FMSTR_TSA_SINT16)    /* PWM Diag M3 readback VAL4 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM3RbVal5C, FMSTR_TSA_SINT16)    /* PWM Diag M3 readback VAL5 C */
#endif
#if DENGFOC_HAS_M4_PWM_DIAG
FMSTR_TSA_RO_VAR(g_u32PwmDiagM4PsUabcAddr, FMSTR_TSA_UINT32) /* PWM Diag M4 psUABC addr */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM4DutyAddr, FMSTR_TSA_UINT32)   /* PWM Diag M4 duty addr */
FMSTR_TSA_RO_VAR(g_u16PwmDiagM4OutputSide, FMSTR_TSA_UINT16) /* PWM Diag M4 output side */
FMSTR_TSA_RO_VAR(g_u16PwmDiagM4SubNums, FMSTR_TSA_UINT16)    /* PWM Diag M4 subnums */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4PtrDutyA, FMSTR_TSA_SINT16)   /* PWM Diag M4 ptr duty A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4PtrDutyB, FMSTR_TSA_SINT16)   /* PWM Diag M4 ptr duty B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4PtrDutyC, FMSTR_TSA_SINT16)   /* PWM Diag M4 ptr duty C */
FMSTR_TSA_RO_VAR(g_u32PwmDiagM4SetCalls, FMSTR_TSA_UINT32)   /* PWM Diag M4 set calls */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4SetDutyA, FMSTR_TSA_SINT16)   /* PWM Diag M4 set duty A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4SetDutyB, FMSTR_TSA_SINT16)   /* PWM Diag M4 set duty B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4SetDutyC, FMSTR_TSA_SINT16)   /* PWM Diag M4 set duty C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4CalcVal4A, FMSTR_TSA_SINT16)  /* PWM Diag M4 calc VAL4 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4CalcVal5A, FMSTR_TSA_SINT16)  /* PWM Diag M4 calc VAL5 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4CalcVal4B, FMSTR_TSA_SINT16)  /* PWM Diag M4 calc VAL4 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4CalcVal5B, FMSTR_TSA_SINT16)  /* PWM Diag M4 calc VAL5 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4CalcVal4C, FMSTR_TSA_SINT16)  /* PWM Diag M4 calc VAL4 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4CalcVal5C, FMSTR_TSA_SINT16)  /* PWM Diag M4 calc VAL5 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4RbVal4A, FMSTR_TSA_SINT16)    /* PWM Diag M4 readback VAL4 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4RbVal5A, FMSTR_TSA_SINT16)    /* PWM Diag M4 readback VAL5 A */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4RbVal4B, FMSTR_TSA_SINT16)    /* PWM Diag M4 readback VAL4 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4RbVal5B, FMSTR_TSA_SINT16)    /* PWM Diag M4 readback VAL5 B */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4RbVal4C, FMSTR_TSA_SINT16)    /* PWM Diag M4 readback VAL4 C */
FMSTR_TSA_RO_VAR(g_i16PwmDiagM4RbVal5C, FMSTR_TSA_SINT16)    /* PWM Diag M4 readback VAL5 C */
#endif
FMSTR_TSA_TABLE_END()

#ifdef PMSM_SNSLESS
/*!
 * @brief M1 Global table with global variables used in TSA
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(M1_global_table)

/* global variables & control */
FMSTR_TSA_RW_VAR(g_bM1SwitchAppOnOff, FMSTR_TSA_UINT16) /* M1 Application Switch */
FMSTR_TSA_RW_VAR(g_sM1Ctrl.eState, FMSTR_TSA_UINT16)    /* M1 Application State */

/* global freemaster float variables */
FMSTR_TSA_RW_VAR(g_fltM1currentScale, FMSTR_TSA_FLOAT)         /* FMSTR_M1_currentScale */
FMSTR_TSA_RW_VAR(g_fltM1DCBvoltageScale, FMSTR_TSA_FLOAT)      /* FMSTR_M1_DCBvoltageScale */
FMSTR_TSA_RW_VAR(g_fltM1speedScale, FMSTR_TSA_FLOAT)           /* FMSTR_M1_speedScale */
FMSTR_TSA_RW_VAR(g_fltM1voltageScale, FMSTR_TSA_FLOAT)         /* FMSTR_M1_voltageScale */
FMSTR_TSA_RW_VAR(g_fltM1speedAngularScale, FMSTR_TSA_FLOAT)    /* FMSTR_M1_speedAngularScale */
FMSTR_TSA_RW_VAR(g_fltM1speedMechanicalScale, FMSTR_TSA_FLOAT) /* FMSTR_M1_speedMechanicalScale */

FMSTR_TSA_RW_VAR(g_eM1StateRun, FMSTR_TSA_UINT16) /* M1 State Run */

FMSTR_TSA_RW_VAR(g_sM1Drive.ui16TimeFullSpeedFreeWheel, FMSTR_TSA_UINT16)       /* M1 Free-wheel time count number */
FMSTR_TSA_RW_VAR(g_sM1Drive.ui16TimeCalibration, FMSTR_TSA_UINT16)              /* M1 Calibration time count number */
FMSTR_TSA_RW_VAR(g_sM1Drive.ui16TimeFaultRelease, FMSTR_TSA_UINT16)             /* M1 Fault time count number */

FMSTR_TSA_TABLE_END()
#endif

#if DENGFOC_MOTOR_MODE_HAS_M2
/*!
 * @brief M2 Global table with global variables used in TSA
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(M2_global_table)

/* global variables & control */
FMSTR_TSA_RW_VAR(g_bM2SwitchAppOnOff, FMSTR_TSA_UINT16) /* M2 Application Switch */
FMSTR_TSA_RW_VAR(g_sM2Ctrl.eState, FMSTR_TSA_UINT16)    /* M2 Application State */

/* global freemaster float variables */
FMSTR_TSA_RW_VAR(g_fltM2currentScale, FMSTR_TSA_FLOAT)         /* FMSTR_M2_currentScale */
FMSTR_TSA_RW_VAR(g_fltM2DCBvoltageScale, FMSTR_TSA_FLOAT)      /* FMSTR_M2_DCBvoltageScale */
FMSTR_TSA_RW_VAR(g_fltM2speedScale, FMSTR_TSA_FLOAT)           /* FMSTR_M2_speedScale */
FMSTR_TSA_RW_VAR(g_fltM2voltageScale, FMSTR_TSA_FLOAT)         /* FMSTR_M2_voltageScale */
FMSTR_TSA_RW_VAR(g_fltM2speedAngularScale, FMSTR_TSA_FLOAT)    /* FMSTR_M2_speedAngularScale */
FMSTR_TSA_RW_VAR(g_fltM2speedMechanicalScale, FMSTR_TSA_FLOAT) /* FMSTR_M2_speedMechanicalScale */

FMSTR_TSA_RW_VAR(g_eM2StateRun, FMSTR_TSA_UINT16) /* M2 State Run */

FMSTR_TSA_RW_VAR(g_sM2Drive.ui16TimeFullSpeedFreeWheel, FMSTR_TSA_UINT16)       /* M2 Free-wheel time count number */
FMSTR_TSA_RW_VAR(g_sM2Drive.ui16TimeCalibration, FMSTR_TSA_UINT16)              /* M2 Calibration time count number */
FMSTR_TSA_RW_VAR(g_sM2Drive.ui16TimeFaultRelease, FMSTR_TSA_UINT16)             /* M2 Fault time count number */

FMSTR_TSA_TABLE_END()
#endif

#if DENGFOC_MOTOR_MODE_HAS_M3
/*!
 * @brief M3 Global table with global variables used in TSA
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(M3_global_table)

/* global variables & control */
FMSTR_TSA_RW_VAR(g_bM3SwitchAppOnOff, FMSTR_TSA_UINT16) /* M3 Application Switch */
FMSTR_TSA_RW_VAR(g_sM3Ctrl.eState, FMSTR_TSA_UINT16)    /* M3 Application State */

/* global freemaster float variables */
FMSTR_TSA_RW_VAR(g_fltM3currentScale, FMSTR_TSA_FLOAT)         /* FMSTR_M3_currentScale */
FMSTR_TSA_RW_VAR(g_fltM3DCBvoltageScale, FMSTR_TSA_FLOAT)      /* FMSTR_M3_DCBvoltageScale */
FMSTR_TSA_RW_VAR(g_fltM3speedScale, FMSTR_TSA_FLOAT)           /* FMSTR_M3_speedScale */
FMSTR_TSA_RW_VAR(g_fltM3voltageScale, FMSTR_TSA_FLOAT)         /* FMSTR_M3_voltageScale */
FMSTR_TSA_RW_VAR(g_fltM3speedAngularScale, FMSTR_TSA_FLOAT)    /* FMSTR_M3_speedAngularScale */
FMSTR_TSA_RW_VAR(g_fltM3speedMechanicalScale, FMSTR_TSA_FLOAT) /* FMSTR_M3_speedMechanicalScale */

FMSTR_TSA_RW_VAR(g_eM3StateRun, FMSTR_TSA_UINT16) /* M3 State Run */

FMSTR_TSA_RW_VAR(g_sM3Drive.ui16TimeFullSpeedFreeWheel, FMSTR_TSA_UINT16)       /* M3 Free-wheel time count number */
FMSTR_TSA_RW_VAR(g_sM3Drive.ui16TimeCalibration, FMSTR_TSA_UINT16)              /* M3 Calibration time count number */
FMSTR_TSA_RW_VAR(g_sM3Drive.ui16TimeFaultRelease, FMSTR_TSA_UINT16)             /* M3 Fault time count number */

FMSTR_TSA_TABLE_END()
#endif


#if DENGFOC_MOTOR_MODE_HAS_M4
/*!
 * @brief M4 Global table with global variables used in TSA
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(M4_global_table)

/* global variables & control */
FMSTR_TSA_RW_VAR(g_bM4SwitchAppOnOff, FMSTR_TSA_UINT16) /* M4 Application Switch */
FMSTR_TSA_RW_VAR(g_sM4Ctrl.eState, FMSTR_TSA_UINT16)    /* M4 Application State */

/* global freemaster float variables */
FMSTR_TSA_RW_VAR(g_fltM4currentScale, FMSTR_TSA_FLOAT)         /* FMSTR_M4_currentScale */
FMSTR_TSA_RW_VAR(g_fltM4DCBvoltageScale, FMSTR_TSA_FLOAT)      /* FMSTR_M4_DCBvoltageScale */
FMSTR_TSA_RW_VAR(g_fltM4speedScale, FMSTR_TSA_FLOAT)           /* FMSTR_M4_speedScale */
FMSTR_TSA_RW_VAR(g_fltM4voltageScale, FMSTR_TSA_FLOAT)         /* FMSTR_M4_voltageScale */
FMSTR_TSA_RW_VAR(g_fltM4speedAngularScale, FMSTR_TSA_FLOAT)    /* FMSTR_M4_speedAngularScale */
FMSTR_TSA_RW_VAR(g_fltM4speedMechanicalScale, FMSTR_TSA_FLOAT) /* FMSTR_M4_speedMechanicalScale */

FMSTR_TSA_RW_VAR(g_eM4StateRun, FMSTR_TSA_UINT16) /* M4 State Run */

FMSTR_TSA_RW_VAR(g_sM4Drive.ui16TimeFullSpeedFreeWheel, FMSTR_TSA_UINT16)       /* M4 Free-wheel time count number */
FMSTR_TSA_RW_VAR(g_sM4Drive.ui16TimeCalibration, FMSTR_TSA_UINT16)              /* M4 Calibration time count number */
FMSTR_TSA_RW_VAR(g_sM4Drive.ui16TimeFaultRelease, FMSTR_TSA_UINT16)             /* M4 Fault time count number */

FMSTR_TSA_TABLE_END()
#endif


#ifdef MC_EXAMPLE
/*!
 * @brief Structure used in FM to get required ID's
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(sAppIdFM_table)

/* Board ID structure definition */
FMSTR_TSA_RW_MEM(g_sAppIdFM.cUserPath1, FMSTR_TSA_UINT8, &g_sAppIdFM.cUserPath1[0], 90)         /* User Path 1 */
FMSTR_TSA_RW_MEM(g_sAppIdFM.cUserPath2, FMSTR_TSA_UINT8, &g_sAppIdFM.cUserPath2[0], 90)         /* User Path 2 */
FMSTR_TSA_RO_MEM(g_sAppIdFM.cBoardID, FMSTR_TSA_UINT8, &g_sAppIdFM.cBoardID[0], 20)             /* Board ID */
FMSTR_TSA_RO_MEM(g_sAppIdFM.cExampleID, FMSTR_TSA_UINT8, &g_sAppIdFM.cExampleID[0], 30)         /* Example ID */
FMSTR_TSA_RO_MEM(g_sAppIdFM.cAppVer, FMSTR_TSA_UINT8, &g_sAppIdFM.cAppVer[0], 5)
FMSTR_TSA_RO_VAR(g_sAppIdFM.ui16FeatureSet, FMSTR_TSA_UINT16)

FMSTR_TSA_TABLE_END()
#endif

#ifdef MID_EN
/*!
 * @brief MID 2.0 table structure
 *
 * @param None
 *
 * @return None
 */
/* MID TSA table */
FMSTR_TSA_TABLE_BEGIN(gsMid_table)

/* Measurement control from application */
FMSTR_TSA_RW_VAR(eUserMIDMeasType,       FMSTR_TSA_UINT16)
FMSTR_TSA_RO_VAR(ui32UserMIDStartResult, FMSTR_TSA_UINT32)

/* The measurement configuration setup. */
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltKeIdReqOpenLoop,    FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltKeFreqElReq,        FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltPpIdReqOpenLoop,    FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltPpFreqElReq,        FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechKt,             FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechIqStartup,      FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechMergingCoeff,   FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechIqAccelerate,   FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechIqDecelerate,   FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechSpeedThrsAccel, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechSpeedThrsDecel, FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMeasConfig.fltMechSpeedThrsInteg, FMSTR_TSA_FLOAT)

/* MID Status */
FMSTR_TSA_RW_VAR(sUserMIDStatus.eMIDState,        FMSTR_TSA_UINT16)
FMSTR_TSA_RW_VAR(sUserMIDStatus.ui32FinishedMeas, FMSTR_TSA_UINT32)
FMSTR_TSA_RW_VAR(sUserMIDStatus.ui16FaultMID,     FMSTR_TSA_UINT32)
FMSTR_TSA_RW_VAR(sUserMIDStatus.ui16WarnMID,      FMSTR_TSA_UINT32)
FMSTR_TSA_RW_VAR(sUserMIDStatus.fltSpeedAngScale, FMSTR_TSA_FLOAT)

/* MID Config result */
FMSTR_TSA_RW_VAR(ui16MeasConfigResult,        FMSTR_TSA_UINT16)

/* MID known motor parameters. */
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.fltRs,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.fltLd,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.fltLq,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.fltKe,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.fltJ,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.fltB,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsKnown.ui32Pp,  FMSTR_TSA_UINT32)

/* MID measured and/or known motor parameters. */
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.fltRs,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.fltLd,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.fltLq,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.fltKe,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.fltJ,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.fltB,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(sUserMIDMotorParamsMeas.ui32Pp,  FMSTR_TSA_UINT32)

/* MID external and estimated position */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.f16PosElEst,    FMSTR_TSA_FRAC16)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.f16PosElExt,    FMSTR_TSA_FRAC16)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.fltSpeedElEst,  FMSTR_TSA_FLOAT)

/* FOC signals */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIDQ.fltD,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIDQ.fltQ,  FMSTR_TSA_FLOAT)

/* Bemf observer parameters */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltIGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltUGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltEGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltWIGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain,  FMSTR_TSA_FLOAT)

/* Tracking observer */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sTo.fltPGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sTo.fltIGain,  FMSTR_TSA_FLOAT)
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sTo.fltThGain,  FMSTR_TSA_FLOAT)

/* global freemaster float variables */
FMSTR_TSA_RW_VAR(g_fltMIDcurrentScale, FMSTR_TSA_FLOAT)         /* FMSTR_MID_currentScale */
FMSTR_TSA_RW_VAR(g_fltMIDDCBvoltageScale, FMSTR_TSA_FLOAT)      /* FMSTR_MID_DCBvoltageScale */
FMSTR_TSA_RW_VAR(g_fltMIDspeedScale, FMSTR_TSA_FLOAT)           /* FMSTR_MID_speedScale */
FMSTR_TSA_RW_VAR(g_fltMIDvoltageScale, FMSTR_TSA_FLOAT)         /* FMSTR_MID_voltageScale */
FMSTR_TSA_RW_VAR(g_fltMIDspeedAngularScale, FMSTR_TSA_FLOAT)    /* FMSTR_MID_speedAngularScale */

FMSTR_TSA_RW_VAR(g_sMidDrive.ui16TimeCalibration, FMSTR_TSA_UINT16)              /* MID Calibration time count number */

/* sFocPMSM.sIdPiParams definitions */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIdPiParams.fltIGain, FMSTR_TSA_FLOAT) /* MID Id Ki Gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIdPiParams.fltPGain, FMSTR_TSA_FLOAT) /* MID Id Kp Gain */

/* sFocPMSM.sIqPiParams definitions */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIqPiParams.fltIGain, FMSTR_TSA_FLOAT) /* MID Iq Ki Gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIqPiParams.fltPGain, FMSTR_TSA_FLOAT) /* MID Iq Kp Gain */

/* sFocPMSM.sBemfObsrv definitions */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltEGain, FMSTR_TSA_FLOAT)       /* MID Obsrv E gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltIGain, FMSTR_TSA_FLOAT)       /* MID Obsrv I gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain, FMSTR_TSA_FLOAT) /* MID Obsrv Ki gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain, FMSTR_TSA_FLOAT) /* MID Obsrv Kp gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltUGain, FMSTR_TSA_FLOAT)       /* MID Obsrv U gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sBemfObsrv.fltWIGain, FMSTR_TSA_FLOAT)      /* MID Obsrv WI gain */

/* sFocPMSM.sTo definitions */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sTo.fltIGain, FMSTR_TSA_FLOAT)  /* MID Obsrv To Ki gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sTo.fltPGain, FMSTR_TSA_FLOAT)  /* MID Obsrv To Kp gain */
FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sTo.fltThGain, FMSTR_TSA_FLOAT) /* MID Obsrv To Theta gain */

FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.fltDutyCycleLimit, FMSTR_TSA_FLOAT) /* MID Current Loop Limit */

FMSTR_TSA_TABLE_END()

/* AP identification variables */
/*!
* @brief AP MID table structure
*
* @param None
*
* @return None
*/
/* MID_AP TSA table */
FMSTR_TSA_TABLE_BEGIN(estimRL_table)

   FMSTR_TSA_RW_VAR(g_sEstimRLCtrlRun.fltIDcDReq, FMSTR_TSA_FLOAT)                     /* MID AP manual - Required DC current in d-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLCtrlRun.fltIDcQReq, FMSTR_TSA_FLOAT)                     /* MID AP manual - Required DC current in q-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLCtrlRun.fltIAcReq, FMSTR_TSA_FLOAT)                      /* MID AP manual - Required AC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLCtrlRun.u16FAc, FMSTR_TSA_UINT16)                        /* MID AP manual - Required frequency of AC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLCtrlRun.u8LdqSwitch, FMSTR_TSA_UINT8)                    /* MID AP manual - Swicth between Ld/Lq */
   FMSTR_TSA_RW_VAR(u8ModeEstimRL, FMSTR_TSA_UINT8)                                    /* MID AP - Selected mode */

   FMSTR_TSA_RW_VAR(fltIDcPlot , FMSTR_TSA_FLOAT)                                      /* MID AP identification  - plot DC current */
   FMSTR_TSA_RW_VAR(fltLdPlot, FMSTR_TSA_FLOAT)                                        /* MID AP identification  - plot inductance in d-axis */
   FMSTR_TSA_RW_VAR(fltLqPlot, FMSTR_TSA_FLOAT)                                        /* MID AP identification  - plot inductance in q-axis */

   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltIDcDReq, FMSTR_TSA_FLOAT)          /* MID AP - Required DC current in d-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltIDcD, FMSTR_TSA_FLOAT)             /* MID AP - DC current in d-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltIDcQReq, FMSTR_TSA_FLOAT)          /* MID AP - Required DC current in q-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltIDcQ, FMSTR_TSA_FLOAT)             /* MID AP - DC current in q-axis */

   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltIAcReq, FMSTR_TSA_FLOAT)           /* MID AP - Required AC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.pIDQAcFilt.fltD, FMSTR_TSA_FLOAT)     /* MID AP - Filtered d-part of the estimated AC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.pIDQAcFilt.fltQ, FMSTR_TSA_FLOAT)     /* MID AP - Filtered q-part of the estimated AC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltUDcDAcc, FMSTR_TSA_FLOAT)          /* MID AP - DC voltage integrator in d-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.pInnerState.fltUDcQAcc, FMSTR_TSA_FLOAT)          /* MID AP - DC voltage integrator in q-axis */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.fltLd, FMSTR_TSA_FLOAT)                           /* MID AP - estimated d-axis inductance */
   FMSTR_TSA_RW_VAR(g_sEstimRLStruct.fltLq, FMSTR_TSA_FLOAT)                           /* MID AP - estimated q-axis inductance  */

   FMSTR_TSA_RW_VAR(g_sEstimRLInitFMSTR.fltIDcNom, FMSTR_TSA_FLOAT)                    /* MID AP - Nominal DC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLInitFMSTR.fltIDcPosMax, FMSTR_TSA_FLOAT)                 /* MID AP - Maximum positive DC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLInitFMSTR.fltIDcNegMax, FMSTR_TSA_FLOAT)                 /* MID AP - Maximum negative DC current */
   FMSTR_TSA_RW_VAR(g_sEstimRLInitFMSTR.fltIDcLd, FMSTR_TSA_FLOAT)                     /* MID AP - Current used for Ld measurement */
   FMSTR_TSA_RW_VAR(g_sEstimRLInitFMSTR.fltIDcLq, FMSTR_TSA_FLOAT)                     /* MID AP - Current used for Lq measurement */
FMSTR_TSA_TABLE_END()

/*!
 * @brief g_sMidDrive table structure
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsMidDrive_table)

  /* gsM1Drive structure definition */
  FMSTR_TSA_RW_VAR(g_sMidDrive.bFaultClearMan, FMSTR_TSA_UINT16)       /* MC MID Fault Clear */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultIdCaptured, FMSTR_TSA_UINT16)     /* MC MID Captured Fault */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultIdPending, FMSTR_TSA_UINT16)      /* MC MID Pending Fault */

  /* sFaultThresholds definitions */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltUqBemf, FMSTR_TSA_FLOAT)      /* MC MID Fault Threshold BemfBlocked */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltUDcBusOver, FMSTR_TSA_FLOAT)  /* MC MID Fault Threshold DcBusOver */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltUDcBusTrip, FMSTR_TSA_FLOAT)  /* MC MID Fault Threshold DcBusTrip */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltUDcBusUnder, FMSTR_TSA_FLOAT) /* MC MID Fault Threshold DcBusUnder */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltSpeedMin, FMSTR_TSA_FLOAT)    /* MC MID Fault Threshold SpeedMin */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltSpeedNom, FMSTR_TSA_FLOAT)    /* MC MID Fault Threshold SpeedNom */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFaultThresholds.fltSpeedOver, FMSTR_TSA_FLOAT)   /* MC MID Fault Threshold SpeedOver */

  FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.fltUDcBusFilt, FMSTR_TSA_FLOAT)           /* MC MID DCB Voltage Filtered */

  /* sFocPMSM.sIABC definitions */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIABC.fltA, FMSTR_TSA_FLOAT)              /* MC MID Phase Current A */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIABC.fltB, FMSTR_TSA_FLOAT)              /* MC MID Phase Current B */
  FMSTR_TSA_RW_VAR(g_sMidDrive.sFocPMSM.sIABC.fltC, FMSTR_TSA_FLOAT)              /* MC MID Phase Current C */

FMSTR_TSA_TABLE_END()

#endif          /* MID_EN */

#ifdef MC_EXAMPLE
/*!
 * @brief Table for control switching between M1 and MID
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsM1MidSwitch_table)

FMSTR_TSA_RW_VAR(g_sSpinMidSwitch.bCmdRunM1, FMSTR_TSA_UINT16)            /* Request to run M1 */
FMSTR_TSA_RW_VAR(g_sSpinMidSwitch.bCmdRunMid, FMSTR_TSA_UINT16)           /* Request to run MID */
FMSTR_TSA_RW_VAR(g_sSpinMidSwitch.eAppState, FMSTR_TSA_UINT16)            /* MID/Spin or transition between them */
FMSTR_TSA_RW_VAR(g_sSpinMidSwitch.sFaultCtrlM1_Mid, FMSTR_TSA_UINT16)

FMSTR_TSA_TABLE_END()
#endif


#if ENABLE_FLASH_PARAM_UPDATE
/*!
 * @brief Table for control updating parameters in the flash
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_BEGIN(gsM1FlashCfgUpdate)

FMSTR_TSA_RW_VAR(g_sM1FlashCtrl.ui32CfgIndex, FMSTR_TSA_UINT32)         /* Flash configuration index */
FMSTR_TSA_RW_VAR(g_sM1FlashCtrl.bStart, FMSTR_TSA_UINT16)               /* Flash operation start */
FMSTR_TSA_RW_VAR(g_sM1FlashCtrl.eOperation, FMSTR_TSA_UINT16)           /* Flash operation select */
FMSTR_TSA_RW_VAR(g_sM1FlashCtrl.eStatus, FMSTR_TSA_UINT16)              /* Flash operation status */

FMSTR_TSA_RW_VAR(g_sFlashDrv.ui32FlashErr, FMSTR_TSA_UINT32)            /* Flash Error Captured */
FMSTR_TSA_RW_VAR(g_sFlashDrv.ui32ConfigAvailable, FMSTR_TSA_UINT32)     /* Flash configuration available */
FMSTR_TSA_RW_MEM(g_sFlashDrv.cDescription, FMSTR_TSA_UINT8, &g_sFlashDrv.cDescription[0], CFG_USER_DESCRIPTION_LENGTH)         /* Flash configuration description */

FMSTR_TSA_TABLE_END()
#endif


/*!
 * @brief TSA Table list required if TSA macro is enabled
 *
 * @param None
 *
 * @return None
 */
FMSTR_TSA_TABLE_LIST_BEGIN()
#ifdef MC_EXAMPLE
  FMSTR_TSA_TABLE(sAppIdFM_table)
  FMSTR_TSA_TABLE(gsM1MidSwitch_table)
#endif
FMSTR_TSA_TABLE(global_table)
FMSTR_TSA_TABLE(cpu_load_table)

#ifdef PMSM_SNSLESS
FMSTR_TSA_TABLE(M1_global_table)
FMSTR_TSA_TABLE(gsM1Drive_table)
#endif

#if DENGFOC_MOTOR_MODE_HAS_M2
FMSTR_TSA_TABLE(M2_global_table)
FMSTR_TSA_TABLE(gsM2Drive_table)
#endif

#if DENGFOC_MOTOR_MODE_HAS_M3
FMSTR_TSA_TABLE(M3_global_table)
FMSTR_TSA_TABLE(gsM3Drive_table)
#endif

#if DENGFOC_MOTOR_MODE_HAS_M4
FMSTR_TSA_TABLE(M4_global_table)
FMSTR_TSA_TABLE(gsM4Drive_table)
#endif

#ifdef PMSM_SNSLESS_ENC
FMSTR_TSA_TABLE(gsM1PoSpeSensor_table)
#if DENGFOC_MOTOR_MODE_HAS_M2
FMSTR_TSA_TABLE(gsM2Enc_table)
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
FMSTR_TSA_TABLE(gsM3Enc_table)
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
FMSTR_TSA_TABLE(gsM4Enc_table)
#endif
#endif

#ifdef MID_EN
FMSTR_TSA_TABLE(gsMid_table)
FMSTR_TSA_TABLE(estimRL_table)
FMSTR_TSA_TABLE(gsMidDrive_table)
#endif

#if ENABLE_FLASH_PARAM_UPDATE
FMSTR_TSA_TABLE(gsM1FlashCfgUpdate)
#endif

FMSTR_TSA_TABLE_LIST_END()

