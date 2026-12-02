/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2024, 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "mc_periph_init.h"
#include "peripherals.h"
#include "board.h"
#include "fsl_reset.h"

/*******************************************************************************
 * Typedef
 ******************************************************************************/

/*******************************************************************************
 * Prototypes
 ******************************************************************************/
static void InitADC(void);
static status_t InitAndCalibrateADC(ADC_Type *base, const lpadc_config_t *config);
static status_t InitAndCalibrateADCWithRetry(ADC_Type *base, const lpadc_config_t *config, reset_ip_name_t reset);
static void HaltOnAdcCalibrationFailure(void);
static void InitPWM(void);
#if DENGFOC_BOARD_PAIR_IS_4M
static void InitPwmMirrorBlock(PWM_Type *PWMBase);
#endif
static void InitINPUTMUX(void);
static void InitClock(void);
static void InitCTIMER(void);

#if M1_FAULT_ENABLE
    static void InitCMP(void);
#endif /* M1_FAULT_ENABLE */


/*******************************************************************************
 * Constants
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/

/* Configuration structure for 3-phase PWM mc driver */
mcdrv_pwm3ph_pwma_t g_sM1Pwm3ph;
mcdrv_pwm3ph_pwma_t g_sM2Pwm3ph;
mcdrv_pwm3ph_pwma_t g_sM3Pwm3ph;
mcdrv_pwm3ph_pwma_t g_sM4Pwm3ph;
#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
mcdrv_pwm3ph_pwma_t g_sM1Pwm3phMirror;
mcdrv_pwm3ph_pwma_t g_sM2Pwm3phMirror;
#endif

/* Structure for current and voltage measurement*/
mcdrv_adc_t g_sM1Curr3phDcBus;
mcdrv_adc_t g_sM2Curr3phDcBus;
mcdrv_adc_t g_sM3Curr3phDcBus;
mcdrv_adc_t g_sM4Curr3phDcBus;

/* Clock setup structure */
clock_setup_t g_sClockSetup;

/* Read-only copies of the flash access path configuration.
 *
 * SYSCON->NVM_CTRL and SYSCON->LPCAC_CTRL are copied in MCDRV_Init_M1(). The
 * application does not change FLASH_STALL_EN, DIS_LPCAC_WTBF or
 * LIM_LPCAC_WTBF, so the Before and After copies are identical. These
 * FreeMASTER diagnostics show the configuration after SystemInit(), not the
 * hardware reset values. They have no effect on control.
 *
 * NVM_CTRL   bit 0  = DIS_FLASH_SPEC   (0 = flash speculation enabled)
 * NVM_CTRL   bit 10 = FLASH_STALL_EN   (0 = no stall on flash busy)
 * LPCAC_CTRL bit 0  = DIS_LPCAC        (0 = cache enabled)
 * LPCAC_CTRL bit 4  = DIS_LPCAC_WTBF   (0 = write through buffer enabled)
 * LPCAC_CTRL bit 5  = LIM_LPCAC_WTBF   (0 = buffer on bufferable transactions)
 * LPCAC_CTRL bit 8  = LPCAC_MEM_REQ    (1 = RAMX1 granted to the cache)
 */
volatile uint32_t g_ui32DbgNvmCtrlBefore;
volatile uint32_t g_ui32DbgNvmCtrlAfter;
volatile uint32_t g_ui32DbgLpcacCtrlBefore;
volatile uint32_t g_ui32DbgLpcacCtrlAfter;

/* Encoder driver objects, referenced by the state machines but not used in sensorless control */
mcdrv_eqd_enc_t g_sM1Enc;
mcdrv_eqd_enc_t g_sM2Enc;
mcdrv_eqd_enc_t g_sM3Enc;
mcdrv_eqd_enc_t g_sM4Enc;

/*******************************************************************************
 * Code
 ******************************************************************************/

/*!
 * @brief   void MCDRV_Init_M1(void)
 *           - Motor control driver main initialization
 *           - Calls initialization functions of peripherals required for motor
 *             control functionality
 *
 * @param   void
 *
 * @return  none
 */
void MCDRV_Init_M1(void)
{
    /* Init application clock dependent variables */
    InitClock();

    /* Flash access path configuration.
     *
     * The LPCAC code cache and flash speculation are enabled once, early, by
     * SystemInit() in device/system_MCXA366.c:
     *
     *     SYSCON->LPCAC_CTRL |=  SYSCON_LPCAC_CTRL_LPCAC_MEM_REQ_MASK;
     *     SYSCON->LPCAC_CTRL &= ~SYSCON_LPCAC_CTRL_DIS_LPCAC_MASK;
     *     SYSCON->NVM_CTRL   &= ~SYSCON_NVM_CTRL_DIS_FLASH_SPEC_MASK;
     *
     * so instruction fetch already goes through the cache with speculation on.
    * This function does not change FLASH_STALL_EN, DIS_LPCAC_WTBF or
    * LIM_LPCAC_WTBF.
     *
     * Do not add a second LPCAC enable sequence here: LPCAC_MEM_REQ is
     * write-one-lock-until-reset, and rewriting the LPCAC control bits while
     * the motors run can disturb the control timing.
     *
     * The four g_ui32Dbg* variables make the register contents readable over
     * FreeMASTER (see the variable definitions above). */
    g_ui32DbgNvmCtrlBefore = SYSCON->NVM_CTRL;
    g_ui32DbgLpcacCtrlBefore = SYSCON->LPCAC_CTRL;

    g_ui32DbgNvmCtrlAfter = SYSCON->NVM_CTRL;
    g_ui32DbgLpcacCtrlAfter = SYSCON->LPCAC_CTRL;


    /* Init ADC */
    InitADC();

    /* 6-channel PWM peripheral init */
    InitPWM();

    /* Init INPUTMUX */
    InitINPUTMUX();

    /* Slow loop timer init */
    InitCTIMER();

#if M1_FAULT_ENABLE
    /* Comparator CMP */
    InitCMP();
#endif /* M1_FAULT_ENABLE */

}

/*!
 * @brief      Core, bus, flash clock setup
 *
 * @param      void
 *
 * @return     none
 */
void InitClock(void)
{
    uint32_t ui32CyclesNumber = 0U;

    /* The following peripherals use SYSTEM_CLK as APB/IPS clock: FlexPWM0/1, ADC0~3 */
    g_sClockSetup.ui32FastPeripheralClock = CLOCK_GetFreq(kCLOCK_CoreSysClk);
    g_sClockSetup.ui32CpuFrequency = CLOCK_GetFreq(kCLOCK_CoreSysClk);

    /* Parameters for motor M1 */
    g_sClockSetup.ui16M1PwmFreq   = M1_PWM_FREQ; /* 16 kHz */
    g_sClockSetup.ui16M1PwmModulo = (g_sClockSetup.ui32FastPeripheralClock) / g_sClockSetup.ui16M1PwmFreq;
    ui32CyclesNumber = ((M1_PWM_DEADTIME * (g_sClockSetup.ui32FastPeripheralClock / 1000000U)) / 1000U);
    g_sClockSetup.ui16M1PwmDeadTime   = ui32CyclesNumber;
    g_sClockSetup.ui16M1SpeedLoopFreq = M1_SPEED_LOOP_FREQ; /* 1kHz */
    g_sClockSetup.ui16M2SpeedLoopFreq = M1_SPEED_LOOP_FREQ;
    g_sClockSetup.ui16M3SpeedLoopFreq = M1_SPEED_LOOP_FREQ;
    g_sClockSetup.ui16M4SpeedLoopFreq = M1_SPEED_LOOP_FREQ;

}


/*!
 * @brief   void InitPWM(void)
 *           - Initialization of the selected eFlexPWM peripheral
 *           - 3-phase center-aligned PWM
 *
 * @param   void
 *
 * @return  none
 */
static void InitPWM(void)
{
#if DENGFOC_BOARD_PAIR_USES_M1_M2
    /* Enable eFlexPWM0 clocks for hardware M1/M2. */
    CLOCK_EnableClock(kCLOCK_GateFLEXPWM0);
    CLOCK_EnableClock(kCLOCK_GatePWM0SM0);
    CLOCK_EnableClock(kCLOCK_GatePWM0SM1);
    CLOCK_EnableClock(kCLOCK_GatePWM0SM2);

    RESET_PeripheralReset(kFLEXPWM0_RST_SHIFT_RSTn);

    SYSCON->PWM0SUBCTL |= SYSCON_PWM0SUBCTL_CLK0_EN_MASK |
                          SYSCON_PWM0SUBCTL_CLK1_EN_MASK |
                          SYSCON_PWM0SUBCTL_CLK2_EN_MASK;

#if DENGFOC_BOARD_PAIR_IS_4M
    CLOCK_EnableClock(kCLOCK_GateFLEXPWM1);
    CLOCK_EnableClock(kCLOCK_GatePWM1SM0);
    CLOCK_EnableClock(kCLOCK_GatePWM1SM1);
    CLOCK_EnableClock(kCLOCK_GatePWM1SM2);

    RESET_PeripheralReset(kFLEXPWM1_RST_SHIFT_RSTn);

    SYSCON->PWM1SUBCTL |= SYSCON_PWM1SUBCTL_CLK0_EN_MASK |
                          SYSCON_PWM1SUBCTL_CLK1_EN_MASK |
                          SYSCON_PWM1SUBCTL_CLK2_EN_MASK;
#endif

    PWM_Type *PWMBase = (PWM_Type *)FLEXPWM0;
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_M3_M4)
    /* Enable eFlexPWM1 clocks for hardware M3/M4. */
    CLOCK_EnableClock(kCLOCK_GateFLEXPWM1);
    CLOCK_EnableClock(kCLOCK_GatePWM1SM0);
    CLOCK_EnableClock(kCLOCK_GatePWM1SM1);
    CLOCK_EnableClock(kCLOCK_GatePWM1SM2);

    RESET_PeripheralReset(kFLEXPWM1_RST_SHIFT_RSTn);

    SYSCON->PWM1SUBCTL |= SYSCON_PWM1SUBCTL_CLK0_EN_MASK |
                          SYSCON_PWM1SUBCTL_CLK1_EN_MASK |
                          SYSCON_PWM1SUBCTL_CLK2_EN_MASK;

    PWM_Type *PWMBase = (PWM_Type *)FLEXPWM1;
#else
#error "Unsupported DENGFOC_BOARD_MOTOR_PAIR PWM selection"
#endif

    /* Full cycle reload */
    PWMBase->SM[0].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_FULL_MASK;

    /* Value register initial values, duty cycle 50% */
    PWMBase->SM[0].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));
    PWMBase->SM[1].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));
    PWMBase->SM[2].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));

    PWMBase->SM[0].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[1].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[2].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));

    PWMBase->SM[0].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));
    PWMBase->SM[1].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));
    PWMBase->SM[2].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));

    PWMBase->SM[0].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[1].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[2].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));

    PWMBase->SM[0].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[1].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[2].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));

    /* VAL4/VAL5 are the compare registers of the PWM_B output. Each submodule
     * runs in independent mode: PWM_A (VAL2/VAL3) drives one motor and PWM_B
     * (VAL4/VAL5) drives the other (see ui16PwmOutputSide in
     * mcdrv_pwm3ph_epwm.c). The values written here are the 50% start-up duty
     * of the PWM_B motor. VAL4/VAL5 are not used as an ADC trigger source; the
     * ADC trigger is VAL1 -> OUT_TRIG1 (see TCTRL below). */
    PWMBase->SM[0].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));

    PWMBase->SM[0].VAL5 = PWM_VAL5_VAL5((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[1].VAL5 = PWM_VAL5_VAL5((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[2].VAL5 = PWM_VAL5_VAL5((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));

    /* ADC synchronization trigger. OUT_TRIG_EN bit1 selects VAL1 as the source
     * of PWM_OUT_TRIG1 (per RM SMnTCTRL[OUT_TRIG_EN]: even VALn -> OUT_TRIG0,
     * odd VALn -> OUT_TRIG1). VAL1 = counter top = the PWM period boundary.
     * The PWM is center-aligned, so this is the center of the low-side on-time,
     * as far as possible from the switching edges. The V3pro measures the
    * phase currents with in-line shunts (0.01 ohm + INA240A2). These are
    * point samples, not a measured average over the PWM period. INPUTMUX
     * routes PWM0_SM0_OUT_TRIG1 to ADC0.trig0 and ADC1.trig0; TRGFRQ=1 fires the
     * trigger every PWM period. The trigger leads the counted VAL1 edge by the
     * usual 2-3 IPBus clocks of the eFlexPWM output-trigger logic. */
    PWMBase->SM[0].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 1) | PWM_TCTRL_TRGFRQ(1);

    /* Dead-time registers. They have no effect in independent mode (INDEP = 1
     * below); the dead time is inserted by the FD6287 gate driver on the V3pro
     * board. See M1_PWM_DEADTIME in mc_periph_init.h. */
    PWMBase->SM[0].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[1].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[2].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[0].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[1].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[2].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);

    /* Fault inputs are not used: the comparator fault path is disconnected (M1_FAULT_ENABLE = 0). */
    PWMBase->SM[0].DISMAP[0] = 0x0000U;
    PWMBase->SM[1].DISMAP[0] = 0x0000U;
    PWMBase->SM[2].DISMAP[0] = 0x0000U;

    /* Modules one and two gets clock from module zero */
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);

    /* Master reload active for modules one and two */
    PWMBase->SM[1].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
    PWMBase->SM[2].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;

    /* Master reload is generated every one opportunity */
    PWMBase->SM[0].CTRL = (PWMBase->SM[0].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(M1_FOC_FREQ_VS_PWM_FREQ - 1);

    /* Master sync active for modules one and two */
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);

    PWMBase->SM[0].CTRL2 |= PWM_CTRL2_INDEP_MASK;
    PWMBase->SM[1].CTRL2 |= PWM_CTRL2_INDEP_MASK;
    PWMBase->SM[2].CTRL2 |= PWM_CTRL2_INDEP_MASK;

    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FLVL_MASK) | PWM_FCTRL_FLVL(0x1); /* active high always */
    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FAUTO_MASK) | PWM_FCTRL_FAUTO(0x1);

    /* Clear fault flags */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

    /* PWMs are re-enabled at PWM full cycle */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFULL_MASK) | PWM_FSTS_FFULL(0x1);

    /* PWM fault filter - 5 Fast peripheral clocks sample rate, 5 agreeing samples to activate */
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_PER_MASK) | PWM_FFILT_FILT_PER(5);
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_CNT_MASK) | PWM_FFILT_FILT_CNT(5);

    /* Keep PWM_B disabled at reset in dual mode; each state machine enables its own side. */
#if DENGFOC_MOTOR_MODE_HAS_M1
    PWMBase->OUTEN = (PWMBase->OUTEN & ~PWM_OUTEN_PWMA_EN_MASK) | PWM_OUTEN_PWMA_EN(0x7);
#else
    PWMBase->OUTEN = (PWMBase->OUTEN & ~PWM_OUTEN_PWMA_EN_MASK);
#endif
#if (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_SINGLE_M2)
    PWMBase->OUTEN = (PWMBase->OUTEN & ~PWM_OUTEN_PWMB_EN_MASK) | PWM_OUTEN_PWMB_EN(0x7);
#else
    PWMBase->OUTEN = (PWMBase->OUTEN & ~PWM_OUTEN_PWMB_EN_MASK);
#endif

    /* Start PWMs (set load OK flags and run) */
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_CLDOK_MASK) | PWM_MCTRL_CLDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_LDOK_MASK) | PWM_MCTRL_LDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_RUN_MASK) | PWM_MCTRL_RUN(0xF);

    /* Logical M1 always uses the A-side outputs of the selected PWM block. */
    g_sM1Pwm3ph.pui32PwmBaseAddress = (PWM_Type *)PWMBase;
    g_sM1Pwm3ph.ui16PhASubNum = 0U;
#if DENGFOC_4M_ACTIVE_M1_REVERSE_PHASE_ORDER
    g_sM1Pwm3ph.ui16PhBSubNum = 2U;
    g_sM1Pwm3ph.ui16PhCSubNum = 1U;
#else
    g_sM1Pwm3ph.ui16PhBSubNum = 1U;
    g_sM1Pwm3ph.ui16PhCSubNum = 2U;
#endif
    g_sM1Pwm3ph.ui16FaultFixNum = M1_FAULT_NUM;
    g_sM1Pwm3ph.ui16FaultAdjNum = M1_FAULT_NUM;
    g_sM1Pwm3ph.ui16PwmOutputSide = MCDRV_PWM_OUT_A;

    /* Logical M2 always uses the B-side outputs of the selected PWM block. */
    g_sM2Pwm3ph.pui32PwmBaseAddress = (PWM_Type *)PWMBase;
    g_sM2Pwm3ph.ui16PhASubNum = 0U;
#if DENGFOC_4M_ACTIVE_M2_REVERSE_PHASE_ORDER
    g_sM2Pwm3ph.ui16PhBSubNum = 2U;
    g_sM2Pwm3ph.ui16PhCSubNum = 1U;
#else
    g_sM2Pwm3ph.ui16PhBSubNum = 1U;
    g_sM2Pwm3ph.ui16PhCSubNum = 2U;
#endif
    g_sM2Pwm3ph.ui16FaultFixNum = M1_FAULT_NUM;
    g_sM2Pwm3ph.ui16FaultAdjNum = M1_FAULT_NUM;
    g_sM2Pwm3ph.ui16PwmOutputSide = MCDRV_PWM_OUT_B;

#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    InitPwmMirrorBlock((PWM_Type *)FLEXPWM1);

    g_sM1Pwm3phMirror.pui32PwmBaseAddress = (PWM_Type *)FLEXPWM1;
    g_sM1Pwm3phMirror.ui16PhASubNum = 0U;
#if DENGFOC_4M_ACTIVE_M3_REVERSE_PHASE_ORDER
    g_sM1Pwm3phMirror.ui16PhBSubNum = 2U;
    g_sM1Pwm3phMirror.ui16PhCSubNum = 1U;
#else
    g_sM1Pwm3phMirror.ui16PhBSubNum = 1U;
    g_sM1Pwm3phMirror.ui16PhCSubNum = 2U;
#endif
    g_sM1Pwm3phMirror.ui16FaultFixNum = M1_FAULT_NUM;
    g_sM1Pwm3phMirror.ui16FaultAdjNum = M1_FAULT_NUM;
    g_sM1Pwm3phMirror.ui16PwmOutputSide = MCDRV_PWM_OUT_A;

    g_sM2Pwm3phMirror.pui32PwmBaseAddress = (PWM_Type *)FLEXPWM1;
    g_sM2Pwm3phMirror.ui16PhASubNum = 0U;
#if DENGFOC_4M_ACTIVE_M4_REVERSE_PHASE_ORDER
    g_sM2Pwm3phMirror.ui16PhBSubNum = 2U;
    g_sM2Pwm3phMirror.ui16PhCSubNum = 1U;
#else
    g_sM2Pwm3phMirror.ui16PhBSubNum = 1U;
    g_sM2Pwm3phMirror.ui16PhCSubNum = 2U;
#endif
    g_sM2Pwm3phMirror.ui16FaultFixNum = M1_FAULT_NUM;
    g_sM2Pwm3phMirror.ui16FaultAdjNum = M1_FAULT_NUM;
    g_sM2Pwm3phMirror.ui16PwmOutputSide = MCDRV_PWM_OUT_B;
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT)
    InitPwmMirrorBlock((PWM_Type *)FLEXPWM1);

    g_sM3Pwm3ph.pui32PwmBaseAddress = (PWM_Type *)FLEXPWM1;
    g_sM3Pwm3ph.ui16PhASubNum = 0U;
#if DENGFOC_4M_ACTIVE_M3_REVERSE_PHASE_ORDER
    g_sM3Pwm3ph.ui16PhBSubNum = 2U;
    g_sM3Pwm3ph.ui16PhCSubNum = 1U;
#else
    g_sM3Pwm3ph.ui16PhBSubNum = 1U;
    g_sM3Pwm3ph.ui16PhCSubNum = 2U;
#endif
    g_sM3Pwm3ph.ui16FaultFixNum = M1_FAULT_NUM;
    g_sM3Pwm3ph.ui16FaultAdjNum = M1_FAULT_NUM;
    g_sM3Pwm3ph.ui16PwmOutputSide = MCDRV_PWM_OUT_A;

    g_sM4Pwm3ph.pui32PwmBaseAddress = (PWM_Type *)FLEXPWM1;
    g_sM4Pwm3ph.ui16PhASubNum = 0U;
#if DENGFOC_4M_ACTIVE_M4_REVERSE_PHASE_ORDER
    g_sM4Pwm3ph.ui16PhBSubNum = 2U;
    g_sM4Pwm3ph.ui16PhCSubNum = 1U;
#else
    g_sM4Pwm3ph.ui16PhBSubNum = 1U;
    g_sM4Pwm3ph.ui16PhCSubNum = 2U;
#endif
    g_sM4Pwm3ph.ui16FaultFixNum = M1_FAULT_NUM;
    g_sM4Pwm3ph.ui16FaultAdjNum = M1_FAULT_NUM;
    g_sM4Pwm3ph.ui16PwmOutputSide = MCDRV_PWM_OUT_B;
#endif
}

#if DENGFOC_BOARD_PAIR_IS_4M
static void InitPwmMirrorBlock(PWM_Type *PWMBase)
{
    PWMBase->SM[0].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_FULL_MASK;

    PWMBase->SM[0].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));
    PWMBase->SM[1].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));
    PWMBase->SM[2].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));

    PWMBase->SM[0].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[1].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[2].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));

    PWMBase->SM[0].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));
    PWMBase->SM[1].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));
    PWMBase->SM[2].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));

    PWMBase->SM[0].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[1].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[2].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[0].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[1].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[2].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));

    /* VAL4/VAL5 are the PWM_B compare registers of this block: PWM_A
     * (VAL2/VAL3) drives one motor and PWM_B (VAL4/VAL5) drives the other in
     * independent mode. FLEXPWM1 enables no output trigger (no TCTRL write
     * below); the ADC trigger comes only from FLEXPWM0 SM0 VAL1 -> OUT_TRIG1. */
    PWMBase->SM[0].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[0].VAL5 = PWM_VAL5_VAL5((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[1].VAL5 = PWM_VAL5_VAL5((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[2].VAL5 = PWM_VAL5_VAL5((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));

    /* Dead-time registers: no effect in independent mode, see above. */
    PWMBase->SM[0].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[1].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[2].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[0].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[1].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[2].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);

    PWMBase->SM[0].DISMAP[0] = 0x0000U;
    PWMBase->SM[1].DISMAP[0] = 0x0000U;
    PWMBase->SM[2].DISMAP[0] = 0x0000U;

    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);
    PWMBase->SM[1].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
    PWMBase->SM[2].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
    PWMBase->SM[0].CTRL = (PWMBase->SM[0].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(M1_FOC_FREQ_VS_PWM_FREQ - 1);
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);
    PWMBase->SM[0].CTRL2 |= PWM_CTRL2_INDEP_MASK;
    PWMBase->SM[1].CTRL2 |= PWM_CTRL2_INDEP_MASK;
    PWMBase->SM[2].CTRL2 |= PWM_CTRL2_INDEP_MASK;

    /* Cross-block hardware synchronization (FLEXPWM0 -> FLEXPWM1).
     * FLEXPWM0 SM0 emits an output trigger once per PWM period; INPUTMUX routes
     * that pulse to this block's external EXT_FORCE input (see InitINPUTMUX), and
     * the pulse forces a counter re-initialization here so FLEXPWM1 stays edge
     * aligned to FLEXPWM0 in hardware, instead of relying on the few-instruction
     * gap between the two RUN writes.
     *
    * Field usage:
     *   FRCEN=1        - enables counter initialization from the FORCE_OUT signal
     *                    (SMnCTRL2[FRCEN]: 0=disabled, 1=enabled).
     *   FORCE_SEL=0b110- selects the external EXT_FORCE signal as the source of
     *                    this submodule's FORCE_OUT (SMnCTRL2[FORCE_SEL] enum).
     *   INIT_SEL       - cleared on all three submodules so the whole block
     *                    re-aligns coherently off the same EXT_FORCE pulse.
     *
    * FRCEN enables initialization from FORCE_OUT; FORCE_SEL selects the
    * source. Both are needed here to initialize from external EXT_FORCE
    * rather than from the reset selection (local software FORCE).
     *
     * With the EXT_FORCE route enabled the slave-minus-master SM0 counter
     * offset is a small constant of a few IPBus clocks, which is hardware edge
     * alignment. Without it the offset locks to an arbitrary fixed value set by
     * the gap between the two RUN writes, which is a significant fraction of a
     * PWM period. The FORCE route is therefore the configuration used here.
    * g_u16SyncMaxAbsCntDiff in main.c reports the maximum raw counter
    * difference, including sequential-read latency and rollover artifacts;
    * it is a diagnostic, not a calibrated phase-offset measurement. */
    PWMBase->SM[0].CTRL2 = (PWMBase->SM[0].CTRL2 & ~(PWM_CTRL2_INIT_SEL_MASK | PWM_CTRL2_FORCE_SEL_MASK)) | PWM_CTRL2_FORCE_SEL(0x6) | PWM_CTRL2_FRCEN_MASK;
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~(PWM_CTRL2_INIT_SEL_MASK | PWM_CTRL2_FORCE_SEL_MASK)) | PWM_CTRL2_FORCE_SEL(0x6) | PWM_CTRL2_FRCEN_MASK;
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~(PWM_CTRL2_INIT_SEL_MASK | PWM_CTRL2_FORCE_SEL_MASK)) | PWM_CTRL2_FORCE_SEL(0x6) | PWM_CTRL2_FRCEN_MASK;

    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FLVL_MASK) | PWM_FCTRL_FLVL(0x1);
    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FAUTO_MASK) | PWM_FCTRL_FAUTO(0x1);
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFULL_MASK) | PWM_FSTS_FFULL(0x1);
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_PER_MASK) | PWM_FFILT_FILT_PER(5);
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_CNT_MASK) | PWM_FFILT_FILT_CNT(5);

    PWMBase->OUTEN = (PWMBase->OUTEN & ~PWM_OUTEN_PWMA_EN_MASK) | PWM_OUTEN_PWMA_EN(0x7);
    PWMBase->OUTEN = (PWMBase->OUTEN & ~PWM_OUTEN_PWMB_EN_MASK);

    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_CLDOK_MASK) | PWM_MCTRL_CLDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_LDOK_MASK) | PWM_MCTRL_LDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_RUN_MASK) | PWM_MCTRL_RUN(0xF);
}
#endif
static status_t InitAndCalibrateADC(ADC_Type *base, const lpadc_config_t *config)
{
    status_t status;

    LPADC_Init(base, config);

    status = LPADC_DoOffsetCalibration(base);
    if (status != kStatus_Success)
    {
        return status;
    }

    LPADC_PrepareAutoCalibration(base);
    return LPADC_FinishAutoCalibration(base);
}

static status_t InitAndCalibrateADCWithRetry(ADC_Type *base, const lpadc_config_t *config, reset_ip_name_t reset)
{
    status_t status = InitAndCalibrateADC(base, config);
    if (status == kStatus_Success)
    {
        return status;
    }

    RESET_PeripheralReset(reset);
    return InitAndCalibrateADC(base, config);
}

static void HaltOnAdcCalibrationFailure(void)
{
    GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, LOGIC_LED_OFF);
    GPIO_PinWrite(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, LOGIC_LED_OFF);
    GPIO_PinWrite(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, LOGIC_LED_ON);

    for (;;)
    {
        __NOP();
    }
}
/*!
 * @brief   void InitADC(void)
 *           - Initialization of the LPADC0 and LPADC1 peripherals
 *           - Initialization of the A/D converter for current and voltage sensing
 *
 * @param   void
 *
 * @return  none
 */
static void InitADC(void)
{
    lpadc_conv_trigger_config_t lpadcTriggerConfig;
    lpadc_conv_command_config_t lpadcCommandConfig;
    lpadc_config_t lpadcConfig;

    /* Init the lpadcConfig struct */
    LPADC_GetDefaultConfig(&lpadcConfig);
    lpadcConfig.enableAnalogPreliminary = true;
    lpadcConfig.referenceVoltageSource = kLPADC_ReferenceVoltageAlt3;
    lpadcConfig.conversionAverageMode = kLPADC_ConversionAverage1;

    /* Release peripheral reset */
    RESET_ReleasePeripheralReset(kADC0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kADC1_RST_SHIFT_RSTn);

    /* Attach peripheral clock.
     * ADC function clock = PLL1_DIV (PLL1 240 MHz / PLL1CLKDIV 4 = 60 MHz),
     * DivADC = 1 -> 60 MHz conversion clock, which keeps the conversion chain
     * of the four motors short compared with the 62.5 us fast-loop period. */
    CLOCK_SetClockDiv(kCLOCK_DivADC, 1u);
    CLOCK_AttachClk(kPll1ClkDiv_to_ADC);

    if ((InitAndCalibrateADCWithRetry(ADC0, &lpadcConfig, kADC0_RST_SHIFT_RSTn) != kStatus_Success) ||
        (InitAndCalibrateADCWithRetry(ADC1, &lpadcConfig, kADC1_RST_SHIFT_RSTn) != kStatus_Success))
    {
        HaltOnAdcCalibrationFailure();
    }
    /* Flush any residual ADC1 FIFO entries left by the calibration routines.
     * If not flushed, the first RESFIFO read in the ADC1 ISR returns stale
    * calibration data instead of the first motor's current sample. */
    while (ADC1->FCTRL & ADC_FCTRL_FCOUNT_MASK)
    {
        (void)(ADC1->RESFIFO); /* discard calibration residue */
    }

    LPADC_GetDefaultConvCommandConfig(&lpadcCommandConfig);
    lpadcCommandConfig.sampleChannelMode = kLPADC_SampleChannelSingleEndSideA;
    lpadcCommandConfig.conversionResolutionMode = kLPADC_ConversionResolutionStandard;
    /* Sample time, see M1_ADC_SAMPLE_TIME in mc_periph_init.h. */
    lpadcCommandConfig.sampleTimeMode = M1_ADC_SAMPLE_TIME;



    /* -----------------------------------------------------------------------
     * ADC channel assignment on the DengFOC adapter V1.1:
     *
     *   OUT1 current sense -> logical phase-current sample A
     *   OUT2 current sense -> logical phase-current sample B
     *   POWER_ADC/P1_11/ADC1_A9: DC-bus voltage, only if
    *   DENGFOC_POWER_ADC_ENABLE is 1U (ADC1 CMD5, see below).
     *
     * The PWM output trigger starts the current conversions. By default the
     * DC-bus value is fixed at 12 V and no DC-bus command is configured.
     * ADC1 generates the ISR.
     * mcdrv_adc_mcxa20.c assigns ADC0/ADC1 FIFO ownership according to
     * DENGFOC_BOARD_MOTOR_PAIR, then reconstructs phase C.
     * -------------------------------------------------------------------- */
#if (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_QUAD)
    /* The conversion order of the chained command list defines which motor owns
     * the Nth entry popped from RESFIFO, because RESFIFO is pop-on-read and
     * MCDRV_CurrGet() pops one entry per motor in the order the fast ISR calls
     * the state machines. This order must therefore match the state machine
     * call order in main.c, which services M1, M2, M3, M4. If the two ever
     * disagree, every motor is handed another motor's phase currents. */
    /* ADC1 CMD1..CMD4: M1/M2/M3/M4 ADC1-side current-sense nets. */
    lpadcCommandConfig.channelNumber = M1_CUR_A_ADC1_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 2U;
    LPADC_SetConvCommandConfig(ADC1, 1U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M2_CUR_A_ADC1_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 3U;
    LPADC_SetConvCommandConfig(ADC1, 2U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M3_CUR_A_ADC1_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 4U;
    LPADC_SetConvCommandConfig(ADC1, 3U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M4_CUR_A_ADC1_CHANNEL_NUMBER;
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    lpadcCommandConfig.chainedNextCommandNumber = 5U;
#else
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
#endif
    LPADC_SetConvCommandConfig(ADC1, 4U, &lpadcCommandConfig);


    /* ADC0 CMD1..CMD4: M1/M2/M3/M4 ADC0-side current-sense nets. */
    lpadcCommandConfig.channelNumber = M1_CUR_B_ADC0_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 2U;
    LPADC_SetConvCommandConfig(ADC0, 1U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M2_CUR_B_ADC0_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 3U;
    LPADC_SetConvCommandConfig(ADC0, 2U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M3_CUR_B_ADC0_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 4U;
    LPADC_SetConvCommandConfig(ADC0, 3U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M4_CUR_B_ADC0_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig(ADC0, 4U, &lpadcCommandConfig);
#elif (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_DUAL)
    /* ADC1 CMD1/CMD2: M1 then M2 samples on the ADC1-side current-sense nets. */
    lpadcCommandConfig.channelNumber = M1_CUR_A_ADC1_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 2U;
    LPADC_SetConvCommandConfig(ADC1, 1U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M2_CUR_A_ADC1_CHANNEL_NUMBER;
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    lpadcCommandConfig.chainedNextCommandNumber = 5U;
#else
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
#endif
    LPADC_SetConvCommandConfig(ADC1, 2U, &lpadcCommandConfig);


    /* ADC0 CMD1/CMD2: M1 then M2 samples on the ADC0-side current-sense nets. */
    lpadcCommandConfig.channelNumber = M1_CUR_B_ADC0_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 2U;
    LPADC_SetConvCommandConfig(ADC0, 1U, &lpadcCommandConfig);

    lpadcCommandConfig.channelNumber = M2_CUR_B_ADC0_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig(ADC0, 2U, &lpadcCommandConfig);
#else
    /* Single motor mode: CMD1 samples the selected ADC1-side current-sense net. */
    lpadcCommandConfig.channelNumber = CUR_A_CHANNEL_NUMBER;
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    lpadcCommandConfig.chainedNextCommandNumber = 5U;
#else
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
#endif
    LPADC_SetConvCommandConfig(ADC1, 1U, &lpadcCommandConfig);


    /* Single motor mode: CMD1 samples the selected ADC0-side current-sense net. */
    lpadcCommandConfig.channelNumber = CUR_B_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig(ADC0, 1U, &lpadcCommandConfig);
#endif

#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    /* CMD5 follows the last enabled motor's current command in every mode.
     * The ADC1 watermark still counts current results only. After the motor
     * state machines consume them, the power-ADC hook reads CMD5 if ready;
     * otherwise it invalidates the sample for the next control update.
     * Remove U5 before enabling this option; see dengfoc_motor_config.h. */
    lpadcCommandConfig.channelNumber = DENGFOC_POWER_ADC_ADC1_CHANNEL;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig(ADC1, 5U, &lpadcCommandConfig);
#endif

    /* ADC1 trigger 0 -> CMD1 (hardware trigger from PWM) */
    LPADC_GetDefaultConvTriggerConfig(&lpadcTriggerConfig);
    lpadcTriggerConfig.targetCommandId = 1U;
    lpadcTriggerConfig.enableHardwareTrigger = true;
    LPADC_SetConvTriggerConfig(ADC1, 0U, &lpadcTriggerConfig);

    /* ADC0 trigger 0 -> CMD1 (hardware trigger from PWM) */
    lpadcTriggerConfig.targetCommandId = 1U;
    lpadcTriggerConfig.enableHardwareTrigger = true;
    LPADC_SetConvTriggerConfig(ADC0, 0U, &lpadcTriggerConfig);

    /* Wait for ADC1 current FIFO entries only. */
#if (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_QUAD)
    ADC1->FCTRL = (ADC1->FCTRL & ~ADC_FCTRL_FWMARK_MASK) | ADC_FCTRL_FWMARK(3U);
#elif (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_DUAL)
    ADC1->FCTRL = (ADC1->FCTRL & ~ADC_FCTRL_FWMARK_MASK) | ADC_FCTRL_FWMARK(1U);
#else
    ADC1->FCTRL = (ADC1->FCTRL & ~ADC_FCTRL_FWMARK_MASK) | ADC_FCTRL_FWMARK(0U);
#endif
    LPADC_EnableInterrupts(ADC1, kLPADC_FIFO0WatermarkInterruptEnable);
    NVIC_SetPriority(ADC1_IRQn, 0U);
    NVIC_EnableIRQ(ADC1_IRQn);

    /* ADC0 base address retained in the driver object; FIFO ownership is selected in MCDRV_CurrGet(). */
    g_sM1Curr3phDcBus.pToAdcBase = ADC0;
    g_sM2Curr3phDcBus.pToAdcBase = ADC0;
    g_sM3Curr3phDcBus.pToAdcBase = ADC0;
    g_sM4Curr3phDcBus.pToAdcBase = ADC0;

    /* Offset calibration filter window: u16Sh=3 -> 2^3=8 samples averaged.
     * Without this the field is 0 (1 sample, no filtering), causing noisy
     * offsets on ADC0/ADC1 and phase-current DC bias asymmetry. */
    g_sM1Curr3phDcBus.ui16OffsetFiltWindow = 3U;
    g_sM2Curr3phDcBus.ui16OffsetFiltWindow = 3U;
    g_sM3Curr3phDcBus.ui16OffsetFiltWindow = 3U;
    g_sM4Curr3phDcBus.ui16OffsetFiltWindow = 3U;

}


/*!
 * @brief   void INPUTMUX(void)
 *
 * @param   void
 *
 * @return  none
 */
static void InitINPUTMUX(void)
{
    /* Write to INPUTMUX0: Peripheral clock is enabled */
    CLOCK_EnableClock(kCLOCK_GateINPUTMUX0);

#if DENGFOC_BOARD_PAIR_USES_M1_M2
    /* PWM0_SM0_OUT_TRIG1 is selected as trigger input for ADC0/ADC1 trigger 0. */
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm0Sm0OutTrig1ToAdc0Trigger);
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm0Sm0OutTrig1ToAdc1Trigger);

    /* Disconnect CMP2 from FlexPWM0/1 Fault 0 (set in BOARD_InitPWM()); the
     * fault inputs are not used, see M1_FAULT_ENABLE. */
    INPUTMUX0->FLEXPWM0_FAULT[0] = 0x00U;
#if DENGFOC_BOARD_PAIR_IS_4M
    INPUTMUX0->FLEXPWM1_FAULT[0] = 0x00U;

    /* Cross-block PWM sync (FLEXPWM0 -> FLEXPWM1) via the EXT_FORCE route.
     * Route FLEXPWM0 SM0 OUT_TRIG1 to the FLEXPWM1 external FORCE input. Once per
     * PWM period FLEXPWM0 SM0 emits OUT_TRIG1 (already used as the ADC trigger);
     * that same pulse now drives FLEXPWM1's EXT_FORCE line. FLEXPWM1 SM0~2 are
     * configured with FRCEN=1 and FORCE_SEL=0b110 (see InitPwmMirrorBlock), so
     * the pulse re-initializes their counters and keeps M3/M4 edge-aligned with
     * M1/M2. This makes the single-trigger / single-ISR / single-LDOK sampling
     * hardware-deterministic instead of relying on free-running block phase. */
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm0Sm0OutTrig1ToFlexPwm1Force);
#endif
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_M3_M4)
    /* PWM1_SM0_OUT_TRIG1 is selected as trigger input for ADC0/ADC1 trigger 0. */
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm1Sm0OutTrig1ToAdc0Trigger);
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm1Sm0OutTrig1ToAdc1Trigger);

    /* Disconnect CMP2 from FlexPWM1 Fault 0 (set in BOARD_InitPWM()); the fault
     * input is not used, see M1_FAULT_ENABLE. */
    INPUTMUX0->FLEXPWM1_FAULT[0] = 0x00U;
#else
#error "Unsupported DENGFOC_BOARD_MOTOR_PAIR INPUTMUX selection"
#endif
}

/*!
 * @brief   void InitCTIMER(void)
 *           - Initialization of the CTIMER0 peripheral
 *           - performs slow control loop counter
 *
 * @param   void
 *
 * @return  none
 */
static void InitCTIMER(void)
{
    /* Clock setting */
    RESET_PeripheralReset(kCTIMER0_RST_SHIFT_RSTn);
    CLOCK_AttachClk(kFRO_HF_to_CTIMER0);

    CLOCK_SetClockDiv(kCLOCK_DivCTIMER0, 1u);
    CLOCK_EnableClock(kCLOCK_GateCTIMER0);

    /* Configure match control register. */
    CTIMER0->MCR |= CTIMER_MCR_MR0R(1U)  |   /* Enable reset of TC after it matches with MR0. */
                    CTIMER_MCR_MR0I(1U);     /* Enable interrupt generation after TC matches with MR0. */

    /* Configure match register. */
    CTIMER0->MR[0] = (CLOCK_GetFreq(kCLOCK_FroHf))  /* Get CTimer0 frequency for correct set Match register value. */
                     / M1_SLOW_LOOP_FREQ;           /* Set slow control loop frequency in Hz. */

    /* Configure timer control register. */
    CTIMER0->TCR |= CTIMER_TCR_CEN_MASK;     /* Start the timer counter. */

     /* Configure interrupt register. */
    CTIMER0->IR = CTIMER_IR_MR0INT_MASK;     /* Clear the match-0 flag by writing one. */
    NVIC_SetPriority(CTIMER0_IRQn, 2U);
    NVIC_EnableIRQ(CTIMER0_IRQn);            /* Enable the CTIMER0 interrupt. */

}


/* No encoder (quadrature decoder) initialization: sensorless control. */


/*!
 * @brief   void InitCMP(void)
 *
 * @param   void
 *
 * @return  none
 */
#if M1_FAULT_ENABLE
static void InitCMP(void)
{

    /* Attach peripheral clock */
    CLOCK_AttachClk(kFRO_LF_DIV_to_CMP2);
    CLOCK_SetClockDiv(kCLOCK_DivCMP2_FUNC, 1U);

    /* Enable CMP2 and CMP2_DAC */
    SPC0->ACTIVE_CFG1 |= ((1U << 18U) | (1U << 22U));

    lpcmp_config_t mLpcmpConfigStruct;
    lpcmp_dac_config_t mLpcmpDacConfigStruct;

    /* Get default configuration */
    LPCMP_GetDefaultConfig(&mLpcmpConfigStruct);

    /* Init the LPCMP module. */
    LPCMP_Init(CMP2, &mLpcmpConfigStruct);

    /* Configure the internal DAC to output half of reference voltage. */
    mLpcmpDacConfigStruct.enableLowPowerMode     = false;
    mLpcmpDacConfigStruct.referenceVoltageSource = kLPCMP_VrefSourceVin1;
    mLpcmpDacConfigStruct.DACValue = (CMP_THRESHOLD); /* Overcurrent threshold */
    LPCMP_SetDACConfig(CMP2, &mLpcmpDacConfigStruct);

    /* Configure LPCMP input channels. */
    LPCMP_SetInputChannels(CMP2, CMP_INPUT_CHANNEL, CMP_DAC_CHANNEL);

}
#endif /* M1_FAULT_ENABLE */
