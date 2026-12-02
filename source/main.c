/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2021, 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "mc_periph_init.h"
#include "freemaster.h"
#include "freemaster_serial_lpuart.h"
#include "pin_mux.h"
#include "peripherals.h"
#include "fsl_gpio.h"
#include "fsl_lpuart.h"
#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "m1_sm_snsless_enc.h"
#include "m2_sm_snsless_enc.h"
#include "m3_sm_snsless_enc.h"
#include "m4_sm_snsless_enc.h"
#include "dengfoc_motor_config.h"
#include "dengfoc_hmi.h"
#include "mid_def.h"
#include "clock_config.h"
#include "board.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/
/* Version info */
#define MCRSP_VER "2.0.0" /* motor control package version */

/* This application uses the sensorless speed-FOC path; encoder, field weakening and S-ramp are disabled. */
#define FEATURE_ENC (0)               /* Encoder feature flag - not used */
#define FEATURE_FIELD_WEAKENING (0)   /* Field weakening feature flag */
#define FEATURE_S_RAMP (0)            /* S-ramp feature flag */

#define FEATURE_SET (FEATURE_ENC << (0) | \
                     FEATURE_FIELD_WEAKENING << (1) | \
                     FEATURE_S_RAMP << (2))

/*
 * Optional mode in which M2 follows the M1 command (run switch, control mode,
 * speed and scalar frequency) in the slow loop. Off by default: every motor is
 * commanded independently.
 */
#ifndef DENGFOC_DUAL_M2_FOLLOW_M1
#define DENGFOC_DUAL_M2_FOLLOW_M1 (0U)
#endif

/* Barrier at the end of an interrupt handler (Cortex-M33) */
#define M1_END_OF_ISR \
    {                 \
        __DSB();      \
        __ISB();      \
    }

/* CPU load measurement SysTick helpers (free-running, read-difference method).
 * SysTick is a 24-bit down-counter reloaded to 0xFFFFFF and left running. A
 * timed region reads VAL at entry and exit; the elapsed tick count is the
 * masked difference. Because the counter is never reloaded inside a region,
 * regions can be nested (the whole-ISR timer wraps the four per-motor timers)
 * without one clobbering another. One tick = 1/240 MHz = 4.167 ns, and the
 * 62.5 us fast-loop period is 15000 ticks. The masked subtraction handles
 * counter rollover provided the measured interval is shorter than 2^24
 * ticks (about 69.9 ms at 240 MHz). */
#define SYSTICK_VAL_NOW()             (SysTick->VAL)
#define SYSTICK_ELAPSED(start, stop)  (((start) - (stop)) & 0x00FFFFFFu)

/* ------------------------------------------------------------------------
 * Timed region macros.
 *
 * SYSTICK_VAL_NOW() is only a volatile load, which is not a sequence point for
 * the surrounding computation, and SM_StateMachineFast() is expanded inline.
 * Without a barrier the compiler is free to schedule the two SysTick loads
 * next to each other and move the measured work outside them, which yields a
 * span that does not contain the work at all.
 *
 * A full compiler memory barrier on both sides of each SysTick read forbids
 * moving any memory operation across the boundary and anchors the region. The
 * counter itself is left free running, so regions still nest and the whole-ISR
 * timer that encloses the four per-motor timers keeps working.
 * ---------------------------------------------------------------------- */

/* Full compiler barrier. Emits no instruction, but stops the compiler from
 * moving any memory access across this point. */
#define MEAS_BARRIER()  __asm volatile ("" ::: "memory")

#define MEAS_DECL(var)          uint32_t var
#define MEAS_START(var)         do { MEAS_BARRIER(); \
                                     (var) = SysTick->VAL; \
                                     MEAS_BARRIER(); } while (0)
#define MEAS_STOP(var, dest)    do { uint32_t _n; \
                                     MEAS_BARRIER(); \
                                     _n = SysTick->VAL; \
                                     MEAS_BARRIER(); \
                                     (dest) = SYSTICK_ELAPSED((var), _n); } while (0)

/* ---------------------------------------------------------------------------
 * Fast-loop service order: M1, M2, M3, M4.
 *
 * ADC0->RESFIFO and ADC1->RESFIFO are pop-on-read and the LPADC command chain
 * converts the four motors in a fixed order, so the Nth pop belongs to the
 * Nth converted motor. MCDRV_CurrGet() pops one entry per motor in the order
 * the fast ISR calls the state machines, so this order and the command chain
 * in mc_periph_init.c must agree. They are both written out in the forward
 * order and neither should be changed without the other.
 * ------------------------------------------------------------------------ */

static void BOARD_Init(void);

static void BOARD_InitSysTick(void);
static void BOARD_InitGPIO(void);
static void init_freemaster_lpuart(void);
static void UpdatePwmDiagnosticSnapshot(void);
#if (DENGFOC_SW_OC_ENABLE != 0U)
static void SwOcFastCheck(void);
static void SwOcSlowTick(void);
#endif

#if DENGFOC_DUAL_M2_FOLLOW_M1
static void DualMotorMirrorM1Command(void);
#endif

/*******************************************************************************
 * Variables
 ******************************************************************************/

/* CPU load measurement using Systick */
uint32_t g_ui32NumberOfCycles    = 0U;
uint32_t g_ui32MaxNumberOfCycles = 0U;

/* Instrumented ADC1 ISR region in SysTick ticks (240 MHz) and its latched
 * maximum. Covers the region between the two SysTick reads: the
 * four per-motor state machines plus the shared overhead (PWM sync snapshot,
 * PWM LDOK, software over-current check, power-ADC hook, FMSTR_Recorder and
 * ADC FIFO drain). It excludes exception entry/exit, the ISR counter update,
 * the final timing-result stores and M1_END_OF_ISR. The read-difference adds
 * measurement overhead of a few CPU cycles per
 * region, so the measurement is part of the released firmware and can be read
 * over FreeMASTER. */
volatile uint32_t g_ui32IsrNumberOfCycles    = 0U;
volatile uint32_t g_ui32IsrMaxNumberOfCycles = 0U;

static volatile uint32_t s_ui32FastIsrAccumulatedCycles = 0U;
static uint32_t s_ui32PreviousSlowTimestamp = 0U;

/* ADC1 ISR execution counter, incremented on every fast-loop interrupt */
volatile uint32_t g_ui32Adc1IsrCnt = 0U;

/* Instrumented CTIMER0 ISR (1 ms slow loop) elapsed time and latched maximum.
 * Covers the region between the two SysTick reads: the software
 * over-current hold timer, the HMI 1 ms tick, the four per-motor slow state
 * machines, the PWM register snapshot, the LED logic and FMSTR_Recorder. Same
 * SysTick method as the fast loop. Any ADC1 preemption is included, so this
 * is not isolated slow-loop CPU time. Exception entry/exit, the ISR counter
 * update, final timing-result stores and M1_END_OF_ISR are excluded.
 * Elapsed fraction (%) = ticks / 240 / 1000 * 100. */
volatile uint32_t g_ui32SlowIsrNumberOfCycles    = 0U;
volatile uint32_t g_ui32SlowIsrMaxNumberOfCycles = 0U;
volatile uint32_t g_ui32Ctimer0IsrCnt            = 0U;

/* Slow-loop CPU ticks exclude the fast timed regions nested inside it. */
volatile uint32_t g_ui32SlowIsrCpuNumberOfCycles = 0U;

/* Read the entire frame; matching counts identify a coherent snapshot.
 * Unsigned differences handle accumulator rollover between short samples. */
volatile struct
{
    uint32_t ui32SlowCountBegin;
    uint32_t ui32FastCount;
    uint32_t ui32FastCycles;
    uint32_t ui32SlowCycles;
    uint32_t ui32ElapsedCycles;
    uint32_t ui32SlowCountEnd;
} g_sCpuLoad = {0U};

FMSTR_TSA_TABLE_BEGIN(cpu_load_table)
FMSTR_TSA_RO_MEM(g_sCpuLoad, FMSTR_TSA_UINT32, &g_sCpuLoad, sizeof(g_sCpuLoad))
FMSTR_TSA_RO_VAR(g_ui32SlowIsrCpuNumberOfCycles, FMSTR_TSA_UINT32)
FMSTR_TSA_TABLE_END()

/* Per-motor slow-loop (1 ms) timing, one latched maximum per motor. Each
 * region wraps only its own SM_StateMachineSlow call, so unlike the
 * whole-slow-ISR figure these exclude the HMI tick, the PWM register snapshot
 * and the LED logic. load% = ticks / 240 / 1000 * 100. */
volatile uint32_t g_ui32M1SlowNumberOfCycles    = 0U;
volatile uint32_t g_ui32M1SlowMaxNumberOfCycles = 0U;
volatile uint32_t g_ui32M2SlowNumberOfCycles    = 0U;
volatile uint32_t g_ui32M2SlowMaxNumberOfCycles = 0U;
volatile uint32_t g_ui32M3SlowNumberOfCycles    = 0U;
volatile uint32_t g_ui32M3SlowMaxNumberOfCycles = 0U;
volatile uint32_t g_ui32M4SlowNumberOfCycles    = 0U;
volatile uint32_t g_ui32M4SlowMaxNumberOfCycles = 0U;
uint32_t g_ui32M2NumberOfCycles    = 0U;
uint32_t g_ui32M2MaxNumberOfCycles = 0U;
#if DENGFOC_MOTOR_MODE_HAS_M3
uint32_t g_ui32M3NumberOfCycles    = 0U;
uint32_t g_ui32M3MaxNumberOfCycles = 0U;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
uint32_t g_ui32M4NumberOfCycles    = 0U;
uint32_t g_ui32M4MaxNumberOfCycles = 0U;
#endif

#if ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) || \
     (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
/* Cross-block PWM synchronization monitor (FreeMASTER read-only).
 * Each ADC1 ISR entry snapshots the two eFlexPWM period counters and records
 * the phase offset between FLEXPWM0 SM0 (master, drives M1/M2 + the ADC trigger)
 * and FLEXPWM1 SM0 (slave, drives M3/M4, hardware-forced via EXT_FORCE). The
 * counters are center-aligned and count signed from INIT=-(modulo/2) up to
 * VAL1=modulo/2-1, so the raw 16-bit CNT is interpreted as int16 (the 15000
 * modulo of a 16 kHz carrier fits in the -7500..+7499 int16 range). With
 * hardware FORCE sync the expected offset is small, but sequential register
 * reads also contribute latency. The difference is not normalized modulo
 * the PWM period: reads spanning a counter rollover can produce a large
 * value even when synchronized. g_u16SyncMaxAbsCntDiff latches the largest
 * raw magnitude since reset; verify unexpected values with PWM waveforms. */
volatile int16_t  g_i16SyncCnt0Master    = 0; /* FLEXPWM0 SM0 CNT at ISR entry */
volatile int16_t  g_i16SyncCnt1Slave     = 0; /* FLEXPWM1 SM0 CNT at ISR entry */
volatile int16_t  g_i16SyncCntDiff       = 0; /* slave - master, signed clocks  */
volatile uint16_t g_u16SyncMaxAbsCntDiff = 0U; /* running max |slave - master|  */
#endif


/* FreeMASTER read-only copies of FlexPWM0 registers and of the PWM driver
 * objects, refreshed every 1 ms by UpdatePwmDiagnosticSnapshot(). FreeMASTER
 * cannot read peripheral registers directly. */
volatile uint16_t g_u16PwmDiagOuten     = 0U;
volatile uint16_t g_u16PwmDiagMctrl     = 0U;
volatile uint16_t g_u16PwmDiagSm0Ctrl2  = 0U;
volatile uint16_t g_u16PwmDiagSm1Ctrl2  = 0U;
volatile uint16_t g_u16PwmDiagSm2Ctrl2  = 0U;
volatile int16_t  g_i16PwmDiagSm0Val2   = 0;
volatile int16_t  g_i16PwmDiagSm0Val3   = 0;
volatile int16_t  g_i16PwmDiagSm0Val4   = 0;
volatile int16_t  g_i16PwmDiagSm0Val5   = 0;
volatile int16_t  g_i16PwmDiagSm1Val2   = 0;
volatile int16_t  g_i16PwmDiagSm1Val3   = 0;
volatile int16_t  g_i16PwmDiagSm1Val4   = 0;
volatile int16_t  g_i16PwmDiagSm1Val5   = 0;
volatile int16_t  g_i16PwmDiagSm2Val2   = 0;
volatile int16_t  g_i16PwmDiagSm2Val3   = 0;
volatile int16_t  g_i16PwmDiagSm2Val4   = 0;
volatile int16_t  g_i16PwmDiagSm2Val5   = 0;
volatile uint32_t g_u32PwmDiagM2PsUabcAddr = 0U;
volatile uint32_t g_u32PwmDiagM2DutyAddr   = 0U;
volatile uint16_t g_u16PwmDiagM2OutputSide = 0U;
volatile uint16_t g_u16PwmDiagM2SubNums    = 0U;
volatile int16_t  g_i16PwmDiagM2PtrDutyA   = 0;
volatile int16_t  g_i16PwmDiagM2PtrDutyB   = 0;
volatile int16_t  g_i16PwmDiagM2PtrDutyC   = 0;
#if ((DENGFOC_MOTOR_MODE_HAS_M3) && (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
volatile uint32_t g_u32PwmDiagM3PsUabcAddr = 0U;
volatile uint32_t g_u32PwmDiagM3DutyAddr   = 0U;
volatile uint16_t g_u16PwmDiagM3OutputSide = 0U;
volatile uint16_t g_u16PwmDiagM3SubNums    = 0U;
volatile int16_t  g_i16PwmDiagM3PtrDutyA   = 0;
volatile int16_t  g_i16PwmDiagM3PtrDutyB   = 0;
volatile int16_t  g_i16PwmDiagM3PtrDutyC   = 0;
#endif
#if ((DENGFOC_MOTOR_MODE_HAS_M4) && (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
volatile uint32_t g_u32PwmDiagM4PsUabcAddr = 0U;
volatile uint32_t g_u32PwmDiagM4DutyAddr   = 0U;
volatile uint16_t g_u16PwmDiagM4OutputSide = 0U;
volatile uint16_t g_u16PwmDiagM4SubNums    = 0U;
volatile int16_t  g_i16PwmDiagM4PtrDutyA   = 0;
volatile int16_t  g_i16PwmDiagM4PtrDutyB   = 0;
volatile int16_t  g_i16PwmDiagM4PtrDutyC   = 0;
#endif
#if (DENGFOC_SW_OC_ENABLE != 0U)
/* Software phase over-current protection, see DENGFOC_SW_OC_ENABLE in
 * dengfoc_motor_config.h. FreeMASTER read-only diagnostics:
 *   g_u32SwOcTripCount   number of trips since reset
 *   g_u16SwOcTripMotor   motor (1..4) that caused the last trip
 *   g_fltSwOcTripCurrent largest |phase current| of that motor at the trip, A
 *   g_u16SwOcHoldMs      remaining time with MOTOR_EN held low, ms */
#define SW_OC_LIMIT_F16 FRAC16(DENGFOC_SW_OC_LIMIT_A / M1_I_MAX)
#if ((DENGFOC_SW_OC_FILTER_COUNT < 1U) || (DENGFOC_SW_OC_HOLD_MS < 1U))
#error "DENGFOC_SW_OC_FILTER_COUNT and DENGFOC_SW_OC_HOLD_MS must be at least 1"
#endif
volatile uint32_t g_u32SwOcTripCount   = 0U;
volatile uint16_t g_u16SwOcTripMotor   = 0U;
volatile float    g_fltSwOcTripCurrent = 0.0F;
volatile uint16_t g_u16SwOcHoldMs      = 0U;
static uint16_t s_ui16SwOcCount[4];
#endif

/* Demo mode enabled/disabled */
bool_t bDemoModeSpeed = FALSE;
bool_t bM2DemoModeSpeed = FALSE;
#if DENGFOC_MOTOR_MODE_HAS_M3
bool_t bM3DemoModeSpeed = FALSE;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
bool_t bM4DemoModeSpeed = FALSE;
#endif

/* Variables referenced by the FreeMASTER TSA table in fm_tsa_pmsm.c and by the
 * MCAT project. Motor identification (MID) and position demo modes are not
 * used by this application. */
mid_app_cmd_t  g_eMidCmd         = kMID_Cmd_Stop;
bool_t         bDemoModePosition = FALSE;
bool_t         bM2DemoModePosition = FALSE;
#if DENGFOC_MOTOR_MODE_HAS_M3
bool_t         bM3DemoModePosition = FALSE;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
bool_t         bM4DemoModePosition = FALSE;
#endif
ctrl_m1_mid_t  g_sSpinMidSwitch  = {FALSE, FALSE, kAppStateSpin, 0U};


/* Structure used in FM to get required ID's */
app_ver_t g_sAppIdFM = {
    "",               /* User Path 1 */
    "",               /* User Path 2 */
    "frdmmcxa366",    /* board id */
    "pmsm_snsless",   /* example id */
    MCRSP_VER,        /* sw version */
    FEATURE_SET,      /* example's feature-set */
};


/*******************************************************************************
 * Prototypes
 ******************************************************************************/

/*******************************************************************************
 * Code
 ******************************************************************************/

/*!
 * @brief   Application main function processing peripheral function calling and
 *          infinite loop
 *
 * @param   void
 *
 * @return  none
 */
int main(void)
{
    /*Accessing ID structure to prevent optimization*/
    g_sAppIdFM.ui16FeatureSet = FEATURE_SET;

    uint32_t ui32PrimaskReg;

    /* Disable all interrupts before peripherals are initialized */
    ui32PrimaskReg = DisableGlobalIRQ();

    /* Disable demo mode after reset */
    bDemoModeSpeed    = FALSE;

    /* Init board hardware. */
    BOARD_Init();
    DENGFOC_HMI_Init();
    /* FreeMASTER communication layer initialization */
    init_freemaster_lpuart();
    
    /* FreeMASTER initialization */
    FMSTR_Init();

	
	/* RTCESL MAU initialization */
	RTCESL_MAU_Init();

    /* Initialize peripheral motor control driver for motor M1 */
    MCDRV_Init_M1();   

    /* SysTick initialization for CPU load measurement */
    BOARD_InitSysTick();

    /* Turn off application */
#if DENGFOC_MOTOR_MODE_HAS_M1
    M1_SetAppSwitch(FALSE);
    g_sM1Ctrl.eState = kSM_AppInit;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    M2_SetAppSwitch(FALSE);
    g_sM2Ctrl.eState = kSM_AppInit;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    M3_SetAppSwitch(FALSE);
    g_sM3Ctrl.eState = kSM_AppInit;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    M4_SetAppSwitch(FALSE);
    g_sM4Ctrl.eState = kSM_AppInit;
#endif

    /* Enable interrupts  */
    EnableGlobalIRQ(ui32PrimaskReg);
    
    /* Start PWM */
    g_sM1Pwm3ph.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_RUN(0xF);
#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    g_sM1Pwm3phMirror.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_RUN(0xF);
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT)
    g_sM3Pwm3ph.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_RUN(0xF);
#endif

    /* Infinite loop */
    while (1)
    {
        /* FreeMASTER Polling function */
        FMSTR_Poll();
    }
}



/*!
 * @brief   ADC1 ISR, called every 62.5 us (16 kHz fast loop)
 *           - fast state machines of M1, M2, M3 and M4
 *           - PWM load (LDOK) for both FlexPWM modules
 *           - software over-current check
 *           - FreeMASTER recorder
 *
 * @param   void
 *
 * @return  none
 */
/* Placement: like AN14717, the fast-loop ISR is tagged so that it runs from
 * RAM in the CODE_IN_SRAM configuration. It executes 16000 times per second,
 * and in flash it would be the largest fast-path function fetched from flash.
 * AN14805 leaves its handlers in flash. */
FAST_FUNC_LIB
void ADC1_IRQHandler(void)

{

    /* ISR execution counter, readable over FreeMASTER */
    g_ui32Adc1IsrCnt++;

    /* Start the instrumented region after the ISR execution counter update.
     * The second SysTick read ends it before the timing-result stores. */
    MEAS_DECL(ui32IsrStartVal);
    MEAS_START(ui32IsrStartVal);


#if ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) || \
     (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
    /* Cross-block PWM sync snapshot. Sample the two SM0 period counters as close
    * together as possible. The raw difference includes the read latency
    * between FLEXPWM0 and the EXT_FORCE-synced slave FLEXPWM1; it is not
    * corrected for a counter rollover between the reads. CNT is a
     * 16-bit signed center-aligned counter (INIT=-(modulo/2)..VAL1=modulo/2-1). */
    {
        int16_t i16Cnt0 = (int16_t)FLEXPWM0->SM[0].CNT;
        int16_t i16Cnt1 = (int16_t)FLEXPWM1->SM[0].CNT;
        int16_t i16Diff = (int16_t)(i16Cnt1 - i16Cnt0);
        uint16_t u16Abs = (i16Diff < 0) ? (uint16_t)(-i16Diff) : (uint16_t)i16Diff;

        g_i16SyncCnt0Master = i16Cnt0;
        g_i16SyncCnt1Slave  = i16Cnt1;
        g_i16SyncCntDiff    = i16Diff;
        if (u16Abs > g_u16SyncMaxAbsCntDiff)
        {
            g_u16SyncMaxAbsCntDiff = u16Abs;
        }
    }
#endif

#if (((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) && DENGFOC_4M_MIRROR_FORCE_SCALAR) || \
     ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT) && DENGFOC_4M_INDEPENDENT_FORCE_SCALAR))
#if DENGFOC_MOTOR_MODE_HAS_M1
    g_sM1Drive.eControl = kControlMode_Scalar;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    g_sM2Drive.eControl = kControlMode_Scalar;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    g_sM3Drive.eControl = kControlMode_Scalar;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    g_sM4Drive.eControl = kControlMode_Scalar;
#endif
#endif

    /* Per-motor CPU load: each motor fast state machine is timed separately
     * with a free-running SysTick read-difference around its
     * SM_StateMachineFast call. Each timed region sits in its own block so the
     * block-local declarations do not collide across the four calls.
     *
     * The four timed regions are wrapped in one DisableGlobalIRQ /
     * EnableGlobalIRQ critical section, as in the dual-PMSM application note
     * AN14717, so that no other interrupt can be charged to a per-motor
     * region. The whole-ISR timer started above stays outside this critical
     * section. */
    {
        uint32_t ui32MeasPrimask = DisableGlobalIRQ();

    /* Each region uses MEAS_START / MEAS_STOP, which carry compiler barriers
     * so the SysTick reads cannot be moved across the measured work. See the
     * timed region macros near the top of this file. */
    /* The four timed blocks below are emitted in service order, and each one
     * stores into its own motor's counters, so the FreeMASTER variables can be
     * read per motor. The LPADC command chain in mc_periph_init.c converts the
     * motors in this same order, which is what makes each motor pop its own
     * ADC result. */
#define MEAS_FAST_BLOCK_M1()                                                                                     \
    do                                                                                                           \
    {                                                                                                            \
        MEAS_DECL(ui32Start);                                                                                    \
        MEAS_START(ui32Start);                                                                                   \
        SM_StateMachineFast(&g_sM1Ctrl);                                                                          \
        MEAS_STOP(ui32Start, g_ui32NumberOfCycles);                                                              \
        g_ui32MaxNumberOfCycles =                                                                                \
            g_ui32NumberOfCycles > g_ui32MaxNumberOfCycles ? g_ui32NumberOfCycles : g_ui32MaxNumberOfCycles;     \
    } while (0)

#define MEAS_FAST_BLOCK_M2()                                                                                     \
    do                                                                                                           \
    {                                                                                                            \
        MEAS_DECL(ui32Start);                                                                                    \
        MEAS_START(ui32Start);                                                                                   \
        SM_StateMachineFast(&g_sM2Ctrl);                                                                          \
        MEAS_STOP(ui32Start, g_ui32M2NumberOfCycles);                                                            \
        g_ui32M2MaxNumberOfCycles = g_ui32M2NumberOfCycles > g_ui32M2MaxNumberOfCycles                           \
                                        ? g_ui32M2NumberOfCycles                                                 \
                                        : g_ui32M2MaxNumberOfCycles;                                             \
    } while (0)

#define MEAS_FAST_BLOCK_M3()                                                                                     \
    do                                                                                                           \
    {                                                                                                            \
        MEAS_DECL(ui32Start);                                                                                    \
        MEAS_START(ui32Start);                                                                                   \
        SM_StateMachineFast(&g_sM3Ctrl);                                                                          \
        MEAS_STOP(ui32Start, g_ui32M3NumberOfCycles);                                                            \
        g_ui32M3MaxNumberOfCycles = g_ui32M3NumberOfCycles > g_ui32M3MaxNumberOfCycles                           \
                                        ? g_ui32M3NumberOfCycles                                                 \
                                        : g_ui32M3MaxNumberOfCycles;                                             \
    } while (0)

#define MEAS_FAST_BLOCK_M4()                                                                                     \
    do                                                                                                           \
    {                                                                                                            \
        MEAS_DECL(ui32Start);                                                                                    \
        MEAS_START(ui32Start);                                                                                   \
        SM_StateMachineFast(&g_sM4Ctrl);                                                                          \
        MEAS_STOP(ui32Start, g_ui32M4NumberOfCycles);                                                            \
        g_ui32M4MaxNumberOfCycles = g_ui32M4NumberOfCycles > g_ui32M4MaxNumberOfCycles                           \
                                        ? g_ui32M4NumberOfCycles                                                 \
                                        : g_ui32M4MaxNumberOfCycles;                                             \
    } while (0)

    /* Service order M1, M2, M3, M4. It must match the LPADC command chain in
     * mc_periph_init.c, because RESFIFO is pop-on-read and the Nth pop belongs
     * to the Nth converted motor. */
#if DENGFOC_MOTOR_MODE_HAS_M1
    MEAS_FAST_BLOCK_M1();
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    MEAS_FAST_BLOCK_M2();
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    MEAS_FAST_BLOCK_M3();
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    MEAS_FAST_BLOCK_M4();
#endif

        EnableGlobalIRQ(ui32MeasPrimask);
    }

#if ((DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_DUAL) || (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_QUAD))
    /* Active motors share buffered PWM submodules. Commit the affected PWM
     * peripherals after all enabled state machines have written compare registers. */
    g_sM1Pwm3ph.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_LDOK_MASK;
#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    g_sM1Pwm3phMirror.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_LDOK_MASK;
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT)
    g_sM3Pwm3ph.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_LDOK_MASK;
#endif
#endif

#if (DENGFOC_SW_OC_ENABLE != 0U)
    /* Software phase over-current check on the currents just sampled. */
    SwOcFastCheck();
#endif

    DENGFOC_HMI_UpdatePowerAdcSample();


    /* Call FreeMASTER recorder */
    FMSTR_Recorder(0);

    /* -----------------------------------------------------------------
     * Clear ADC1 FIFO after the motor-control code has consumed its sample.
     *
     * IMPORTANT:
     * - ADC1->RESFIFO is a pop-on-read register.
     * - Testing FIFO state via RESFIFO[VALID] is unsafe because that probe read
     *   already pops one entry on this device family.
     * - Use FCTRL.FCOUNT instead, then pop remaining entries deliberately.
     *
    * This avoids accidentally double-reading / discarding a motor's phase
     * current sample, which can corrupt current reconstruction and destabilize
     * scalar / FOC control.
     * ----------------------------------------------------------------- */
    while (ADC1->FCTRL & ADC_FCTRL_FCOUNT_MASK)
    {
        (void)ADC1->RESFIFO;
    }

    /* Same for ADC0. In normal operation each motor pops exactly one ADC0
     * entry, so the FIFO is already empty and this costs one register read.
     * Draining it keeps a missed or extra conversion from shifting the ADC0
     * entries of all motors by one period (AN14717 and AN14805 also empty
     * both result FIFOs every period). */
    while (ADC0->FCTRL & ADC_FCTRL_FCOUNT_MASK)
    {
        (void)ADC0->RESFIFO;
    }

    /* Finalize timing: elapsed ticks between the two SysTick reads, then
     * latch the running maximum. This value includes the four state machines
     * and the shared overhead, and is the figure to compare with the 15000-tick
     * fast-loop period. */
    MEAS_STOP(ui32IsrStartVal, g_ui32IsrNumberOfCycles);
    s_ui32FastIsrAccumulatedCycles += g_ui32IsrNumberOfCycles;
    g_ui32IsrMaxNumberOfCycles =
        g_ui32IsrNumberOfCycles > g_ui32IsrMaxNumberOfCycles ? g_ui32IsrNumberOfCycles : g_ui32IsrMaxNumberOfCycles;

    /* Add empty instructions for correct interrupt flag clearing */
    M1_END_OF_ISR;
    
}


/*!
 * @brief   CTIMER0 ISR, called every 1 ms (slow loop)
 *           - software over-current hold timer and HMI (buttons, SLCD)
 *           - slow state machines (speed loop) of M1, M2, M3 and M4
 *           - RGB LED state indication and FreeMASTER recorder
 *
 * @param   void
 *
 * @return  none
 */
/* Placement: like AN14717, the slow-loop ISR is tagged RAM_FUNC_LIB, so it runs
 * from RAM in the CODE_IN_SRAM configuration. */
RAM_FUNC_LIB
void CTIMER0_IRQHandler(void)

{

    static int16_t ui16i = 0;

    /* Slow-loop ISR execution counter, readable over FreeMASTER */
    g_ui32Ctimer0IsrCnt++;

    /* Start slow-loop timing after the ISR execution counter update.
     * The second SysTick read ends it before the timing-result stores. */
    uint32_t ui32MeasPrimask = DisableGlobalIRQ();
    uint32_t ui32FastCyclesBefore = s_ui32FastIsrAccumulatedCycles;
    MEAS_DECL(ui32SlowIsrStartVal);
    MEAS_START(ui32SlowIsrStartVal);
    EnableGlobalIRQ(ui32MeasPrimask);

#if (DENGFOC_SW_OC_ENABLE != 0U)
    SwOcSlowTick();
#endif

    DENGFOC_HMI_SlowTick1ms();

#if DENGFOC_DUAL_M2_FOLLOW_M1
    DualMotorMirrorM1Command();
#endif

#if (((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) && DENGFOC_4M_MIRROR_FORCE_SCALAR) || \
     ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT) && DENGFOC_4M_INDEPENDENT_FORCE_SCALAR))
#if DENGFOC_MOTOR_MODE_HAS_M1
    g_sM1Drive.eControl = kControlMode_Scalar;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    g_sM2Drive.eControl = kControlMode_Scalar;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    g_sM3Drive.eControl = kControlMode_Scalar;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    g_sM4Drive.eControl = kControlMode_Scalar;
#endif
#endif

    /* Per-motor slow-loop CPU load: same SysTick method as the fast loop, one
     * timed region per motor.
     *
     * Each timed region masks interrupts. The slow loop runs at NVIC priority 2
     * and the fast ADC1 loop at priority 0, so without masking a fast-loop
     * interrupt inside the region would be charged to the slow loop. AN14717
     * avoids this by calling its slow state machines from the fast ISR with
    * interrupts disabled. Each masked window delays any pending fast-loop
    * interrupt; include this latency when checking the PWM deadline. */
#if DENGFOC_MOTOR_MODE_HAS_M1
    /* M1 Slow StateMachine call */
    {
        uint32_t ui32Primask = DisableGlobalIRQ();
        uint32_t ui32Start   = SYSTICK_VAL_NOW();
        SM_StateMachineSlow(&g_sM1Ctrl);
        g_ui32M1SlowNumberOfCycles = SYSTICK_ELAPSED(ui32Start, SYSTICK_VAL_NOW());
        EnableGlobalIRQ(ui32Primask);
    }
    g_ui32M1SlowMaxNumberOfCycles = g_ui32M1SlowNumberOfCycles > g_ui32M1SlowMaxNumberOfCycles
                                        ? g_ui32M1SlowNumberOfCycles
                                        : g_ui32M1SlowMaxNumberOfCycles;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    /* M2 Slow StateMachine call */
    {
        uint32_t ui32Primask = DisableGlobalIRQ();
        uint32_t ui32Start   = SYSTICK_VAL_NOW();
        SM_StateMachineSlow(&g_sM2Ctrl);
        g_ui32M2SlowNumberOfCycles = SYSTICK_ELAPSED(ui32Start, SYSTICK_VAL_NOW());
        EnableGlobalIRQ(ui32Primask);
    }
    g_ui32M2SlowMaxNumberOfCycles = g_ui32M2SlowNumberOfCycles > g_ui32M2SlowMaxNumberOfCycles
                                        ? g_ui32M2SlowNumberOfCycles
                                        : g_ui32M2SlowMaxNumberOfCycles;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    /* M3 Slow StateMachine call */
    {
        uint32_t ui32Primask = DisableGlobalIRQ();
        uint32_t ui32Start   = SYSTICK_VAL_NOW();
        SM_StateMachineSlow(&g_sM3Ctrl);
        g_ui32M3SlowNumberOfCycles = SYSTICK_ELAPSED(ui32Start, SYSTICK_VAL_NOW());
        EnableGlobalIRQ(ui32Primask);
    }
    g_ui32M3SlowMaxNumberOfCycles = g_ui32M3SlowNumberOfCycles > g_ui32M3SlowMaxNumberOfCycles
                                        ? g_ui32M3SlowNumberOfCycles
                                        : g_ui32M3SlowMaxNumberOfCycles;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    /* M4 Slow StateMachine call */
    {
        uint32_t ui32Primask = DisableGlobalIRQ();
        uint32_t ui32Start   = SYSTICK_VAL_NOW();
        SM_StateMachineSlow(&g_sM4Ctrl);
        g_ui32M4SlowNumberOfCycles = SYSTICK_ELAPSED(ui32Start, SYSTICK_VAL_NOW());
        EnableGlobalIRQ(ui32Primask);
    }
    g_ui32M4SlowMaxNumberOfCycles = g_ui32M4SlowNumberOfCycles > g_ui32M4SlowMaxNumberOfCycles
                                        ? g_ui32M4SlowNumberOfCycles
                                        : g_ui32M4SlowMaxNumberOfCycles;
#endif

    UpdatePwmDiagnosticSnapshot();


    uint16_t ui16PrimaryAppState;
#if DENGFOC_MOTOR_MODE_HAS_M1
    ui16PrimaryAppState = M1_GetAppState();
#else
    ui16PrimaryAppState = M2_GetAppState();
#endif

    /* If in STOP state turn on RED */
    if (ui16PrimaryAppState == 2U)
    {
        /* Red LED on */
        GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, 0U);
        /* Green LED off */
        GPIO_PinWrite(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, 1U);
    }

    /* If in FAULT state RED blinking*/
    else if (ui16PrimaryAppState == 0U)
    {
        if (ui16i-- < 0)
        {
            LED_RED_TOGGLE();
            bDemoModeSpeed = FALSE;
            ui16i = 125;
        }
        /* Green LED off */
        GPIO_PinWrite(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, 1U);
    }

    /* If in RUN or INIT state turn on green */
    else
    {
        /* Red LED off */
        GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, 1U);
        /* Green LED on */
        GPIO_PinWrite(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, 0U);
    }


    /* Call FreeMASTER recorder */
    FMSTR_Recorder(0);

    /* Clear the match interrupt flag. */
    CTIMER0->IR |= CTIMER_IR_MR0INT(1U);

    /* Keep the timestamp and fast accumulator in the same interrupt window. */
    ui32MeasPrimask = DisableGlobalIRQ();
    MEAS_DECL(ui32SlowIsrStopVal);
    MEAS_START(ui32SlowIsrStopVal);
    g_ui32SlowIsrNumberOfCycles = SYSTICK_ELAPSED(ui32SlowIsrStartVal, ui32SlowIsrStopVal);
    uint32_t ui32FastCyclesAfter = s_ui32FastIsrAccumulatedCycles;
    uint32_t ui32FastCount = g_ui32Adc1IsrCnt;
    EnableGlobalIRQ(ui32MeasPrimask);

    g_ui32SlowIsrCpuNumberOfCycles =
        g_ui32SlowIsrNumberOfCycles - (uint32_t)(ui32FastCyclesAfter - ui32FastCyclesBefore);
    g_ui32SlowIsrMaxNumberOfCycles = g_ui32SlowIsrNumberOfCycles > g_ui32SlowIsrMaxNumberOfCycles
                                         ? g_ui32SlowIsrNumberOfCycles
                                         : g_ui32SlowIsrMaxNumberOfCycles;

    g_sCpuLoad.ui32SlowCountBegin = g_ui32Ctimer0IsrCnt;
    g_sCpuLoad.ui32FastCount = ui32FastCount;
    g_sCpuLoad.ui32FastCycles = ui32FastCyclesAfter;
    g_sCpuLoad.ui32SlowCycles += g_ui32SlowIsrCpuNumberOfCycles;
    g_sCpuLoad.ui32ElapsedCycles += SYSTICK_ELAPSED(s_ui32PreviousSlowTimestamp, ui32SlowIsrStopVal);
    s_ui32PreviousSlowTimestamp = ui32SlowIsrStopVal;
    g_sCpuLoad.ui32SlowCountEnd = g_ui32Ctimer0IsrCnt;

    /* Add empty instructions for correct interrupt flag clearing */
    M1_END_OF_ISR;
    
}


#if (DENGFOC_SW_OC_ENABLE != 0U)
/*!
 * @brief Returns the largest absolute phase current of one motor (frac16).
 */
static int32_t SwOcPeak(const GMCLIB_3COOR_T_F16 *psIABC)
{
    int32_t i32A = (int32_t)psIABC->f16A;
    int32_t i32B = (int32_t)psIABC->f16B;
    int32_t i32C = (int32_t)psIABC->f16C;
    int32_t i32Peak;

    i32A    = (i32A < 0) ? -i32A : i32A;
    i32B    = (i32B < 0) ? -i32B : i32B;
    i32C    = (i32C < 0) ? -i32C : i32C;
    i32Peak = (i32A > i32B) ? i32A : i32B;
    return (i32C > i32Peak) ? i32C : i32Peak;
}

/*!
 * @brief Checks one motor and returns 1 when it has exceeded the limit for
 *        DENGFOC_SW_OC_FILTER_COUNT consecutive fast-loop samples.
 *
 * Only motors in RUN, outside the CALIB sub-state, are checked: in STOP and
 * FAULT the PWM outputs are off, and before CALIB has finished the current
 * offsets are not valid, so the computed current would be meaningless.
 */
static uint16_t SwOcCheckMotor(uint16_t ui16Index, const sm_app_ctrl_t *psCtrl, run_substate_t eRunState,
                               const GMCLIB_3COOR_T_F16 *psIABC)
{
    int32_t i32Peak;

    if ((psCtrl->eState != kSM_AppRun) || (eRunState == kRunState_Calib))
    {
        s_ui16SwOcCount[ui16Index] = 0U;
        return 0U;
    }

    i32Peak = SwOcPeak(psIABC);
    if (i32Peak <= (int32_t)SW_OC_LIMIT_F16)
    {
        s_ui16SwOcCount[ui16Index] = 0U;
        return 0U;
    }

    if (++s_ui16SwOcCount[ui16Index] < DENGFOC_SW_OC_FILTER_COUNT)
    {
        return 0U;
    }

    g_u16SwOcTripMotor   = (uint16_t)(ui16Index + 1U);
    g_fltSwOcTripCurrent = ((float)i32Peak / 32768.0F) * M1_I_MAX;
    return 1U;
}

/*!
 * @brief Sends one motor to FAULT and records the over-current fault.
 */
static void SwOcFaultMotor(sm_app_ctrl_t *psCtrl, mcdef_pmsm_t *psDrive)
{
    FAULT_SET(psDrive->sFaultIdCaptured, FAULT_I_DCBUS_OVER);
    psCtrl->uiCtrl |= SM_CTRL_FAULT;
}

/*!
 * @brief Software phase over-current protection, fast part.
 *
 * Called at the end of the ADC1 fast-loop interrupt, after the four state
 * machines have updated the phase currents. On a trip it disables all PWM
 * outputs at once, drives MOTOR_EN low (V3pro 10 V gate-driver supply off),
 * and requests FAULT for every enabled motor. The state machines then keep
 * the PWM outputs disabled and release the fault 2 s after it has gone.
 *
 * noinline is required. GCC ignores section attributes when it inlines, so at
 * -O3 this function would be folded into ADC1_IRQHandler and placed with it in
 * the 8 KB SRAMX0 (FAST_FUNC_LIB), which does not have room for it in the
 * CODE_IN_SRAM configurations. Kept out of line, it stays in .ramfunc (SRAM);
 * the cost is one call per fast-loop period.
 */
RAM_FUNC_LIB __attribute__((noinline))
static void SwOcFastCheck(void)
{
    uint16_t ui16Trip = 0U;

    if (g_u16SwOcHoldMs != 0U)
    {
        /* Already tripped: MOTOR_EN is held low by SwOcSlowTick(). */
        return;
    }

#if DENGFOC_MOTOR_MODE_HAS_M1
    ui16Trip |= SwOcCheckMotor(0U, &g_sM1Ctrl, g_eM1StateRun, &g_sM1Drive.sFocPMSM.sIABCFrac);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    ui16Trip |= SwOcCheckMotor(1U, &g_sM2Ctrl, g_eM2StateRun, &g_sM2Drive.sFocPMSM.sIABCFrac);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    ui16Trip |= SwOcCheckMotor(2U, &g_sM3Ctrl, g_eM3StateRun, &g_sM3Drive.sFocPMSM.sIABCFrac);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    ui16Trip |= SwOcCheckMotor(3U, &g_sM4Ctrl, g_eM4StateRun, &g_sM4Drive.sFocPMSM.sIABCFrac);
#endif

    if (ui16Trip == 0U)
    {
        return;
    }

    /* 1. Stop switching immediately. With the outputs disabled, the 10 kohm
     *    pull-downs on the V3pro hold the FD6287 inputs low, which keeps the
     *    low-side MOSFETs on until the gate-driver supply is removed. */
    g_sM1Pwm3ph.pui32PwmBaseAddress->OUTEN = 0U;
#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    g_sM1Pwm3phMirror.pui32PwmBaseAddress->OUTEN = 0U;
#elif (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT)
    g_sM3Pwm3ph.pui32PwmBaseAddress->OUTEN = 0U;
#endif

    /* 2. Switch off the 10 V gate-driver supply of both V3pro boards. With the
     *    FD6287 unpowered, all six MOSFETs of every channel are off. */
    GPIO_PinWrite(BOARD_INITPINS_EN_GATE_GPIO, BOARD_INITPINS_EN_GATE_GPIO_PIN, 0U);
    g_u16SwOcHoldMs = DENGFOC_SW_OC_HOLD_MS;
    g_u32SwOcTripCount++;

    /* 3. MOTOR_EN is shared, so every enabled motor goes to FAULT. */
#if DENGFOC_MOTOR_MODE_HAS_M1
    SwOcFaultMotor(&g_sM1Ctrl, &g_sM1Drive);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    SwOcFaultMotor(&g_sM2Ctrl, &g_sM2Drive);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    SwOcFaultMotor(&g_sM3Ctrl, &g_sM3Drive);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    SwOcFaultMotor(&g_sM4Ctrl, &g_sM4Drive);
#endif
}

/*!
 * @brief Software phase over-current protection, 1 ms part.
 *
 * Counts down the MOTOR_EN hold time and drives MOTOR_EN high again when it
 * expires. DENGFOC_SW_OC_HOLD_MS is shorter than the 2 s fault release time,
 * so the gate-driver supply is back before the motors leave FAULT.
 */
RAM_FUNC_LIB
static void SwOcSlowTick(void)
{
    uint32_t ui32Primask = DisableGlobalIRQ();

    if (g_u16SwOcHoldMs != 0U)
    {
        g_u16SwOcHoldMs--;
        if (g_u16SwOcHoldMs == 0U)
        {
            GPIO_PinWrite(BOARD_INITPINS_EN_GATE_GPIO, BOARD_INITPINS_EN_GATE_GPIO_PIN, 1U);
        }
    }

    EnableGlobalIRQ(ui32Primask);
}
#endif /* DENGFOC_SW_OC_ENABLE */

/*!
 * @brief Copies FlexPWM0 registers and the PWM driver objects of M2 (and of
 *        M3/M4 in the four-motor build) to the FreeMASTER read-only variables.
 *        Called every 1 ms from the slow loop.
 */
static void UpdatePwmDiagnosticSnapshot(void)
{
    PWM_Type *pPwmBase = g_sM1Pwm3ph.pui32PwmBaseAddress;

    if (pPwmBase != NULL)
    {
        g_u16PwmDiagOuten    = pPwmBase->OUTEN;
        g_u16PwmDiagMctrl    = pPwmBase->MCTRL;
        g_u16PwmDiagSm0Ctrl2 = pPwmBase->SM[0].CTRL2;
        g_u16PwmDiagSm1Ctrl2 = pPwmBase->SM[1].CTRL2;
        g_u16PwmDiagSm2Ctrl2 = pPwmBase->SM[2].CTRL2;

        g_i16PwmDiagSm0Val2 = (int16_t)pPwmBase->SM[0].VAL2;
        g_i16PwmDiagSm0Val3 = (int16_t)pPwmBase->SM[0].VAL3;
        g_i16PwmDiagSm0Val4 = (int16_t)pPwmBase->SM[0].VAL4;
        g_i16PwmDiagSm0Val5 = (int16_t)pPwmBase->SM[0].VAL5;
        g_i16PwmDiagSm1Val2 = (int16_t)pPwmBase->SM[1].VAL2;
        g_i16PwmDiagSm1Val3 = (int16_t)pPwmBase->SM[1].VAL3;
        g_i16PwmDiagSm1Val4 = (int16_t)pPwmBase->SM[1].VAL4;
        g_i16PwmDiagSm1Val5 = (int16_t)pPwmBase->SM[1].VAL5;
        g_i16PwmDiagSm2Val2 = (int16_t)pPwmBase->SM[2].VAL2;
        g_i16PwmDiagSm2Val3 = (int16_t)pPwmBase->SM[2].VAL3;
        g_i16PwmDiagSm2Val4 = (int16_t)pPwmBase->SM[2].VAL4;
        g_i16PwmDiagSm2Val5 = (int16_t)pPwmBase->SM[2].VAL5;

        g_u32PwmDiagM2PsUabcAddr = (uint32_t)g_sM2Pwm3ph.psUABC;
        g_u32PwmDiagM2DutyAddr   = (uint32_t)&g_sM2Drive.sFocPMSM.sDutyABC;
        g_u16PwmDiagM2OutputSide = g_sM2Pwm3ph.ui16PwmOutputSide;
        g_u16PwmDiagM2SubNums    = (uint16_t)(g_sM2Pwm3ph.ui16PhASubNum |
                                             (g_sM2Pwm3ph.ui16PhBSubNum << 4U) |
                                             (g_sM2Pwm3ph.ui16PhCSubNum << 8U));
        if (g_sM2Pwm3ph.psUABC != NULL)
        {
            g_i16PwmDiagM2PtrDutyA = g_sM2Pwm3ph.psUABC->f16A;
            g_i16PwmDiagM2PtrDutyB = g_sM2Pwm3ph.psUABC->f16B;
            g_i16PwmDiagM2PtrDutyC = g_sM2Pwm3ph.psUABC->f16C;
        }
#if ((DENGFOC_MOTOR_MODE_HAS_M3) && (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
        g_u32PwmDiagM3PsUabcAddr = (uint32_t)g_sM3Pwm3ph.psUABC;
        g_u32PwmDiagM3DutyAddr   = (uint32_t)&g_sM3Drive.sFocPMSM.sDutyABC;
        g_u16PwmDiagM3OutputSide = g_sM3Pwm3ph.ui16PwmOutputSide;
        g_u16PwmDiagM3SubNums    = (uint16_t)(g_sM3Pwm3ph.ui16PhASubNum |
                                             (g_sM3Pwm3ph.ui16PhBSubNum << 4U) |
                                             (g_sM3Pwm3ph.ui16PhCSubNum << 8U));
        if (g_sM3Pwm3ph.psUABC != NULL)
        {
            g_i16PwmDiagM3PtrDutyA = g_sM3Pwm3ph.psUABC->f16A;
            g_i16PwmDiagM3PtrDutyB = g_sM3Pwm3ph.psUABC->f16B;
            g_i16PwmDiagM3PtrDutyC = g_sM3Pwm3ph.psUABC->f16C;
        }
#endif
#if ((DENGFOC_MOTOR_MODE_HAS_M4) && (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
        g_u32PwmDiagM4PsUabcAddr = (uint32_t)g_sM4Pwm3ph.psUABC;
        g_u32PwmDiagM4DutyAddr   = (uint32_t)&g_sM4Drive.sFocPMSM.sDutyABC;
        g_u16PwmDiagM4OutputSide = g_sM4Pwm3ph.ui16PwmOutputSide;
        g_u16PwmDiagM4SubNums    = (uint16_t)(g_sM4Pwm3ph.ui16PhASubNum |
                                             (g_sM4Pwm3ph.ui16PhBSubNum << 4U) |
                                             (g_sM4Pwm3ph.ui16PhCSubNum << 8U));
        if (g_sM4Pwm3ph.psUABC != NULL)
        {
            g_i16PwmDiagM4PtrDutyA = g_sM4Pwm3ph.psUABC->f16A;
            g_i16PwmDiagM4PtrDutyB = g_sM4Pwm3ph.psUABC->f16B;
            g_i16PwmDiagM4PtrDutyC = g_sM4Pwm3ph.psUABC->f16C;
        }
#endif
    }
}

#if DENGFOC_DUAL_M2_FOLLOW_M1
static void DualMotorMirrorM1Command(void)
{
    bool_t bM1Switch = M1_GetAppSwitch();

    M2_SetAppSwitch(bM1Switch);
    g_sM2Drive.eControl                  = g_sM1Drive.eControl;
    g_sM2Drive.sMCATctrl.ui16PospeSensor = g_sM1Drive.sMCATctrl.ui16PospeSensor;
    g_sM2Drive.sSpeed.fltSpeedCmd        = g_sM1Drive.sSpeed.fltSpeedCmd;
    g_sM2Drive.sScalarCtrl.fltFreqCmd    = g_sM1Drive.sScalarCtrl.fltFreqCmd;

    if (!bM1Switch)
    {
        bM2DemoModeSpeed = FALSE;
    }
}
#endif




/*!
 *@brief      Initialization of the GPIO pins
 *
 *@param      none
 *
 *@return     none
 */
static void BOARD_InitGPIO(void)
{
    /* Init output LED GPIO */
    LED_RED_INIT(LOGIC_LED_OFF);
    LED_GREEN_INIT(LOGIC_LED_OFF);
    LED_BLUE_INIT(LOGIC_LED_OFF);
    
    /* Switch off all LEDs */
    GPIO_PinWrite(BOARD_LED_RED_GPIO, BOARD_LED_RED_GPIO_PIN, 1U);
    GPIO_PinWrite(BOARD_LED_BLUE_GPIO, BOARD_LED_BLUE_GPIO_PIN, 1U);
    GPIO_PinWrite(BOARD_LED_GREEN_GPIO, BOARD_LED_GREEN_GPIO_PIN, 1U);

  
}


/*!
 *@brief      SysTick initialization for CPU cycle measurement
 *
 *@param      none
 *
 *@return     none
 */
static void BOARD_InitSysTick(void)
{
    /* Initialize SysTick core timer to run free */
    /* Set period to maximum value 2^24*/
    SysTick->LOAD = 0xFFFFFF;

    /*Clock source - System Clock*/
    SysTick->CTRL |= SysTick_CTRL_CLKSOURCE_Msk;

    /*Start Sys Timer*/
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}


/*!
 * @brief LPUART2 initialization for the FreeMASTER serial link (115200 bit/s)
 */
static void init_freemaster_lpuart(void)
{
    lpuart_config_t config;

    /*
     * config.baudRate_Bps = 115200U;
     * config.parityMode = kUART_ParityDisabled;
     * config.stopBitCount = kUART_OneStopBit;
     * config.txFifoWatermark = 0;
     * config.rxFifoWatermark = 1;
     * config.enableTx = false;
     * config.enableRx = false;
     */
    LPUART_GetDefaultConfig(&config);
    config.baudRate_Bps = 115200U;
    config.enableTx     = false;
    config.enableRx     = false;

    LPUART_Init((LPUART_Type *)BOARD_DEBUG_UART_BASEADDR, &config, BOARD_DEBUG_UART_CLK_FREQ);

    /* Register communication module used by FreeMASTER driver. */
    FMSTR_SerialSetBaseAddress((LPUART_Type *)BOARD_DEBUG_UART_BASEADDR);
}



/*!
 * @brief   static void BOARD_Init(void)
 *           - Initialization of clocks, pins and GPIO
 *
 * @param   void
 *
 * @return  none
 */
static void BOARD_Init(void)
{
    
    /* INPUTMUX0 peripheral is released from reset */
    RESET_PeripheralReset(kINPUTMUX0_RST_SHIFT_RSTn);
    /* Write to INPUTMUX0: Peripheral clock is enabled */
    CLOCK_EnableClock(kCLOCK_GateINPUTMUX0);    
    
    /* Init pins set in pin_mux file */
    BOARD_InitBootPins();
    
    /* Initialize clock configuration */
    BOARD_InitBootClocks();
    
    /* Init peripherals set in peripherals file */
    BOARD_InitBootPeripherals();
            
    /* Init GPIO pins */
    BOARD_InitGPIO();
    
    /* Release peripheral reset */
    RESET_ReleasePeripheralReset(kADC0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kADC1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kCTIMER1_RST_SHIFT_RSTn); /* CTIMER1 is not used by this application */
    RESET_ReleasePeripheralReset(kSLCD0_RST_SHIFT_RSTn);

    /* Attach peripheral clock.
     * ADC function clock = PLL1_DIV (PLL1 240 MHz / PLL1CLKDIV 4 = 60 MHz),
     * DivADC = 1 -> 60 MHz conversion clock. InitADC() repeats this setting. */
    CLOCK_SetClockDiv(kCLOCK_DivADC, 1u);
    CLOCK_AttachClk(kPll1ClkDiv_to_ADC);
    
    CLOCK_SetClockDiv(kCLOCK_DivCTIMER1, 1u);
    CLOCK_AttachClk(kFRO_HF_to_CTIMER1);
    
    /* attach 12 MHz clock to LPUART2 (FreeMASTER serial link) */
    CLOCK_SetClockDiv(kCLOCK_DivLPUART2, 1u);
    CLOCK_AttachClk(BOARD_DEBUG_UART_CLK_ATTACH);

    RESET_PeripheralReset(BOARD_DEBUG_UART_RST);
  
}

