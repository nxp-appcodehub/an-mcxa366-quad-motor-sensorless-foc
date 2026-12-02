/*
 * Copyright 2013 - 2015, Freescale Semiconductor, Inc.
 * Copyright 2016-2021, 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "mcdrv_adc_mcxa20.h"
#include "fsl_gpio.h"
#include "mc_periph_init.h"
#include "dengfoc_hmi.h"

#if (DENGFOC_POWER_ADC_ENABLE != 0U)
/* With the DC-bus divider in use the full scale is set by the adapter
 * network rather than by the inherited reference value, so the fallback
 * constant has to be re-derived against the same full scale. Both forms
 * mean 12 V, see the scale assignment in the state machines.
 *   12.0 / 36.3 * 32768 = 10832 */
#define DENGFOC_DCB_DEFAULT_FRAC16 ((uint16_t)10832U) /* 12 V / 36.3 V full-scale fallback. */
#else
#define DENGFOC_DCB_DEFAULT_FRAC16 ((uint16_t)6467U) /* 12 V / 60.8 V full-scale fallback. */
#endif

/*******************************************************************************
 * Definitions
 ******************************************************************************/

/*******************************************************************************
 * Local function prototypes
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/

static const uint16_t s_ui16ControlDcbVolt = DENGFOC_DCB_DEFAULT_FRAC16;

/* ADC result-fetch timing (four-motor build), one latched maximum and one
 * instantaneous value per motor, readable over FreeMASTER. It separates the
 * time spent fetching the ADC results from the FOC math. The ADC1 watermark
 * is configured for all enabled motors' current results before ISR entry.
 * These pop-on-read accesses do not wait for missing conversions. The
 * diagnostics include branch/read overhead and add a few cycles to the ISR. */
volatile uint32_t g_ui32M1AdcFetchCycles    = 0U;
volatile uint32_t g_ui32M1AdcFetchMaxCycles = 0U;
volatile uint32_t g_ui32M2AdcFetchCycles    = 0U;
volatile uint32_t g_ui32M2AdcFetchMaxCycles = 0U;
volatile uint32_t g_ui32M3AdcFetchCycles    = 0U;
volatile uint32_t g_ui32M3AdcFetchMaxCycles = 0U;
volatile uint32_t g_ui32M4AdcFetchCycles    = 0U;
volatile uint32_t g_ui32M4AdcFetchMaxCycles = 0U;

/* Same free-running read-difference method as the fast/slow loop timers in
 * main.c: SysTick automatically reloads from 0xFFFFFF and is not reset in
 * software while measuring. The masked VAL difference supports nested regions
 * shorter than 2^24 core-clock cycles. */
#define MCDRV_TICK_NOW()             (SysTick->VAL)
#define MCDRV_TICK_ELAPSED(a, b)     (((a) - (b)) & 0x00FFFFFFu)

/*******************************************************************************
 * Code
 ******************************************************************************/
/*!
 * @brief Reads and calculates 3 phase samples.
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
CURR_FUNC_LIB
void MCDRV_CurrGet(mcdrv_adc_t *this)
{
    GMCLIB_3COOR_T_F16 sIABCtemp;
    frac16_t f16MeasuredOut1;
    frac16_t f16MeasuredOut2;
    uint16_t ui16PhaseBCSwapped = 0U;

    /* Current sensing on the DengFOC adapter V1.1, with direct phase order:
     *   OUT1 current sense -> ui16AdcCurrA -> logical phase A current
     *   OUT2 current sense -> ui16AdcCurrB -> logical phase B current
     *   logical phase C current is reconstructed as -(A + B).
     * With B/C swapped, OUT2 supplies logical C and B is reconstructed instead.
     *
     * The ADC channels are configured in InitADC(). Both conversions are
     * started from the selected PWM trigger; ADC1 raises the ISR, and this
     * function consumes the matching ADC FIFO entries. The hardware M1/M2 pair
     * routes OUT1 on ADC0 and OUT2 on ADC1, while the M3/M4 pair routes OUT1
     * on ADC1 and OUT2 on ADC0.
     *
     * Both measured channels use offset-minus-sample polarity, which matches
     * the INA240A2 wiring of the V3pro. Keep this sign convention unless the
     * shunt or amplifier wiring is changed. */
#if (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_QUAD)
    {
        /* Time the FIFO fetch path, including converter selection and sample
         * stores. This does not measure ADC conversion time. */
        uint32_t ui32FetchStart = MCDRV_TICK_NOW();
        uint32_t ui32FetchTicks;

        if ((this == &g_sM1Curr3phDcBus) || (this == &g_sM2Curr3phDcBus))
        {
            this->ui16AdcCurrA = (uint16_t)((ADC0->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT1: current sample A */
            this->ui16AdcCurrB = (uint16_t)((ADC1->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT2: current sample B */
        }
        else
        {
            this->ui16AdcCurrA = (uint16_t)((ADC1->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT1: current sample A */
            this->ui16AdcCurrB = (uint16_t)((ADC0->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT2: current sample B */
        }

        ui32FetchTicks = MCDRV_TICK_ELAPSED(ui32FetchStart, MCDRV_TICK_NOW());

        if (this == &g_sM1Curr3phDcBus)
        {
            g_ui32M1AdcFetchCycles = ui32FetchTicks;
            if (ui32FetchTicks > g_ui32M1AdcFetchMaxCycles)
            {
                g_ui32M1AdcFetchMaxCycles = ui32FetchTicks;
            }
        }
        else if (this == &g_sM2Curr3phDcBus)
        {
            g_ui32M2AdcFetchCycles = ui32FetchTicks;
            if (ui32FetchTicks > g_ui32M2AdcFetchMaxCycles)
            {
                g_ui32M2AdcFetchMaxCycles = ui32FetchTicks;
            }
        }
        else if (this == &g_sM3Curr3phDcBus)
        {
            g_ui32M3AdcFetchCycles = ui32FetchTicks;
            if (ui32FetchTicks > g_ui32M3AdcFetchMaxCycles)
            {
                g_ui32M3AdcFetchMaxCycles = ui32FetchTicks;
            }
        }
        else
        {
            g_ui32M4AdcFetchCycles = ui32FetchTicks;
            if (ui32FetchTicks > g_ui32M4AdcFetchMaxCycles)
            {
                g_ui32M4AdcFetchMaxCycles = ui32FetchTicks;
            }
        }
    }
#elif DENGFOC_BOARD_PAIR_USES_M1_M2
    this->ui16AdcCurrA = (uint16_t)((ADC0->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT1: current sample A */
    this->ui16AdcCurrB = (uint16_t)((ADC1->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT2: current sample B */
#else
    this->ui16AdcCurrA = (uint16_t)((ADC1->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT1: current sample A */
    this->ui16AdcCurrB = (uint16_t)((ADC0->RESFIFO) & ADC_RESFIFO_D_MASK); /* OUT2: current sample B */
#endif

#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    /* Use the previously published DC-bus sample in the control chain.
     *
     * The sample is produced by ADC1 CMD5 and consumed by
     * DENGFOC_HMI_UpdatePowerAdcSample(), which runs later in the same
    * fast ISR, so the control uses the preceding interrupt's sample. The
    * firmware applies this one measurement to all enabled motors; it does not
    * measure the two V3pro supplies independently. Until the first sample
    * lands, or whenever a sample
     * is missed, the fallback constant is used, which carries the same
     * 12 V meaning as the OFF path. */
    if (0U != g_u16PowerAdcValid)
    {
        this->ui16AdcDCBVolt = g_u16PowerAdcRaw;
    }
    else
    {
        this->ui16AdcDCBVolt = s_ui16ControlDcbVolt;
    }
    *this->pf16UDcBus = (frac16_t)(this->ui16AdcDCBVolt);
#else
    /* DC-bus sampling is off (DENGFOC_POWER_ADC_ENABLE = 0U): use the fixed
     * 12 V value. */
    this->ui16AdcDCBVolt = s_ui16ControlDcbVolt;
    *this->pf16UDcBus = (frac16_t)(this->ui16AdcDCBVolt);
#endif

    f16MeasuredOut1 = MLIB_Sub_F16((frac16_t)(this->sCurrSec45.ui16OffsetPhaA), (frac16_t)(this->ui16AdcCurrA));
    f16MeasuredOut2 = MLIB_Sub_F16((frac16_t)(this->sCurrSec45.ui16OffsetPhaB), (frac16_t)(this->ui16AdcCurrB));

    if (((this == &g_sM1Curr3phDcBus) && (DENGFOC_4M_ACTIVE_M1_REVERSE_PHASE_ORDER != 0U)) ||
        ((this == &g_sM2Curr3phDcBus) && (DENGFOC_4M_ACTIVE_M2_REVERSE_PHASE_ORDER != 0U)) ||
        ((this == &g_sM3Curr3phDcBus) && (DENGFOC_4M_ACTIVE_M3_REVERSE_PHASE_ORDER != 0U)) ||
        ((this == &g_sM4Curr3phDcBus) && (DENGFOC_4M_ACTIVE_M4_REVERSE_PHASE_ORDER != 0U)))
    {
        ui16PhaseBCSwapped = 1U;
    }

    if (ui16PhaseBCSwapped != 0U)
    {
        sIABCtemp.f16A = f16MeasuredOut1;
        sIABCtemp.f16C = f16MeasuredOut2;
        sIABCtemp.f16B = MLIB_Neg_F16(MLIB_AddSat_F16(sIABCtemp.f16A, sIABCtemp.f16C));
    }
    else
    {
        sIABCtemp.f16A = f16MeasuredOut1;
        sIABCtemp.f16B = f16MeasuredOut2;
        sIABCtemp.f16C = MLIB_Neg_F16(MLIB_AddSat_F16(sIABCtemp.f16A, sIABCtemp.f16B));
    }

    /* pass measured phase currents to the main module structure */
    this->psIABC->f16A = sIABCtemp.f16A;
    this->psIABC->f16B = sIABCtemp.f16B;
    this->psIABC->f16C = sIABCtemp.f16C;
}

/*!
 * @brief Initializes phase current channel offset measurement
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
void MCDRV_Curr3Ph2ShCalibInit(mcdrv_adc_t *this)
{
    /* clear offset values */
    this->sCurrSec16.ui16OffsetPhaB = 0U;
    this->sCurrSec16.ui16OffsetPhaC = 0U;
    this->sCurrSec23.ui16OffsetPhaA = 0U;
    this->sCurrSec23.ui16OffsetPhaC = 0U;
    this->sCurrSec45.ui16OffsetPhaA = 0U;
    this->sCurrSec45.ui16OffsetPhaB = 0U;

    this->sCurrSec16.ui16CalibPhaB = 0U;
    this->sCurrSec16.ui16CalibPhaC = 0U;
    this->sCurrSec23.ui16CalibPhaA = 0U;
    this->sCurrSec23.ui16CalibPhaC = 0U;
    this->sCurrSec45.ui16CalibPhaA = 0U;
    this->sCurrSec45.ui16CalibPhaB = 0U;

    /* initialize offset filters */
    this->sCurrSec16.ui16FiltPhaB.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec16.ui16FiltPhaC.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec23.ui16FiltPhaA.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec23.ui16FiltPhaC.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec45.ui16FiltPhaA.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec45.ui16FiltPhaB.u16Sh = this->ui16OffsetFiltWindow;

    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec16.ui16FiltPhaB);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec16.ui16FiltPhaC);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec23.ui16FiltPhaA);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec23.ui16FiltPhaC);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec45.ui16FiltPhaA);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec45.ui16FiltPhaB);
}

RAM_FUNC_COLD
void MCDRV_Curr3Ph2ShChanAssign(mcdrv_adc_t *this)
{
    (void)this;
}


/*!
 * @brief Compatibility hook; MCDRV_CurrGet() already reconstructs the currents.
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
FAST_FUNC_LIB
void MCDRV_Curr3Ph2ShGet(mcdrv_adc_t *this)
{
    (void)this;
}

/*!
 * @brief Function reads current samples and filters them for offset calibration
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
RAM_FUNC_LIB
void MCDRV_Curr3Ph2ShCalib(mcdrv_adc_t *this)
{
    frac16_t f16CalibA;
    frac16_t f16CalibB;

    /* IMPORTANT - ISR execution order in M1_StateRunFast():
     *
     *   1. M1_MCDRV_CURR_3PH_VOLT_DCB_GET() -> MCDRV_CurrGet()
     *      reads the ADC0 and ADC1 FIFOs (OUT1 -> ui16AdcCurrA,
     *      OUT2 -> ui16AdcCurrB, see MCDRV_CurrGet()).
     *
     *   2. Sub-state dispatch -> M1_StateRunCalibFast() -> here (MCDRV_Curr3Ph2ShCalib())
     *
     * Both FIFOs have already been read in step 1, and reading an empty FIFO
     * returns 0, which would corrupt the offset calibration. This function
     * therefore uses the values stored in ui16AdcCurrA/B by MCDRV_CurrGet()
     * and does not read the FIFOs.
     */

    f16CalibA = GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrA), &this->sCurrSec45.ui16FiltPhaA);
    f16CalibB = GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrB), &this->sCurrSec45.ui16FiltPhaB);

    /* Store OUT1/OUT2 offsets in the A/B slots, before logical B/C remapping.
     * The unused third offset stays zero. */
    this->sCurrSec23.ui16CalibPhaA = f16CalibA;
    this->sCurrSec45.ui16CalibPhaA = f16CalibA;

    this->sCurrSec16.ui16CalibPhaB = f16CalibB;
    this->sCurrSec45.ui16CalibPhaB = f16CalibB;

    this->sCurrSec16.ui16CalibPhaC = 0U;
    this->sCurrSec23.ui16CalibPhaC = 0U;
}

/*!
 * @brief Function passes measured offset values to main structure
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
RAM_FUNC_LIB
void MCDRV_Curr3Ph2ShCalibSet(mcdrv_adc_t *this)
{
    /* Phase B offset */
    this->sCurrSec16.ui16OffsetPhaB = this->sCurrSec16.ui16CalibPhaB;
    this->sCurrSec45.ui16OffsetPhaB = this->sCurrSec45.ui16CalibPhaB;

    /* Phase A offset */
    this->sCurrSec23.ui16OffsetPhaA = this->sCurrSec23.ui16CalibPhaA;
    this->sCurrSec45.ui16OffsetPhaA = this->sCurrSec45.ui16CalibPhaA;

    /* Unused third offset; logical B/C remapping is done in MCDRV_CurrGet. */
    this->sCurrSec16.ui16OffsetPhaC = 0U;
    this->sCurrSec23.ui16OffsetPhaC = 0U;
}

/*!
 * @brief Passes the last valid DC-bus sample, or the fixed 12 V fallback.
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
RAM_FUNC_LIB
void MCDRV_VoltDcBusGet(mcdrv_adc_t *this)
{
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    /* Same rule as in MCDRV_CurrGet: use the measured sample when it is
     * valid, otherwise fall back to the constant. The diagnostics are not
     * cleared here, because with the option enabled they carry live data
     * that the hook maintains. */
    if (0U != g_u16PowerAdcValid)
    {
        this->ui16AdcDCBVolt = g_u16PowerAdcRaw;
    }
    else
    {
        this->ui16AdcDCBVolt = s_ui16ControlDcbVolt;
    }
    *this->pf16UDcBus = (frac16_t)(this->ui16AdcDCBVolt);
#else
    this->ui16AdcDCBVolt = s_ui16ControlDcbVolt;
    *this->pf16UDcBus = (frac16_t)(this->ui16AdcDCBVolt);

    g_u16PowerAdcRaw = 0U;
    g_u16PowerAdcValid = 0U;
    g_u16PowerAdcCmdSource = 0U;
    g_u16PowerAdcTriggerSource = 0U;
    g_u16PowerAdcLoopCount = 0U;
    g_u32PowerAdcResfifoWord = 0U;
    g_u32PowerAdcSampleCount = 0U;
    g_u32PowerAdcMissCount = 0U;
    g_fltPowerAdcBusVoltage = 12.0F;
#endif
}

/*!
 * @brief Function reads and passes auxiliary sample
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
RAM_FUNC_COLD
void MCDRV_AuxValGet(mcdrv_adc_t *this)
{
    (void)this;
}
