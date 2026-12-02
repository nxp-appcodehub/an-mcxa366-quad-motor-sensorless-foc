/*
* Copyright 2016, Freescale Semiconductor, Inc.
* Copyright 2016-2021, 2024 NXP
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

#include "mcdrv_pwm3ph_epwm.h"
#include "dengfoc_motor_config.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/

/*******************************************************************************
 * Variables
 ******************************************************************************/

static bool_t s_statusPass;

/* FreeMASTER read-only copies of the PWM_B duty-cycle update.
 * MCDRV_eFlexPwm3PhSetOne() writes the g_*PwmDiagM2* set below on every PWM_B
 * update, that is for M2 and, in the four-motor build, also for M4 (both
 * motors use PWM_B). The g_*PwmDiagM3* and g_*PwmDiagM4* sets are declared for
 * the MCAT project but are not updated. They have no effect on control. */
volatile uint32_t g_u32PwmDiagM2SetCalls = 0U;
volatile int16_t  g_i16PwmDiagM2SetDutyA = 0;
volatile int16_t  g_i16PwmDiagM2SetDutyB = 0;
volatile int16_t  g_i16PwmDiagM2SetDutyC = 0;
volatile int16_t  g_i16PwmDiagM2CalcVal4A = 0;
volatile int16_t  g_i16PwmDiagM2CalcVal5A = 0;
volatile int16_t  g_i16PwmDiagM2CalcVal4B = 0;
volatile int16_t  g_i16PwmDiagM2CalcVal5B = 0;
volatile int16_t  g_i16PwmDiagM2CalcVal4C = 0;
volatile int16_t  g_i16PwmDiagM2CalcVal5C = 0;
volatile int16_t  g_i16PwmDiagM2RbVal4A = 0;
volatile int16_t  g_i16PwmDiagM2RbVal5A = 0;
volatile int16_t  g_i16PwmDiagM2RbVal4B = 0;
volatile int16_t  g_i16PwmDiagM2RbVal5B = 0;
volatile int16_t  g_i16PwmDiagM2RbVal4C = 0;
volatile int16_t  g_i16PwmDiagM2RbVal5C = 0;
volatile uint32_t g_u32PwmDiagM3SetCalls = 0U;
volatile int16_t  g_i16PwmDiagM3SetDutyA = 0;
volatile int16_t  g_i16PwmDiagM3SetDutyB = 0;
volatile int16_t  g_i16PwmDiagM3SetDutyC = 0;
volatile int16_t  g_i16PwmDiagM3CalcVal4A = 0;
volatile int16_t  g_i16PwmDiagM3CalcVal5A = 0;
volatile int16_t  g_i16PwmDiagM3CalcVal4B = 0;
volatile int16_t  g_i16PwmDiagM3CalcVal5B = 0;
volatile int16_t  g_i16PwmDiagM3CalcVal4C = 0;
volatile int16_t  g_i16PwmDiagM3CalcVal5C = 0;
volatile int16_t  g_i16PwmDiagM3RbVal4A = 0;
volatile int16_t  g_i16PwmDiagM3RbVal5A = 0;
volatile int16_t  g_i16PwmDiagM3RbVal4B = 0;
volatile int16_t  g_i16PwmDiagM3RbVal5B = 0;
volatile int16_t  g_i16PwmDiagM3RbVal4C = 0;
volatile int16_t  g_i16PwmDiagM3RbVal5C = 0;
volatile uint32_t g_u32PwmDiagM4SetCalls = 0U;
volatile int16_t  g_i16PwmDiagM4SetDutyA = 0;
volatile int16_t  g_i16PwmDiagM4SetDutyB = 0;
volatile int16_t  g_i16PwmDiagM4SetDutyC = 0;
volatile int16_t  g_i16PwmDiagM4CalcVal4A = 0;
volatile int16_t  g_i16PwmDiagM4CalcVal5A = 0;
volatile int16_t  g_i16PwmDiagM4CalcVal4B = 0;
volatile int16_t  g_i16PwmDiagM4CalcVal5B = 0;
volatile int16_t  g_i16PwmDiagM4CalcVal4C = 0;
volatile int16_t  g_i16PwmDiagM4CalcVal5C = 0;
volatile int16_t  g_i16PwmDiagM4RbVal4A = 0;
volatile int16_t  g_i16PwmDiagM4RbVal5A = 0;
volatile int16_t  g_i16PwmDiagM4RbVal4B = 0;
volatile int16_t  g_i16PwmDiagM4RbVal5B = 0;
volatile int16_t  g_i16PwmDiagM4RbVal4C = 0;
volatile int16_t  g_i16PwmDiagM4RbVal5C = 0;
#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
extern mcdrv_pwm3ph_pwma_t g_sM1Pwm3ph;
extern mcdrv_pwm3ph_pwma_t g_sM2Pwm3ph;
extern mcdrv_pwm3ph_pwma_t g_sM1Pwm3phMirror;
extern mcdrv_pwm3ph_pwma_t g_sM2Pwm3phMirror;

static mcdrv_pwm3ph_pwma_t *MCDRV_GetMirrorPwmObject(mcdrv_pwm3ph_pwma_t *this)
{
    mcdrv_pwm3ph_pwma_t *pMirror = (mcdrv_pwm3ph_pwma_t *)0;

    if (this == &g_sM1Pwm3ph)
    {
        pMirror = &g_sM1Pwm3phMirror;
    }
    else if (this == &g_sM2Pwm3ph)
    {
        pMirror = &g_sM2Pwm3phMirror;
    }

    return pMirror;
}
#endif
/*******************************************************************************
 * Code
 ******************************************************************************/

/*!
 * @brief Function updates the FlexPWM value registers of one motor
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
RAM_FUNC_LIB
static void MCDRV_eFlexPwm3PhSetOne(mcdrv_pwm3ph_pwma_t *this)

{
    frac16_t f16DutyCycle, f16DutyCycleTemp, f16ModuloTemp;
    GMCLIB_3COOR_T_F16 sUABCtemp;

    /* pointer to duty cycle structure */
    sUABCtemp = *this->psUABC;

    /* get modulo value from module 0 VAL1 register  */
    f16ModuloTemp = this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL1 + 1;

    if (this->ui16PwmOutputSide == MCDRV_PWM_OUT_B)
    {
        g_u32PwmDiagM2SetCalls++;
        g_i16PwmDiagM2SetDutyA = sUABCtemp.f16A;
        g_i16PwmDiagM2SetDutyB = sUABCtemp.f16B;
        g_i16PwmDiagM2SetDutyC = sUABCtemp.f16C;

        /* phase A on PWM_B */
        f16DutyCycle                                            = MLIB_Mul_F16(f16ModuloTemp, sUABCtemp.f16A);
        f16DutyCycleTemp                                        = MLIB_Neg_F16(f16DutyCycle);
        g_i16PwmDiagM2CalcVal4A                                = f16DutyCycleTemp;
        g_i16PwmDiagM2CalcVal5A                                = f16DutyCycle;
        this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL4 = f16DutyCycleTemp;
        this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL5 = f16DutyCycle;
        g_i16PwmDiagM2RbVal4A = (int16_t)this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL4;
        g_i16PwmDiagM2RbVal5A = (int16_t)this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL5;

        /* phase B on PWM_B */
        f16DutyCycle                                            = MLIB_Mul_F16(f16ModuloTemp, sUABCtemp.f16B);
        f16DutyCycleTemp                                        = MLIB_Neg_F16(f16DutyCycle);
        g_i16PwmDiagM2CalcVal4B                                = f16DutyCycleTemp;
        g_i16PwmDiagM2CalcVal5B                                = f16DutyCycle;
        this->pui32PwmBaseAddress->SM[this->ui16PhBSubNum].VAL4 = f16DutyCycleTemp;
        this->pui32PwmBaseAddress->SM[this->ui16PhBSubNum].VAL5 = f16DutyCycle;
        g_i16PwmDiagM2RbVal4B = (int16_t)this->pui32PwmBaseAddress->SM[this->ui16PhBSubNum].VAL4;
        g_i16PwmDiagM2RbVal5B = (int16_t)this->pui32PwmBaseAddress->SM[this->ui16PhBSubNum].VAL5;

        /* phase C on PWM_B */
        f16DutyCycle                                            = MLIB_Mul_F16(f16ModuloTemp, sUABCtemp.f16C);
        f16DutyCycleTemp                                        = MLIB_Neg_F16(f16DutyCycle);
        g_i16PwmDiagM2CalcVal4C                                = f16DutyCycleTemp;
        g_i16PwmDiagM2CalcVal5C                                = f16DutyCycle;
        this->pui32PwmBaseAddress->SM[this->ui16PhCSubNum].VAL4 = f16DutyCycleTemp;
        this->pui32PwmBaseAddress->SM[this->ui16PhCSubNum].VAL5 = f16DutyCycle;
        g_i16PwmDiagM2RbVal4C = (int16_t)this->pui32PwmBaseAddress->SM[this->ui16PhCSubNum].VAL4;
        g_i16PwmDiagM2RbVal5C = (int16_t)this->pui32PwmBaseAddress->SM[this->ui16PhCSubNum].VAL5;
    }
    else
    {
        /* phase A on PWM_A */
        f16DutyCycle                                            = MLIB_Mul_F16(f16ModuloTemp, sUABCtemp.f16A);
        f16DutyCycleTemp                                        = MLIB_Neg_F16(f16DutyCycle);
        this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL2 = f16DutyCycleTemp;
        this->pui32PwmBaseAddress->SM[this->ui16PhASubNum].VAL3 = f16DutyCycle;

        /* phase B on PWM_A */
        f16DutyCycle                                            = MLIB_Mul_F16(f16ModuloTemp, sUABCtemp.f16B);
        f16DutyCycleTemp                                        = MLIB_Neg_F16(f16DutyCycle);
        this->pui32PwmBaseAddress->SM[this->ui16PhBSubNum].VAL2 = f16DutyCycleTemp;
        this->pui32PwmBaseAddress->SM[this->ui16PhBSubNum].VAL3 = f16DutyCycle;

        /* phase C on PWM_A */
        f16DutyCycle                                            = MLIB_Mul_F16(f16ModuloTemp, sUABCtemp.f16C);
        f16DutyCycleTemp                                        = MLIB_Neg_F16(f16DutyCycle);
        this->pui32PwmBaseAddress->SM[this->ui16PhCSubNum].VAL2 = f16DutyCycleTemp;
        this->pui32PwmBaseAddress->SM[this->ui16PhCSubNum].VAL3 = f16DutyCycle;
    }

    /* In dual mode M1 and M2 share the same FLEXPWM submodules. Load once after both
     * state machines update VAL2/3 and VAL4/5 so the second write is not blocked by
     * a pending LDOK from the first motor. */
#if ((DENGFOC_MOTOR_MODE != DENGFOC_MOTOR_MODE_DUAL) && (DENGFOC_MOTOR_MODE != DENGFOC_MOTOR_MODE_QUAD))
    /* set LDOK bits */
    this->pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_LDOK_MASK;
#endif

}
FAST_FUNC_LIB
void MCDRV_eFlexPwm3PhSet(mcdrv_pwm3ph_pwma_t *this)

{
    MCDRV_eFlexPwm3PhSetOne(this);

#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    mcdrv_pwm3ph_pwma_t *pMirror = MCDRV_GetMirrorPwmObject(this);
    if (pMirror != (mcdrv_pwm3ph_pwma_t *)0)
    {
        pMirror->psUABC = this->psUABC;
        MCDRV_eFlexPwm3PhSetOne(pMirror);
    }
#endif
}


/*!
 * @brief Function enables PWM outputs
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
static void MCDRV_eFlexPwm3PhOutEnOne(mcdrv_pwm3ph_pwma_t *this)
{

    uint8_t ui8MaskTemp = 0U;

    ui8MaskTemp = (1U << (this->ui16PhASubNum)) | (1U << (this->ui16PhBSubNum)) | (1U << (this->ui16PhCSubNum));

    if (this->ui16PwmOutputSide == MCDRV_PWM_OUT_B)
    {
        this->pui32PwmBaseAddress->OUTEN =
            (this->pui32PwmBaseAddress->OUTEN & ~(uint16_t)PWM_OUTEN_PWMB_EN_MASK) |
            PWM_OUTEN_PWMB_EN(ui8MaskTemp) | (this->pui32PwmBaseAddress->OUTEN);
    }
    else
    {
        this->pui32PwmBaseAddress->OUTEN =
            (this->pui32PwmBaseAddress->OUTEN & ~(uint16_t)PWM_OUTEN_PWMA_EN_MASK) |
            PWM_OUTEN_PWMA_EN(ui8MaskTemp) | (this->pui32PwmBaseAddress->OUTEN);
    }
}
void MCDRV_eFlexPwm3PhOutEn(mcdrv_pwm3ph_pwma_t *this)
{
    MCDRV_eFlexPwm3PhOutEnOne(this);

#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    mcdrv_pwm3ph_pwma_t *pMirror = MCDRV_GetMirrorPwmObject(this);
    if (pMirror != (mcdrv_pwm3ph_pwma_t *)0)
    {
        MCDRV_eFlexPwm3PhOutEnOne(pMirror);
    }
#endif
}


/*!
 * @brief Function disables PWM outputs
 *
 * Effect on the DengFOC V3pro power stage: each phase is driven by one PWM
 * signal that goes to both HINx and LINx# of the FD6287. When the output is
 * disabled, the 10 kohm pull-down on the V3pro holds that input low, so the
 * high-side MOSFET is off and the low-side MOSFET is on. A disabled motor
 * (STOP, FREEWHEEL, FAULT) therefore has its windings shorted through the
 * low side, which brakes the rotor instead of letting it coast. With this
 * board, all MOSFETs can be switched off only by MOTOR_EN, which is shared by
 * both V3pro boards (used by the software over-current trip in main.c).
 * AN14717 and AN14805 drive a 6-PWM power stage, where disabling the outputs
 * switches off both MOSFETs of every phase.
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
static void MCDRV_eFlexPwm3PhOutDisOne(mcdrv_pwm3ph_pwma_t *this)
{

    uint32_t ui32MaskTemp  = 0U;
    uint16_t ui16PhSubTemp = 0U;

    ui16PhSubTemp = ~((1U << (this->ui16PhASubNum)) | (1U << (this->ui16PhBSubNum)) | (1U << (this->ui16PhCSubNum)));

    if (this->ui16PwmOutputSide == MCDRV_PWM_OUT_B)
    {
        ui32MaskTemp =
            ((this->pui32PwmBaseAddress->OUTEN & PWM_OUTEN_PWMB_EN_MASK) >> PWM_OUTEN_PWMB_EN_SHIFT) &
            ui16PhSubTemp;

        this->pui32PwmBaseAddress->OUTEN =
            (this->pui32PwmBaseAddress->OUTEN & ~(uint16_t)PWM_OUTEN_PWMB_EN_MASK) |
            PWM_OUTEN_PWMB_EN(ui32MaskTemp);
    }
    else
    {
        ui32MaskTemp =
            ((this->pui32PwmBaseAddress->OUTEN & PWM_OUTEN_PWMA_EN_MASK) >> PWM_OUTEN_PWMA_EN_SHIFT) &
            ui16PhSubTemp;

        this->pui32PwmBaseAddress->OUTEN =
            (this->pui32PwmBaseAddress->OUTEN & ~(uint16_t)PWM_OUTEN_PWMA_EN_MASK) |
            PWM_OUTEN_PWMA_EN(ui32MaskTemp);
    }

}
void MCDRV_eFlexPwm3PhOutDis(mcdrv_pwm3ph_pwma_t *this)
{
    MCDRV_eFlexPwm3PhOutDisOne(this);

#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR)
    mcdrv_pwm3ph_pwma_t *pMirror = MCDRV_GetMirrorPwmObject(this);
    if (pMirror != (mcdrv_pwm3ph_pwma_t *)0)
    {
        MCDRV_eFlexPwm3PhOutDisOne(pMirror);
    }
#endif
}


/*!
 * @brief Function return actual value of over current flag
 *
 * @param this   Pointer to the current object
 *
 * @return boot_t true on success
 */
RAM_FUNC_LIB
bool_t MCDRV_eFlexPwm3PhFltGet(mcdrv_pwm3ph_pwma_t *this)

{
   /* read over-current flags */
   s_statusPass = (((this->pui32PwmBaseAddress->FSTS & PWM_FSTS_FFPIN_MASK) >> 8) &
                   (1 << this->ui16FaultFixNum | 1 << this->ui16FaultAdjNum));

   /* clear faults flag */
   this->pui32PwmBaseAddress->FSTS = ((this->pui32PwmBaseAddress->FSTS & ~(uint16_t)(PWM_FSTS_FFLAG_MASK)) |
                                      (1 << this->ui16FaultFixNum | 1 << this->ui16FaultAdjNum));

    return ((s_statusPass > 0));
}

