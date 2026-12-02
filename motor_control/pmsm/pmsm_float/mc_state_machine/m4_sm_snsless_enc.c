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

#include "m4_sm_snsless_enc.h"
#include "mc_periph_init.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/

#define M4_SVM_SECTOR_DEFAULT (2)        /* default SVM sector */
#define M4_BLOCK_ROT_FAULT_SH (0.03125F) /* filter window */
#define M4_SPEED_FEEDBACK_REVERSAL_REJECT_LIMIT (3U)

/*******************************************************************************
 * Prototypes
 ******************************************************************************/

RAM_FUNC_COLD
static void M4_StateFaultFast(void);
RAM_FUNC_COLD
static void M4_StateInitFast(void);
RAM_FUNC_COLD
static void M4_StateStopFast(void);
FAST_FUNC_LIB
static void M4_StateRunFast(void);

RAM_FUNC_COLD
static void M4_StateFaultSlow(void);
RAM_FUNC_COLD
static void M4_StateInitSlow(void);
RAM_FUNC_COLD
static void M4_StateStopSlow(void);
RAM_FUNC_LIB
static void M4_StateRunSlow(void);

RAM_FUNC_COLD
static void M4_TransFaultStop(void);
RAM_FUNC_COLD
static void M4_TransInitFault(void);
RAM_FUNC_COLD
static void M4_TransInitStop(void);
RAM_FUNC_COLD
static void M4_TransStopFault(void);
RAM_FUNC_COLD
static void M4_TransStopRun(void);
RAM_FUNC_COLD
static void M4_TransRunFault(void);
RAM_FUNC_COLD
static void M4_TransRunStop(void);

RAM_FUNC_COLD
static void M4_StateRunCalibFast(void);
RAM_FUNC_COLD
static void M4_StateRunReadyFast(void);
FAST_FUNC_LIB_X1
static void M4_StateRunAlignFast(void);
FAST_FUNC_LIB_X1
static void M4_StateRunStartupFast(void);
FAST_FUNC_LIB
static void M4_StateRunSpinFast(void);
RAM_FUNC_COLD
static void M4_StateRunFreewheelFast(void);

RAM_FUNC_COLD
static void M4_StateRunCalibSlow(void);
RAM_FUNC_COLD
static void M4_StateRunReadySlow(void);
RAM_FUNC_COLD
static void M4_StateRunAlignSlow(void);
RAM_FUNC_LIB
static void M4_StateRunStartupSlow(void);
RAM_FUNC_LIB
static void M4_StateRunSpinSlow(void);
RAM_FUNC_COLD
static void M4_StateRunFreewheelSlow(void);

RAM_FUNC_COLD
static void M4_TransRunCalibReady(void);
RAM_FUNC_COLD
static void M4_TransRunReadyAlign(void);
RAM_FUNC_COLD
static void M4_TransRunReadySpin(void);
RAM_FUNC_COLD
static void M4_TransRunAlignStartup(void);
RAM_FUNC_COLD
static void M4_TransRunAlignReady(void);
RAM_FUNC_COLD
static void M4_TransRunAlignSpin(void);
RAM_FUNC_COLD
static void M4_TransRunStartupSpin(void);
RAM_FUNC_COLD
static void M4_TransRunStartupFreewheel(void);
RAM_FUNC_COLD
static void M4_TransRunSpinFreewheel(void);
RAM_FUNC_COLD
static void M4_TransRunFreewheelReady(void);

RAM_FUNC_COLD
static void M4_ClearFOCVariables(void);

FAULT_FUNC_LIB
static void M4_FaultDetection(void);

RAM_FUNC_COLD
static float_t M4_FilterSpeedFeedback(float_t fltSpeedFeedback);

/*******************************************************************************
 * Variables
 ******************************************************************************/

/*! @brief Main control structure */
mcdef_pmsm_t g_sM4Drive;

/*! @brief Main application switch */
bool_t g_bM4SwitchAppOnOff;

/*! @brief M4 structure */
run_substate_t g_eM4StateRun;

/*! @brief FreeMASTER scales */
/*! DO NOT USE THEM in the code to avoid float library include */
volatile float g_fltM4voltageScale;
volatile float g_fltM4DCBvoltageScale;
volatile float g_fltM4currentScale;
volatile float g_fltM4speedScale;
volatile float g_fltM4speedAngularScale;
volatile float g_fltM4speedMechanicalScale;
volatile uint16_t g_u16M4SpeedFeedbackRejects;
volatile float g_fltM4SpeedFeedbackRejected;
static uint16_t s_ui16M4SpeedFeedbackRejectStreak;

/*! @brief Application state machine table - fast */
const sm_app_state_fcn_t s_M4_STATE_FAST = {M4_StateFaultFast, M4_StateInitFast, M4_StateStopFast, M4_StateRunFast};

/*! @brief Application state machine table - slow */
const sm_app_state_fcn_t s_M4_STATE_SLOW = {M4_StateFaultSlow, M4_StateInitSlow, M4_StateStopSlow, M4_StateRunSlow};

/*! @brief Application sub-state function field - fast */
static const pfcn_void_void s_M4_STATE_RUN_TABLE_FAST[6] = {
    M4_StateRunCalibFast, M4_StateRunReadyFast,     M4_StateRunAlignFast,  M4_StateRunStartupFast,
    M4_StateRunSpinFast,  M4_StateRunFreewheelFast};

/*! @brief Application sub-state function field - slow */
static const pfcn_void_void s_M4_STATE_RUN_TABLE_SLOW[6] = {
    M4_StateRunCalibSlow, M4_StateRunReadySlow,     M4_StateRunAlignSlow,  M4_StateRunStartupSlow,
    M4_StateRunSpinSlow,  M4_StateRunFreewheelSlow};

/*! @brief Application state-transition functions field  */
static const sm_app_trans_fcn_t s_TRANS = {M4_TransFaultStop, M4_TransInitFault, M4_TransInitStop, M4_TransStopFault,
                                           M4_TransStopRun,   M4_TransRunFault,  M4_TransRunStop};

/*! @brief  State machine structure declaration and initialization */
sm_app_ctrl_t g_sM4Ctrl = {
    /* g_sM4Ctrl.psState, User state functions  */
    &s_M4_STATE_FAST,

    /* g_sM4Ctrl.psState, User state functions  */
    &s_M4_STATE_SLOW,

    /* g_sM4Ctrl..psTrans, User state-transition functions */
    &s_TRANS,

    /* g_sM4Ctrl.uiCtrl, Default no control command */
    SM_CTRL_NONE,

    /* g_sM4Ctrl.eState, Default state after reset */
    kSM_AppInit};

/*******************************************************************************
 * Code
 ******************************************************************************/

/*!
 * @brief Fault state called in fast state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateFaultFast(void)
{
    /* Update phase-current samples through the current driver macro. */
    M4_MCDRV_CURR_3PH_VOLT_DCB_GET(&g_sM4Curr3phDcBus);

    /* convert voltages from fractional measured values to float */
    g_sM4Drive.sFocPMSM.fltUDcBus = MLIB_ConvSc_FLTsf(g_sM4Drive.sFocPMSM.f16UDcBus, g_fltM4DCBvoltageScale);

    /* Filter the dc-bus value currently held in the control structure. */
    g_sM4Drive.sFocPMSM.fltUDcBusFilt =
        GDFLIB_FilterIIR1_FLT(g_sM4Drive.sFocPMSM.fltUDcBus, &g_sM4Drive.sFocPMSM.sUDcBusFilter);

    /* Braking resistor control with hysteresis */
    if (g_sM4Drive.sFocPMSM.fltUDcBusFilt > g_sM4Drive.sFaultThresholds.fltUDcBusTrip * (1.0F + M4_U_DCB_HYSTERESIS))
    {
       M4_BRAKE_SET();
    }
    else if (g_sM4Drive.sFocPMSM.fltUDcBusFilt < g_sM4Drive.sFaultThresholds.fltUDcBusTrip * (1.0F - M4_U_DCB_HYSTERESIS))
    {
       M4_BRAKE_CLEAR();
    }

    /* Disable user application switch */
    g_bM4SwitchAppOnOff = FALSE;

    /* PWM peripheral update */
    M4_MCDRV_PWM3PH_SET(&g_sM4Pwm3ph);

    /* Detects faults */
    M4_FaultDetection();
}

/*!
 * @brief State initialization routine called in fast state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateInitFast(void)
{
    /* Type the code to do when in the INIT state */
    g_sM4Drive.sFocPMSM.sIdPiParams.fltInErrK_1 = 0.0F;
    g_sM4Drive.sFocPMSM.sIdPiParams.bLimFlag    = FALSE;

    g_sM4Drive.sFocPMSM.sIqPiParams.fltInErrK_1 = 0.0F;
    g_sM4Drive.sFocPMSM.sIqPiParams.bLimFlag    = FALSE;

    /* PMSM FOC params */
    g_sM4Drive.sFocPMSM.sIdPiParams.fltPGain    = M4_D_KP_GAIN;
    g_sM4Drive.sFocPMSM.sIdPiParams.fltIGain    = M4_D_KI_GAIN;
    g_sM4Drive.sFocPMSM.sIdPiParams.fltUpperLim = M4_U_MAX;
    g_sM4Drive.sFocPMSM.sIdPiParams.fltLowerLim = -M4_U_MAX;

    g_sM4Drive.sFocPMSM.sIqPiParams.fltPGain    = M4_Q_KP_GAIN;
    g_sM4Drive.sFocPMSM.sIqPiParams.fltIGain    = M4_Q_KI_GAIN;
    g_sM4Drive.sFocPMSM.sIqPiParams.fltUpperLim = M4_U_MAX;
    g_sM4Drive.sFocPMSM.sIqPiParams.fltLowerLim = -M4_U_MAX;

    /* Zero cancellation current filter */
    g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB0 = M4_Q_IIR_ZC_B0;
    g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltB1 = M4_Q_IIR_ZC_B1;
    g_sM4Drive.sFocPMSM.sIqReqZCFilter.sFltCoeff.fltA1 = M4_Q_IIR_ZC_A1;

    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sFocPMSM.sIqReqZCFilter);

    g_sM4Drive.sFocPMSM.ui16SectorSVM     = M4_SVM_SECTOR_DEFAULT;
    g_sM4Drive.sFocPMSM.fltDutyCycleLimit = M4_CLOOP_LIMIT;

    g_sM4Drive.sFocPMSM.fltUDcBus                     = 0.0F;
    g_sM4Drive.sFocPMSM.fltUDcBusFilt                 = 0.0F;
    g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB0 = M4_UDCB_IIR_B0;
    g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltB1 = M4_UDCB_IIR_B1;
    g_sM4Drive.sFocPMSM.sUDcBusFilter.sFltCoeff.fltA1 = M4_UDCB_IIR_A1;
    /* Filter init not to enter to fault */
    g_sM4Drive.sFocPMSM.sUDcBusFilter.fltFltBfrX[0] = (M4_U_DCB_UNDERVOLTAGE / 2.0F) + (M4_U_DCB_OVERVOLTAGE / 2.0F);
    g_sM4Drive.sFocPMSM.sUDcBusFilter.fltFltBfrY[0] = (M4_U_DCB_UNDERVOLTAGE / 2.0F) + (M4_U_DCB_OVERVOLTAGE / 2.0F);

    g_sM4Drive.sAlignment.fltUdReq = M4_ALIGN_VOLTAGE;
    g_sM4Drive.sAlignment.ui16Time = M4_ALIGN_DURATION;

    /* Openloop spin mode initialization */
    g_sM4Drive.sOpenloop.f16Theta = FRAC16(0);
    g_sM4Drive.sOpenloop.sUDQReq.fltD = 0.0F;
    g_sM4Drive.sOpenloop.sUDQReq.fltQ = 0.0F;
    g_sM4Drive.sOpenloop.sIDQReq.fltD = 0.0F;
    g_sM4Drive.sOpenloop.sIDQReq.fltQ = 0.0F;

    g_sM4Drive.sOpenloop.bCurrentControl = FALSE;

    GFLIB_IntegratorInit_F16(FRAC16(0.0F), &g_sM4Drive.sOpenloop.sFreqIntegrator);
    g_sM4Drive.sOpenloop.sFreqIntegrator.a32Gain = M4_SCALAR_INTEG_GAIN;
    g_sM4Drive.sOpenloop.fltFreqMax = M4_FREQ_MAX;
    g_sM4Drive.sOpenloop.fltFreqReq = 0.0F;

    /* Position and speed observer */
    g_sM4Drive.sFocPMSM.sTo.fltPGain  = M4_TO_KP_GAIN;
    g_sM4Drive.sFocPMSM.sTo.fltIGain  = M4_TO_KI_GAIN;
    g_sM4Drive.sFocPMSM.sTo.fltThGain = M4_TO_THETA_GAIN;

    g_sM4Drive.sFocPMSM.sBemfObsrv.fltIGain       = M4_I_SCALE;
    g_sM4Drive.sFocPMSM.sBemfObsrv.fltUGain       = M4_U_SCALE;
    g_sM4Drive.sFocPMSM.sBemfObsrv.fltEGain       = M4_E_SCALE;
    g_sM4Drive.sFocPMSM.sBemfObsrv.fltWIGain      = M4_WI_SCALE;
    g_sM4Drive.sFocPMSM.sBemfObsrv.sCtrl.fltPGain = M4_BEMF_DQ_KP_GAIN;
    g_sM4Drive.sFocPMSM.sBemfObsrv.sCtrl.fltIGain = M4_BEMF_DQ_KI_GAIN;

    g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB0 = M4_TO_SPEED_IIR_B0;
    g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltB1 = M4_TO_SPEED_IIR_B1;
    g_sM4Drive.sFocPMSM.sSpeedElEstFilt.sFltCoeff.fltA1 = M4_TO_SPEED_IIR_A1;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sFocPMSM.sSpeedElEstFilt);

    /* Speed params */
    g_sM4Drive.sSpeed.sSpeedPiParams.fltPGain    = M4_SPEED_PI_PROP_GAIN;
    g_sM4Drive.sSpeed.sSpeedPiParams.fltIGain    = M4_SPEED_PI_INTEG_GAIN;
    g_sM4Drive.sSpeed.sSpeedPiParams.fltUpperLim = M4_SPEED_LOOP_HIGH_LIMIT;
    g_sM4Drive.sSpeed.sSpeedPiParams.fltLowerLim = M4_SPEED_LOOP_LOW_LIMIT;

    g_sM4Drive.sSpeed.sSpeedRampParams.fltRampUp   = M4_SPEED_RAMP_UP;
    g_sM4Drive.sSpeed.sSpeedRampParams.fltRampDown = M4_SPEED_RAMP_DOWN;

    g_sM4Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB0 = M4_SPEED_IIR_B0;
    g_sM4Drive.sSpeed.sSpeedFilter.sFltCoeff.fltB1 = M4_SPEED_IIR_B1;
    g_sM4Drive.sSpeed.sSpeedFilter.sFltCoeff.fltA1 = M4_SPEED_IIR_A1;

    /* Speed comand zero cancellation filter */
    g_sM4Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB0 = M4_SPEED_IIR_ZC_B0;
    g_sM4Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltB1 = M4_SPEED_IIR_ZC_B1;
    g_sM4Drive.sSpeed.sSpeedCmdZCFilter.sFltCoeff.fltA1 = M4_SPEED_IIR_ZC_A1;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sSpeed.sSpeedCmdZCFilter);
    g_sM4Drive.sSpeed.bSpeedZCOn = FALSE;

    g_sM4Drive.sSpeed.fltSpeedCmd = 0.0F;

    /* Slow loop sample time */
    g_sM4Drive.sPosition.fltSpeedLoopTs = 1.0F/(float_t)(g_sClockSetup.ui16M1SpeedLoopFreq);

    /* Servo parameters - Position P controller */
    g_sM4Drive.sPosition.sPositionPiParams.fltPGain    = M4_SERVO_POSITION_P_PROP_GAIN;
    g_sM4Drive.sPosition.sPositionPiParams.fltIGain    = 0.0F;
    g_sM4Drive.sPosition.sPositionPiParams.fltUpperLim = M4_SERVO_POSITION_P_HIGH_LIMIT;
    g_sM4Drive.sPosition.sPositionPiParams.fltLowerLim = M4_SERVO_POSITION_P_LOW_LIMIT;

    /* Servo parameters - Feed Forward */
    g_sM4Drive.sPosition.fltFeedFrwdK1 = M4_SERVO_FEED_FRWD_K1;
    g_sM4Drive.sPosition.fltFeedFrwdK2 = M4_SERVO_FEED_FRWD_K2;
    g_sM4Drive.sPosition.fltPositionCmd_stored = 0.0F;
    g_sM4Drive.sPosition.fltFirstDerivation_stored = 0.0F;

    /* Servo parameters - Speed PI controller */
    g_sM4Drive.sPosition.sSpeedPiParams.fltPGain    = M4_SERVO_SPEED_PI_PROP_GAIN;
    g_sM4Drive.sPosition.sSpeedPiParams.fltIGain    = M4_SERVO_SPEED_PI_INTEG_GAIN;
    g_sM4Drive.sPosition.sSpeedPiParams.fltUpperLim = M4_SERVO_SPEED_PI_HIGH_LIMIT;
    g_sM4Drive.sPosition.sSpeedPiParams.fltLowerLim = M4_SERVO_SPEED_PI_LOW_LIMIT;

    /* Servo parameters - Zero cancellation parameters */
    g_sM4Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB0 = M4_SERVO_IIR_ZC_B0;
    g_sM4Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltB1 = M4_SERVO_IIR_ZC_B1;
    g_sM4Drive.sPosition.sSpeedReqZCFilter.sFltCoeff.fltA1 = M4_SERVO_IIR_ZC_A1;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sPosition.sSpeedReqZCFilter);
    g_sM4Drive.sPosition.bFeedFrwdOn = TRUE;

    /* Scalar control params */
    g_sM4Drive.sScalarCtrl.fltVHzGain                  = M4_SCALAR_VHZ_FACTOR_GAIN;
    g_sM4Drive.sScalarCtrl.fltUqMin                    = M4_SCALAR_UQ_MIN;
    g_sM4Drive.sScalarCtrl.sFreqRampParams.fltRampUp   = M4_SCALAR_RAMP_UP;
    g_sM4Drive.sScalarCtrl.sFreqRampParams.fltRampDown = M4_SCALAR_RAMP_DOWN;
    g_sM4Drive.sScalarCtrl.sFreqIntegrator.a32Gain     = M4_SCALAR_INTEG_GAIN;
    g_sM4Drive.sScalarCtrl.fltFreqMax                  = M4_FREQ_MAX;

    /* Open loop start up */
    g_sM4Drive.sStartUp.sSpeedIntegrator.a32Gain             = M4_SCALAR_INTEG_GAIN;
    g_sM4Drive.sStartUp.f16CoeffMerging                      = M4_MERG_COEFF;
    g_sM4Drive.sStartUp.fltSpeedCatchUp                      = M4_MERG_SPEED_TRH;
    g_sM4Drive.sStartUp.fltCurrentStartup                    = M4_OL_START_I;
    g_sM4Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampUp   = M4_OL_START_RAMP_INC;
    g_sM4Drive.sStartUp.sSpeedRampOpenLoopParams.fltRampDown = M4_OL_START_RAMP_INC;
    g_sM4Drive.sStartUp.fltSpeedMax                          = M4_N_MAX;
    g_sM4Drive.sStartUp.bOpenLoop                            = TRUE;

    /* MCAT cascade control variables */
    g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltD = 0.0F;
    g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ = 0.0F;
    g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltD = 0.0F;
    g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ = 0.0F;
    g_sM4Drive.sMCATctrl.ui16PospeSensor  = MCAT_SENSORLESS_CTRL;

    /* Timing control and general variables */
    g_sM4Drive.ui16CounterState           = 0U;
    g_sM4Drive.ui16TimeFullSpeedFreeWheel = M4_FREEWHEEL_DURATION;
    g_sM4Drive.ui16TimeCalibration        = M4_CALIB_DURATION;
    g_sM4Drive.ui16TimeFaultRelease       = M4_FAULT_DURATION;
    g_bM4SwitchAppOnOff                   = FALSE;
    /* Default MCAT control mode after reset */
    g_sM4Drive.eControl = kControlMode_SpeedFOC;

    /* fault set to init states */
    FAULT_CLEAR_ALL(g_sM4Drive.sFaultIdCaptured);
    FAULT_CLEAR_ALL(g_sM4Drive.sFaultIdPending);

    /* fault thresholds */
    g_sM4Drive.sFaultThresholds.fltUDcBusOver     = M4_U_DCB_OVERVOLTAGE;
    g_sM4Drive.sFaultThresholds.fltUDcBusUnder    = M4_U_DCB_UNDERVOLTAGE;
    g_sM4Drive.sFaultThresholds.fltUDcBusTrip     = M4_U_DCB_TRIP;
    g_sM4Drive.sFaultThresholds.fltSpeedOver      = M4_N_OVERSPEED;
    g_sM4Drive.sFaultThresholds.fltSpeedMin       = M4_N_MIN;
    g_sM4Drive.sFaultThresholds.fltSpeedNom       = M4_N_NOM;
    g_sM4Drive.sFaultThresholds.fltUqBemf         = M4_E_BLOCK_TRH;
    g_sM4Drive.sFaultThresholds.ui16BlockedPerNum = M4_E_BLOCK_PER;

    /* fault blocked rotor filter */
    g_sM4Drive.msM2BlockedRotorUqFilt.fltLambda = M4_BLOCK_ROT_FAULT_SH;

    /* Defined scaling for FreeMASTER */
    g_fltM4voltageScale         = M4_U_MAX;
    g_fltM4currentScale         = M4_I_MAX;
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    /* The DC-bus full scale is a board property. With the adapter
     * divider in use it is the ADC reference times the resistor
     * ratio, 3.3 V times 100 k over 10 k, so 36.3 V. The inherited
     * M4_U_DCB_MAX belongs to the reference hardware and would
     * misreport this board by a factor of 1.67. */
    g_fltM4DCBvoltageScale      = DENGFOC_POWER_ADC_FULL_SCALE_V;
#else
    g_fltM4DCBvoltageScale      = M4_U_DCB_MAX;
#endif
    g_fltM4speedScale           = M4_N_MAX;
    g_fltM4speedAngularScale    = M4_N_ANGULAR_MAX;
    g_fltM4speedMechanicalScale = (60.0F / (2.0F * FLOAT_PI));

    /* Application timing */
    g_sM4Drive.ui16FastCtrlLoopFreq = (g_sClockSetup.ui16M1PwmFreq / ((uint16_t)M1_FOC_FREQ_VS_PWM_FREQ));
    g_sM4Drive.ui16SlowCtrlLoopFreq = g_sClockSetup.ui16M1SpeedLoopFreq;
    g_sM4Drive.ui32CpuFrequency = g_sClockSetup.ui32CpuFrequency;

    /* Clear rest of variables  */
    M4_ClearFOCVariables();

    /* Init sensors/actuators pointers */
    /* For PWM driver */
    g_sM4Pwm3ph.psUABC = &(g_sM4Drive.sFocPMSM.sDutyABC);

    /* Driver object for phase currents; dc-bus pointer is retained for API compatibility. */
    g_sM4Curr3phDcBus.pf16UDcBus     = &(g_sM4Drive.sFocPMSM.f16UDcBus);
    g_sM4Curr3phDcBus.psIABC         = &(g_sM4Drive.sFocPMSM.sIABCFrac);
    g_sM4Curr3phDcBus.pui16SVMSector = &(g_sM4Drive.sFocPMSM.ui16SectorSVM);
    g_sM4Curr3phDcBus.pui16AuxChan   = &(g_sM4Drive.f16AdcAuxSample);

    /* Prime phase-current samples before state-machine execution in the ADC ISR. */
    M4_MCDRV_CURR_3PH_VOLT_DCB_GET(&g_sM4Curr3phDcBus);

    /* Init pointers for position/speed driver */
    g_sM4Enc.pf16PosElEst = &(g_sM4Drive.f16PosElEnc);
    g_sM4Enc.pfltSpdMeEst = &(g_sM4Drive.fltSpeedEnc);
    g_sM4Enc.pa32PosMeReal = &(g_sM4Drive.sPosition.a32Position);

    /* INIT_DONE command */
    g_sM4Ctrl.uiCtrl |= SM_CTRL_INIT_DONE;

    /* Enable MC faults. */
    FAULT_SET(g_sM4Drive.sFaultIdEnable, FAULT_I_DCBUS_OVER);
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    /* The bus voltage is measured, so the voltage trips are enabled. With no
     * supply the reading falls below M4_U_DCB_UNDERVOLTAGE and the state
     * machine enters FAULT. */
    FAULT_SET(g_sM4Drive.sFaultIdEnable, FAULT_U_DCBUS_UNDER);
    FAULT_SET(g_sM4Drive.sFaultIdEnable, FAULT_U_DCBUS_OVER);
#else
    /* Bus voltage is a fixed constant in this build, so the voltage
     * trips could never fire and are left disabled. */
    /* FAULT_U_DCBUS_UNDER: disabled while the bus value is fixed */
    /* FAULT_U_DCBUS_OVER:  disabled while the bus value is fixed */
#endif
    //FAULT_SET(g_sM4Drive.sFaultIdEnable, FAULT_LOAD_OVER);
    FAULT_SET(g_sM4Drive.sFaultIdEnable, FAULT_SPEED_OVER);
    //FAULT_SET(g_sM4Drive.sFaultIdEnable, FAULT_ROTOR_BLOCKED);

#if ENABLE_FLASH_PARAM_UPDATE
      M4_MCDRV_FLASH_CFG_INIT();
#endif
}

/*!
 * @brief Stop state routine called in fast state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateStopFast(void)
{
    /* Update phase-current and sampled dc-bus values. */
    M4_MCDRV_CURR_3PH_VOLT_DCB_GET(&g_sM4Curr3phDcBus);

    /* Encoder hook is a no-op in this sensorless build. */
    M4_MCDRV_ENC_SET_DIRECTION(&g_sM4Enc);

    /* Encoder read hook is a no-op in this sensorless build. */
    M4_MCDRV_ENC_GET(&g_sM4Enc);

    /* Convert sampled dc-bus value from fractional measured value to float. */
    g_sM4Drive.sFocPMSM.fltUDcBus = MLIB_ConvSc_FLTsf(g_sM4Drive.sFocPMSM.f16UDcBus, g_fltM4DCBvoltageScale);

    /* Filter the sampled DC-bus value for downstream fault/control code. */
    g_sM4Drive.sFocPMSM.fltUDcBusFilt =
        GDFLIB_FilterIIR1_FLT(g_sM4Drive.sFocPMSM.fltUDcBus, &g_sM4Drive.sFocPMSM.sUDcBusFilter);

    /* If the user switches on or set non-zero speed*/
    if ((g_bM4SwitchAppOnOff != FALSE) || (g_sM4Drive.sSpeed.fltSpeedCmd != 0.0F))
    {
        /* Set the switch on */
        g_bM4SwitchAppOnOff = TRUE;

        /* Start command */
        g_sM4Ctrl.uiCtrl |= SM_CTRL_START;
    }

    /* Braking resistor control with hysteresis */
    if (g_sM4Drive.sFocPMSM.fltUDcBusFilt > g_sM4Drive.sFaultThresholds.fltUDcBusTrip * (1.0F + M4_U_DCB_HYSTERESIS))
    {
       M4_BRAKE_SET();
    }
    else if (g_sM4Drive.sFocPMSM.fltUDcBusFilt < g_sM4Drive.sFaultThresholds.fltUDcBusTrip * (1.0F - M4_U_DCB_HYSTERESIS))
    {
       M4_BRAKE_CLEAR();
    }

    M4_FaultDetection();

    /* If a fault occurred */
    if ((bool_t)g_sM4Drive.sFaultIdPending)
    {
        /* Switches to the FAULT state */
        g_sM4Ctrl.uiCtrl |= SM_CTRL_FAULT;
    }

    /* PWM peripheral update */
    M4_MCDRV_PWM3PH_SET(&g_sM4Pwm3ph);
}

/*!
 * @brief Run state routine called in fast state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
FAST_FUNC_LIB
static void M4_StateRunFast(void)
{
    /* Update phase-current and sampled dc-bus values. */
    M4_MCDRV_CURR_3PH_VOLT_DCB_GET(&g_sM4Curr3phDcBus);

    /* Encoder read hook is a no-op in this sensorless build. */
    M4_MCDRV_ENC_GET(&g_sM4Enc);

    /* If the user switches off */
    if (!g_bM4SwitchAppOnOff)
    {
        /* Stop command */
        g_sM4Ctrl.uiCtrl |= SM_CTRL_STOP;

        g_sM4Drive.sPosition.a32PositionCmd = 0;
        g_sM4Drive.sPosition.a32Position    = 0;
    }

    /* detect fault */
    M4_FaultDetection();

    /* If a fault occurred */
    if (g_sM4Drive.sFaultIdPending != 0U)
    {
        /* Switches to the FAULT state */
        g_sM4Ctrl.uiCtrl |= SM_CTRL_FAULT;
    }

    /* Convert phase currents from fractional measured values to float */
    g_sM4Drive.sFocPMSM.sIABC.fltA = MLIB_ConvSc_FLTsf(g_sM4Drive.sFocPMSM.sIABCFrac.f16A, g_fltM4currentScale);
    g_sM4Drive.sFocPMSM.sIABC.fltB = MLIB_ConvSc_FLTsf(g_sM4Drive.sFocPMSM.sIABCFrac.f16B, g_fltM4currentScale);
    g_sM4Drive.sFocPMSM.sIABC.fltC = MLIB_ConvSc_FLTsf(g_sM4Drive.sFocPMSM.sIABCFrac.f16C, g_fltM4currentScale);

    /* Convert sampled dc-bus value from fractional measured value to float. */
    g_sM4Drive.sFocPMSM.fltUDcBus = MLIB_ConvSc_FLTsf(g_sM4Drive.sFocPMSM.f16UDcBus, g_fltM4DCBvoltageScale);

    /* Filter the sampled DC-bus value for downstream fault/control code. */
    g_sM4Drive.sFocPMSM.fltUDcBusFilt =
        GDFLIB_FilterIIR1_FLT(g_sM4Drive.sFocPMSM.fltUDcBus, &g_sM4Drive.sFocPMSM.sUDcBusFilter);


    /* Braking resistor control with hysteresis */
    if (g_sM4Drive.sFocPMSM.fltUDcBusFilt > g_sM4Drive.sFaultThresholds.fltUDcBusTrip * (1.0F + M4_U_DCB_HYSTERESIS))
    {
       M4_BRAKE_SET();
    }
    else if (g_sM4Drive.sFocPMSM.fltUDcBusFilt < g_sM4Drive.sFaultThresholds.fltUDcBusTrip * (1.0F - M4_U_DCB_HYSTERESIS))
    {
       M4_BRAKE_CLEAR();
    }

    /* Run sub-state function */
    s_M4_STATE_RUN_TABLE_FAST[g_eM4StateRun]();

    /* PWM peripheral update */
    M4_MCDRV_PWM3PH_SET(&g_sM4Pwm3ph);

    /* Set current sensor for sampling - applies only to some devices. */
    M4_MCDRV_CURR_3PH_CHAN_ASSIGN(&g_sM4Curr3phDcBus);
}

/*!
 * @brief Fault state routine called in slow state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateFaultSlow(void)
{
    /* After fault condition ends wait defined time to clear fault state */
    if (!FAULT_ANY(g_sM4Drive.sFaultIdPending))
    {
        if (--g_sM4Drive.ui16CounterState == 0U)
        {
            /* Clear fault state */
            g_sM4Ctrl.uiCtrl |= SM_CTRL_FAULT_CLEAR;
        }
    }
    else
    {
        g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeFaultRelease;
    }

#if ENABLE_FLASH_PARAM_UPDATE
    M4_MCDRV_FLASH_CFG_BACKGROUND();
#endif
}

/*!
 * @brief Fault state routine called in slow state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateInitSlow(void)
{
}

/*!
 * @brief Stop state routine called in slow state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateStopSlow(void)
{
#if ENABLE_FLASH_PARAM_UPDATE
  M4_MCDRV_FLASH_CFG_BACKGROUND();
#endif
}

/*!
 * @brief Run state routine called in slow state machine
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_LIB
static void M4_StateRunSlow(void)
{
    /* Run sub-state function */
    s_M4_STATE_RUN_TABLE_SLOW[g_eM4StateRun]();
}

/*!
 * @brief Transition from Fault to Stop state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransFaultStop(void)
{
    /* Transition from FAULT to STOP. */
    /* Clear all FOC variables, init filters, etc. */
    M4_ClearFOCVariables();
}

/*!
 * @brief Transition from Init to Fault state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransInitFault(void)
{
    /* Type the code to do when going from the INIT to the FAULT state */
    /* Disable PWM outputs */
    M4_MCDRV_PWM3PH_DIS(&g_sM4Pwm3ph);
    g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeFaultRelease;

    g_sM4Drive.sSpeed.fltSpeedCmd = 0.0F;
}

/*!
 * @brief Transition from Init to Stop state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransInitStop(void)
{
    /* Type the code to do when going from the INIT to the STOP state */
    /* Disable PWM outputs */
    M4_MCDRV_PWM3PH_DIS(&g_sM4Pwm3ph);

    /* Enable Open loop start up */
    g_sM4Drive.sStartUp.bOpenLoop = TRUE;
}

/*!
 * @brief Transition from Stop to Fault state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransStopFault(void)
{
    /* Type the code to do when going from the STOP to the FAULT state */
    /* Load the fault release time to counter */
    g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeFaultRelease;
}

/*!
 * @brief Transition from Stop to Run state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransStopRun(void)
{
    /* Type the code to do when going from the STOP to the RUN state */
    /* 50% duty cycle */
    g_sM4Drive.sFocPMSM.sDutyABC.f16A = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16B = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16C = FRAC16(0.5);

    /* PWM duty cycles calculation and update */
    M4_MCDRV_PWM3PH_SET(&g_sM4Pwm3ph);

    /* Clear offset filters */
    M4_MCDRV_CURR_3PH_CALIB_INIT(&g_sM4Curr3phDcBus);

    /* Enable PWM output */
    M4_MCDRV_PWM3PH_EN(&g_sM4Pwm3ph);

    /* pass calibration routine duration to state counter*/
    g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeCalibration;

    /* Encoder modulo setup hook is a no-op in this sensorless build. */
    M4_MCDRV_ENC_SET_PULSES(&g_sM4Enc);

    /* Calibration sub-state when transition to RUN */
    g_eM4StateRun = kRunState_Calib;

    /* Acknowledge that the system can proceed into the RUN state */
    g_sM4Ctrl.uiCtrl |= SM_CTRL_RUN_ACK;
}

/*!
 * @brief Transition from Run to Fault state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunFault(void)
{
    /* Type the code to do when going from the RUN to the FAULT state */
    /* Disable PWM output */
    M4_MCDRV_PWM3PH_DIS(&g_sM4Pwm3ph);
    g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeFaultRelease;

    /* Clear over load flag */
    g_sM4Drive.sSpeed.bSpeedPiStopInteg          = FALSE;
    s_ui16M4SpeedFeedbackRejectStreak = 0U;

    g_sM4Drive.sSpeed.fltSpeedCmd         = 0.0F;
    g_sM4Drive.sScalarCtrl.fltFreqCmd     = 0.0F;
    g_sM4Drive.sScalarCtrl.sUDQReq.fltQ   = 0.0F;
    g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ = 0.0F;
    g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltD = 0.0F;
    g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ = 0.0F;
    g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltD = 0.0F;

    /* Clear actual speed values */
    g_sM4Drive.sScalarCtrl.fltFreqRamp = 0.0F;
    g_sM4Drive.sSpeed.fltSpeed         = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedFilt     = 0.0F;
    g_sM4Drive.sPosition.bPositionPiStopInteg = FALSE;
}

/*!
 * @brief Transition from Run to Stop state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunStop(void)
{
    /* Type the code to do when going from the RUN to the STOP state */
    /* Disable PWM outputs */
    M4_MCDRV_PWM3PH_DIS(&g_sM4Pwm3ph);

    g_sM4Drive.sSpeed.fltSpeedCmd         = 0.0F;
    g_sM4Drive.sScalarCtrl.fltFreqCmd     = 0.0F;
    g_sM4Drive.sScalarCtrl.sUDQReq.fltQ   = 0.0F;
    g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ = 0.0F;
    g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltD = 0.0F;
    g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ = 0.0F;
    g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltD = 0.0F;

    M4_ClearFOCVariables();

    /* Acknowledge that the system can proceed into the STOP state */
    g_sM4Ctrl.uiCtrl |= SM_CTRL_STOP_ACK;
}

/*!
 * @brief Calibration process called in fast state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunCalibFast(void)
{
    /* Type the code to do when in the RUN CALIB sub-state
       performing ADC offset calibration */

    /* Call offset measurement */
    M4_MCDRV_CURR_3PH_CALIB(&g_sM4Curr3phDcBus);

    /* Change SVM sector in range <1;6> to measure all AD channel mapping combinations */
    if (++g_sM4Drive.sFocPMSM.ui16SectorSVM > 6U)
    {
       g_sM4Drive.sFocPMSM.ui16SectorSVM = 1U;
    }
}

/*!
 * @brief Ready state called in fast state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunReadyFast(void)
{
    /* Type the code to do when in the RUN READY sub-state */
    /* Clear actual speed values */
    g_sM4Drive.sScalarCtrl.fltFreqRamp = 0.0F;
    g_sM4Drive.sSpeed.fltSpeed         = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedFilt     = 0.0F;
    g_sM4Drive.sFocPMSM.f16PosElEst    = FRAC16(0.0);
    g_sM4Drive.sFocPMSM.fltSpeedElEst  = 0.0F;

    /* MCAT control structure switch */
    switch (g_sM4Drive.eControl)
    {
       case kControlMode_OpenLoop:
           M4_TransRunReadySpin();
            break;

        case kControlMode_Scalar:
            if (!(g_sM4Drive.sScalarCtrl.fltFreqCmd == 0.0F))
            {
                g_sM4Drive.sScalarCtrl.fltFreqRamp  = 0.0F;
                g_sM4Drive.sScalarCtrl.sUDQReq.fltQ = 0.0F;

                /* Transition to the RUN ALIGN sub-state */
                M4_TransRunReadyAlign();
            }
            break;

        case kControlMode_VoltageFOC:
            if (!(g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ == 0.0F))
            {
                if (g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ > 0.0F)
                {
                   g_sM4Drive.sSpeed.fltSpeedCmd = g_sM4Drive.sStartUp.fltSpeedCatchUp * 2.0F;
                }
                else
                {
                   g_sM4Drive.sSpeed.fltSpeedCmd = MLIB_Neg_FLT(g_sM4Drive.sStartUp.fltSpeedCatchUp * 2.0F);
                }

                /* Transition to the RUN ALIGN sub-state */
                M4_TransRunReadyAlign();
            }
            break;

        case kControlMode_CurrentFOC:
            if (!(g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ == 0.0F))
            {
                if (g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ > 0.0F)
                {
                   g_sM4Drive.sSpeed.fltSpeedCmd = g_sM4Drive.sStartUp.fltSpeedCatchUp * 2.0F;
                }
                else
                {
                   g_sM4Drive.sSpeed.fltSpeedCmd = MLIB_Neg_FLT(g_sM4Drive.sStartUp.fltSpeedCatchUp * 2.0F);
                }

                /* Transition to the RUN ALIGN sub-state */
                M4_TransRunReadyAlign();
            }
            break;

        default:
            /* Align function */
            /* Value of fltSpeedNom is increased because of float conversion */
            if ((M4_POSPE_SENSOR() == MCAT_ENC_CTRL) ||
                ((MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedCmd) > g_sM4Drive.sFaultThresholds.fltSpeedMin) &&
                 (MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedCmd) <= (g_sM4Drive.sFaultThresholds.fltSpeedNom + 0.1F))))
            {
                /* Transition to the RUN ALIGN sub-state */
                M4_TransRunReadyAlign();
            }
            else
            {
                g_sM4Drive.sSpeed.fltSpeedCmd = 0.0F;
            }
            break;
    }
}

/*!
 * @brief Alignment process called in fast state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
FAST_FUNC_LIB_X1
static void M4_StateRunAlignFast(void)
{
    /* Type the code to do when in the RUN ALIGN sub-state */
    /* When alignment elapsed go to Startup */
    if (--g_sM4Drive.ui16CounterState == 0U)
    {
        if ((M4_POSPE_SENSOR() == MCAT_ENC_CTRL) && (g_sM4Drive.eControl != kControlMode_Scalar))
        {
            /* Transition to the RUN kRunState_Spin sub-state */
            M4_TransRunAlignSpin();
        }
        else
        {
            /* Transition to the RUN kRunState_Startup sub-state */
            M4_TransRunAlignStartup();
        }
    }

    /* If zero speed command go back to Ready */
    if ((M4_POSPE_SENSOR() == MCAT_SENSORLESS_CTRL) && (g_sM4Drive.sSpeed.fltSpeedCmd == 0.0F) &&
        (g_sM4Drive.sScalarCtrl.fltFreqCmd == 0.0F))
    {
       M4_TransRunAlignReady();
    }

    /* Clear actual speed values */
    g_sM4Drive.sScalarCtrl.fltFreqRamp = 0.0F;
    g_sM4Drive.sSpeed.fltSpeed         = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedFilt     = 0.0F;
    g_sM4Drive.sFocPMSM.f16PosElEst    = FRAC16(0.0);
    g_sM4Drive.sFocPMSM.fltSpeedElEst  = 0.0F;

    MCS_PMSMAlignment(&g_sM4Drive.sAlignment);
    g_sM4Drive.sFocPMSM.f16PosElExt = g_sM4Drive.sAlignment.f16PosAlign;
    MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);
}

/*!
 * @brief Start-up process called in fast state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
FAST_FUNC_LIB_X1
static void M4_StateRunStartupFast(void)
{
    /* If f16SpeedCmd = 0, go to Free-wheel state */
    if ((g_sM4Drive.sSpeed.fltSpeedCmd == 0.0F) && (g_sM4Drive.eControl == kControlMode_SpeedFOC))
    {
       M4_TransRunStartupFreewheel();
    }

    /* Type the code to do when in the RUN STARTUP sub-state */
    /* Pass actual estimation position to OL startup structure */
    g_sM4Drive.sStartUp.f16PosEst = g_sM4Drive.sFocPMSM.f16PosElEst;

    /* Open loop startup */
    MCS_PMSMOpenLoopStartUp(&g_sM4Drive.sStartUp);

    /* Pass fltSpeedRampOpenloop to fltSpeedRamp */
    g_sM4Drive.sSpeed.fltSpeedRamp = g_sM4Drive.sStartUp.fltSpeedRampOpenLoop;

    if(g_sM4Drive.sSpeed.bSpeedZCOn)
    {
        /* Pass fltSpeedRampOpenloop to fltSpeedCmdFilt */
        g_sM4Drive.sSpeed.fltSpeedCmdFilt = g_sM4Drive.sStartUp.fltSpeedRampOpenLoop;
    }

    /* Position and speed for FOC */
    g_sM4Drive.sFocPMSM.f16PosElExt = g_sM4Drive.sStartUp.f16PosMerged;

    /* MCAT control structure switch */
    switch (g_sM4Drive.eControl)
    {
        case kControlMode_Scalar:
            /* Init BEMF and TO */
            AMCLIB_PMSMBemfObsrvDQInit_A32fff(&g_sM4Drive.sFocPMSM.sBemfObsrv);
            AMCLIB_TrackObsrvInit_A32af(ACC32(0.0), &g_sM4Drive.sFocPMSM.sTo);
            /* Switch to SPIN state */
            M4_TransRunStartupSpin();
            break;

        case kControlMode_VoltageFOC:
            /* Pass MCAT required values in run-time */
            g_sM4Drive.sFocPMSM.sUDQReq.fltD = g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltD;
            g_sM4Drive.sFocPMSM.sUDQReq.fltQ = g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ;
            /* FOC */
            g_sM4Drive.sFocPMSM.bCurrentLoopOn = FALSE;
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);
            break;

        case kControlMode_CurrentFOC:
            /* FOC */
            g_sM4Drive.sFocPMSM.sIDQReq.fltD   = g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltD;
            g_sM4Drive.sFocPMSM.sIDQReq.fltQ   = g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ;
            g_sM4Drive.sFocPMSM.bCurrentLoopOn = TRUE;
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);
            break;

        default:
            /* Current control loop */
            g_sM4Drive.sFocPMSM.sIDQReq.fltD = 0.0F;

            /* During the open loop start up the values of required Iq current are kept in pre-defined level*/
            if (g_sM4Drive.sSpeed.fltSpeedCmd > 0.0F)
            {
               g_sM4Drive.sFocPMSM.sIDQReq.fltQ = g_sM4Drive.sStartUp.fltCurrentStartup;
            }
            else
            {
               g_sM4Drive.sFocPMSM.sIDQReq.fltQ = MLIB_Neg_FLT(g_sM4Drive.sStartUp.fltCurrentStartup);
            }

            /* Init Bemf observer if open-loop speed is under SpeedCatchUp/2 */
            if (MLIB_Abs_FLT(g_sM4Drive.sStartUp.fltSpeedRampOpenLoop) < (g_sM4Drive.sStartUp.fltSpeedCatchUp / 2.0F))
            {
                AMCLIB_PMSMBemfObsrvDQInit_A32fff(&g_sM4Drive.sFocPMSM.sBemfObsrv);
                AMCLIB_TrackObsrvInit_A32af(ACC32(0.0), &g_sM4Drive.sFocPMSM.sTo);
            }

            /* FOC */
            g_sM4Drive.sFocPMSM.bCurrentLoopOn = TRUE;
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);

            /* select source of actual speed value */
            if (M4_POSPE_SENSOR() == MCAT_ENC_CTRL)
            {
                /* pass encoder speed to actual speed value */
                g_sM4Drive.sSpeed.fltSpeed = g_sM4Drive.fltSpeedEnc * ((float_t)(g_sM4Enc.ui16Pp));
            }
            else
            {
                /* pass estimated speed to actual speed value */
                g_sM4Drive.sSpeed.fltSpeed = g_sM4Drive.sFocPMSM.fltSpeedElEst;
            }
            break;

    }

    /* Switch to close loop  */
    if (!g_sM4Drive.sStartUp.bOpenLoop)
    {
        M4_TransRunStartupSpin();
    }
}

/*!
 * @brief Spin state called in fast state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
FAST_FUNC_LIB
static void M4_StateRunSpinFast(void)
{
    /* Type the code to do when in the RUN SPIN sub-state */
    /* MCAT control structure switch */
    switch (g_sM4Drive.eControl)
    {
       case kControlMode_OpenLoop:
           g_sM4Drive.sFocPMSM.sUDQReq = g_sM4Drive.sOpenloop.sUDQReq;
           g_sM4Drive.sFocPMSM.sIDQReq = g_sM4Drive.sOpenloop.sIDQReq;

            MCS_PMSMOpenloop(&g_sM4Drive.sOpenloop);

           g_sM4Drive.sFocPMSM.f16PosElExt = g_sM4Drive.sOpenloop.f16PosElExt;
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);
            break;

        case kControlMode_Scalar:
            /* Scalar control */
            MCS_PMSMScalarCtrl(&g_sM4Drive.sScalarCtrl);

            /* Pass required voltages to Bemf Observer to work */
            g_sM4Drive.sFocPMSM.sUDQReq.fltQ = g_sM4Drive.sScalarCtrl.sUDQReq.fltQ;
            g_sM4Drive.sFocPMSM.sUDQReq.fltD = g_sM4Drive.sScalarCtrl.sUDQReq.fltD;
            g_sM4Drive.sFocPMSM.f16PosElExt  = g_sM4Drive.sScalarCtrl.f16PosElScalar;

            /* bPosExtOn MUST be TRUE so MCS_PMSMFocCtrl() uses f16PosElExt
             * (= f16PosElScalar from the integrator) for Park/ParkInv angle.
             * Without this flag, the function defaults to f16PosElEst which is
             * frozen at 0 in scalar mode -> SVM sector never rotates -> DC currents. */
            g_sM4Drive.sFocPMSM.bPosExtOn    = TRUE;
            g_sM4Drive.sFocPMSM.bCurrentLoopOn = FALSE;

            /* Call voltage FOC to calculate PWM duty cycles */
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);

            /* Sub-state RUN FREEWHEEL */
            if (g_sM4Drive.sScalarCtrl.fltFreqCmd == 0.0F)
            {
               M4_TransRunSpinFreewheel();
            }
            break;

        case kControlMode_VoltageFOC:
            /* FOC */
            g_sM4Drive.sFocPMSM.sUDQReq.fltQ   = g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ;
            g_sM4Drive.sFocPMSM.sUDQReq.fltD   = g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltD;
            g_sM4Drive.sFocPMSM.bCurrentLoopOn = FALSE;

            /* Pass encoder position to FOC is enabled */
            if (M4_POSPE_SENSOR() == MCAT_ENC_CTRL)
            {
                g_sM4Drive.sFocPMSM.f16PosElExt = g_sM4Drive.f16PosElEnc;
                g_sM4Drive.sFocPMSM.bPosExtOn   = TRUE;
            }
            else
            {
                g_sM4Drive.sFocPMSM.bPosExtOn = FALSE;
            }

            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);

            /* Sub-state RUN FREEWHEEL */
            if (g_sM4Drive.sMCATctrl.sUDQReqMCAT.fltQ == 0.0F)
            {
               M4_TransRunSpinFreewheel();
            }
            break;

        case kControlMode_CurrentFOC:
            /* Current FOC */
            g_sM4Drive.sFocPMSM.sIDQReq.fltQ = g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ;
            g_sM4Drive.sFocPMSM.sIDQReq.fltD = g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltD;

            /* Pass encoder position to FOC is enabled */
            if (M4_POSPE_SENSOR() == MCAT_ENC_CTRL)
            {
                g_sM4Drive.sFocPMSM.f16PosElExt = g_sM4Drive.f16PosElEnc;
                g_sM4Drive.sFocPMSM.bPosExtOn   = TRUE;
            }
            else
            {
                g_sM4Drive.sFocPMSM.bPosExtOn = FALSE;
            }

            g_sM4Drive.sFocPMSM.bCurrentLoopOn = TRUE;
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);

            /* Sub-state RUN FREEWHEEL */
            if (g_sM4Drive.sMCATctrl.sIDQReqMCAT.fltQ == 0.0F)
            {
               M4_TransRunSpinFreewheel();
            }
            break;

        case kControlMode_SpeedFOC:
        case kControlMode_PositionFOC:
        default:
            if ((MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedRamp) < g_sM4Drive.sFaultThresholds.fltSpeedMin) &&
                (M4_POSPE_SENSOR() == MCAT_SENSORLESS_CTRL))
            {
                /* Sub-state RUN FREEWHEEL */
                M4_TransRunSpinFreewheel();
            }

            /* Pass encoder position to FOC is enabled */
            if (M4_POSPE_SENSOR() == MCAT_ENC_CTRL)
            {
                g_sM4Drive.sFocPMSM.f16PosElExt = g_sM4Drive.f16PosElEnc;
                g_sM4Drive.sFocPMSM.bPosExtOn   = TRUE;
            }
            else
            {
                g_sM4Drive.sFocPMSM.bPosExtOn = FALSE;
            }

            /* FOC */
            g_sM4Drive.sFocPMSM.bCurrentLoopOn = TRUE;
            MCS_PMSMFocCtrl(&g_sM4Drive.sFocPMSM);

            /* select source of actual speed value */
            if (M4_POSPE_SENSOR() == MCAT_ENC_CTRL)
            {
                /* pass encoder speed to actual speed value */
                g_sM4Drive.sSpeed.fltSpeed = g_sM4Drive.fltSpeedEnc * ((float_t)(g_sM4Enc.ui16Pp));
            }
            else
            {
                /* Pass estimated speed to actual speed value */
                g_sM4Drive.sSpeed.fltSpeed = g_sM4Drive.sFocPMSM.fltSpeedElEst;
            }
            break;
    }
}

/*!
 * @brief Free-wheel process called in fast state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunFreewheelFast(void)
{
    /* Type the code to do when in the RUN FREEWHEEL sub-state */

    /* Clear actual speed values */
    g_sM4Drive.sScalarCtrl.fltFreqRamp = 0.0F;
    g_sM4Drive.sSpeed.fltSpeed         = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedFilt     = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedRamp     = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedCmdFilt     = 0.0F;
}

/*!
 * @brief Calibration process called in slow state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunCalibSlow(void)
{
    if (--g_sM4Drive.ui16CounterState == 0U)
    {
      /* Write calibrated offset values */
      M4_MCDRV_CURR_3PH_CALIB_SET(&g_sM4Curr3phDcBus);

      /* To switch to the RUN READY sub-state */
      M4_TransRunCalibReady();
    }
}

/*!
 * @brief Ready state called in slow state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunReadySlow(void)
{
}

/*!
 * @brief Alignment process called in slow state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunAlignSlow(void)
{
}

/*!
 * @brief Start-up process called in slow state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_LIB
static void M4_StateRunStartupSlow(void)
{
    if (g_sM4Drive.eControl == kControlMode_SpeedFOC)
    {
        /* Actual speed filter */
        g_sM4Drive.sSpeed.fltSpeedFilt =
            GDFLIB_FilterIIR1_FLT(M4_FilterSpeedFeedback(g_sM4Drive.sSpeed.fltSpeed), &g_sM4Drive.sSpeed.sSpeedFilter);

        /* Pass required speed values lower than nominal speed */
        if ((MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedCmd) > g_sM4Drive.sFaultThresholds.fltSpeedNom))
        {
            /* Set required speed to nominal speed if over speed command > speed nominal */
            if (g_sM4Drive.sSpeed.fltSpeedCmd > 0.0F)
            {
               g_sM4Drive.sSpeed.fltSpeedCmd = g_sM4Drive.sFaultThresholds.fltSpeedNom;
            }
            else
            {
               g_sM4Drive.sSpeed.fltSpeedCmd = MLIB_Neg_FLT(g_sM4Drive.sFaultThresholds.fltSpeedNom);
            }
        }
    }
}

/*!
 * @brief Spin state called in slow state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_LIB
static void M4_StateRunSpinSlow(void)
{
    if (g_sM4Drive.eControl == kControlMode_SpeedFOC)
    {
        /* Actual speed filter */
        g_sM4Drive.sSpeed.fltSpeedFilt =
            GDFLIB_FilterIIR1_FLT(M4_FilterSpeedFeedback(g_sM4Drive.sSpeed.fltSpeed), &g_sM4Drive.sSpeed.sSpeedFilter);

        /* Pass required speed values lower than nominal speed */
        if ((MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedCmd) > g_sM4Drive.sFaultThresholds.fltSpeedNom))
        {
            /* Set required speed to nominal speed if over speed command > speed nominal */
            if (g_sM4Drive.sSpeed.fltSpeedCmd > 0.0F)
            {
               g_sM4Drive.sSpeed.fltSpeedCmd = g_sM4Drive.sFaultThresholds.fltSpeedNom;
            }
            else
            {
               g_sM4Drive.sSpeed.fltSpeedCmd = MLIB_Neg_FLT(g_sM4Drive.sFaultThresholds.fltSpeedNom);
            }

        }

        if ((MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedRamp) < g_sM4Drive.sFaultThresholds.fltSpeedMin) &&
            (M4_POSPE_SENSOR() == MCAT_SENSORLESS_CTRL))
        {
           M4_TransRunSpinFreewheel();
        }

        /* call PMSM speed control */
        g_sM4Drive.sSpeed.bIqPiLimFlag = g_sM4Drive.sFocPMSM.sIqPiParams.bLimFlag;
        MCS_PMSMFocCtrlSpeed(&g_sM4Drive.sSpeed);
        g_sM4Drive.sFocPMSM.sIDQReq.fltQ = g_sM4Drive.sSpeed.fltIqReq;
    }

    if (g_sM4Drive.eControl == kControlMode_PositionFOC)
    {
        /* Actual speed filter */
        g_sM4Drive.sSpeed.fltSpeedFilt = GDFLIB_FilterIIR1_FLT(M4_FilterSpeedFeedback(g_sM4Drive.sSpeed.fltSpeed), &g_sM4Drive.sSpeed.sSpeedFilter);

        /* Actual position - passed using pointer */

        /* Pass filtered speed to position structure */
        g_sM4Drive.sPosition.fltSpeedFilt = g_sM4Drive.sSpeed.fltSpeedFilt;
        /* Pass Iq PI controller limit flag to position structure  */
        g_sM4Drive.sPosition.bIqPiLimFlag = g_sM4Drive.sFocPMSM.sIqPiParams.bLimFlag;
        /* Call PMSM position control */
        MCS_PMSMFocCtrlPosition(&g_sM4Drive.sPosition);
        /* Pass required current computed from position control to current structure */
        g_sM4Drive.sFocPMSM.sIDQReq.fltQ = g_sM4Drive.sPosition.fltIqReq;

    }
}

/*!
 * @brief Free-wheel process called in slow state machine as Run sub state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_StateRunFreewheelSlow(void)
{
    /* Wait until free-wheel time passes */
    if (--g_sM4Drive.ui16CounterState == 0U)
    {
        /* Switch to sub state READY */
        M4_TransRunFreewheelReady();
    }
}

/*!
 * @brief Transition from Calib to Ready state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunCalibReady(void)
{
    /* Type the code to do when going from the RUN CALIB to the RUN READY sub-state */

    /* Set 50% PWM duty cycle */
    g_sM4Drive.sFocPMSM.sDutyABC.f16A = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16B = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16C = FRAC16(0.5);

    /* Switch to sub state READY */
    g_eM4StateRun = kRunState_Ready;
}

/*!
 * @brief Transition from Ready to Align state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunReadyAlign(void)
{
    /* Type the code to do when going from the RUN kRunState_Ready to the RUN kRunState_Align sub-state */
    /* Alignment duration set-up */
    g_sM4Drive.ui16CounterState = g_sM4Drive.sAlignment.ui16Time;
    /* Counter of half alignment duration */
    g_sM4Drive.sAlignment.ui16TimeHalf = (g_sM4Drive.sAlignment.ui16Time / 2U);

    /* set required alignment voltage to Ud */
    g_sM4Drive.sFocPMSM.sUDQReq.fltD = g_sM4Drive.sAlignment.fltUdReq;
    g_sM4Drive.sFocPMSM.sUDQReq.fltQ = 0.0F;

    /* enable passing required position to FOC */
    g_sM4Drive.sFocPMSM.bPosExtOn = TRUE;

    /* disable current FOC */
    g_sM4Drive.sFocPMSM.bCurrentLoopOn = FALSE;

    /* enable Open loop mode in main control structure */
    g_sM4Drive.sFocPMSM.bOpenLoop = TRUE;

    /* Enable PWM output */
    M4_MCDRV_PWM3PH_EN(&g_sM4Pwm3ph);

    /* Sub-state RUN ALIGN */
    g_eM4StateRun = kRunState_Align;
}

/*!
 * @brief Transition from Ready to Spin state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunReadySpin(void)
{
    M4_ClearFOCVariables();

    /* Restore open-loop integrator parameters cleared by M4_ClearFOCVariables() */
    g_sM4Drive.sOpenloop.sFreqIntegrator.a32Gain = M4_SCALAR_INTEG_GAIN;
    g_sM4Drive.sOpenloop.fltFreqMax              = M4_FREQ_MAX;

    g_sM4Drive.sFocPMSM.bCurrentLoopOn = g_sM4Drive.sOpenloop.bCurrentControl;
    g_sM4Drive.sFocPMSM.bPosExtOn = TRUE;
    g_sM4Drive.sFocPMSM.bOpenLoop = TRUE;

    /* Enable PWM output for open-loop spin */
    M4_MCDRV_PWM3PH_EN(&g_sM4Pwm3ph);

    g_eM4StateRun = kRunState_Spin;
}

/*!
 * @brief Transition from Align to Startup state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunAlignStartup(void)
{
    /* Type the code to do when going from the RUN kRunState_Align to the RUN kRunState_Startup sub-state */
    /* Encoder clear hook is a no-op in this sensorless build. */
    M4_MCDRV_ENC_CLEAR(&g_sM4Enc);

    /* Clear application parameters */
    M4_ClearFOCVariables();

    /* Pass required speed to open loop start-up structure */
    if (g_sM4Drive.sSpeed.fltSpeedCmd > 0.0F)
    {
       g_sM4Drive.sStartUp.fltSpeedReq = g_sM4Drive.sStartUp.fltSpeedCatchUp;
    }
    else
    {
       g_sM4Drive.sStartUp.fltSpeedReq = MLIB_Neg_FLT(g_sM4Drive.sStartUp.fltSpeedCatchUp);
    }

    /* Enable Open loop mode in main control structure */
    g_sM4Drive.sStartUp.bOpenLoop = TRUE;
    g_sM4Drive.sFocPMSM.bOpenLoop = TRUE;

    /* Enable Open loop mode in FOC module */
    g_sM4Drive.sFocPMSM.bPosExtOn = TRUE;

    g_sM4Drive.sFocPMSM.ui16SectorSVM = M4_SVM_SECTOR_DEFAULT;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sSpeed.sSpeedFilter);

    /* Go to sub-state RUN STARTUP */
    g_eM4StateRun = kRunState_Startup;
}

/*!
 * @brief Transition from Align to Spin state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunAlignSpin(void)
{
    /* Type the code to do when going from the RUN STARTUP to the RUN SPIN sub-state */
    /* Encoder clear hook is a no-op in this sensorless build. */
    M4_MCDRV_ENC_CLEAR(&g_sM4Enc);

    g_sM4Drive.sFocPMSM.bPosExtOn = TRUE;  /* use external startup/estimator angle path for FOC */
    g_sM4Drive.sFocPMSM.bOpenLoop = FALSE; /* disable parallel runnig openloop and estimator */

    g_sM4Drive.sFocPMSM.ui16SectorSVM = M4_SVM_SECTOR_DEFAULT;
    g_sM4Drive.sFocPMSM.sIDQReq.fltD  = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQReq.fltQ  = 0.0F;

    M4_ClearFOCVariables();

    /* To switch to the RUN SPIN sub-state */
    g_eM4StateRun = kRunState_Spin;
}

/*!
 * @brief Transition from Align to Ready state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunAlignReady(void)
{
    /* Type the code to do when going from the RUN kRunState_Align to the RUN kRunState_Ready sub-state */

    /* Clear FOC accumulators */
    M4_ClearFOCVariables();

    /* Go to sub-state RUN READY */
    g_eM4StateRun = kRunState_Ready;
}

/*!
 * @brief Transition from Startup to Spin state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunStartupSpin(void)
{
    /* Type the code to do when going from the RUN kRunState_Startup to the RUN kRunState_Spin sub-state */
    /* For FOC control switch open loop off in DQ observer */
    if (g_sM4Drive.eControl != kControlMode_Scalar)
    {
        g_sM4Drive.sFocPMSM.bPosExtOn = FALSE; /* disable passing external electrical position to FOC */
        g_sM4Drive.sFocPMSM.bOpenLoop = FALSE; /* disable parallel running open-loop and estimator */
    }

    g_sM4Drive.sSpeed.sSpeedPiParams.fltIAccK_1 = g_sM4Drive.sFocPMSM.sIDQReq.fltQ;
    g_sM4Drive.sSpeed.sSpeedRampParams.fltState = g_sM4Drive.sStartUp.fltSpeedRampOpenLoop;

    /* To switch to the RUN kRunState_Spin sub-state */
    g_eM4StateRun = kRunState_Spin;
}

/*!
 * @brief Transition from Startup to Free-wheel state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunStartupFreewheel(void)
{
    M4_MCDRV_PWM3PH_DIS(&g_sM4Pwm3ph);

    /* Free-wheel duration set-up */
    g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeFullSpeedFreeWheel;

    /* Enter FREEWHEEL sub-state */
    g_eM4StateRun = kRunState_Freewheel;
}

/*!
 * @brief Transition from Spin to Free-wheel state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunSpinFreewheel(void)
{
    /* Type the code to do when going from the RUN SPIN to the RUN FREEWHEEL sub-state */
    /* Set 50% PWM duty cycle */
    g_sM4Drive.sFocPMSM.sDutyABC.f16A = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16B = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16C = FRAC16(0.5);

    g_sM4Drive.sFocPMSM.ui16SectorSVM = M4_SVM_SECTOR_DEFAULT;

    M4_MCDRV_PWM3PH_DIS(&g_sM4Pwm3ph);

    /* Generates a time gap before the alignment to assure the rotor is not rotating */
    g_sM4Drive.ui16CounterState = g_sM4Drive.ui16TimeFullSpeedFreeWheel;

    g_sM4Drive.sFocPMSM.sIDQReq.fltD = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQReq.fltQ = 0.0F;

    g_sM4Drive.sFocPMSM.sUDQReq.fltD = 0.0F;
    g_sM4Drive.sFocPMSM.sUDQReq.fltQ = 0.0F;

    g_sM4Drive.sFocPMSM.sIAlBe.fltAlpha    = 0.0F;
    g_sM4Drive.sFocPMSM.sIAlBe.fltBeta     = 0.0F;
    g_sM4Drive.sFocPMSM.sUAlBeReq.fltAlpha = 0.0F;
    g_sM4Drive.sFocPMSM.sUAlBeReq.fltBeta  = 0.0F;

    /* Enter FREEWHEEL sub-state */
    g_eM4StateRun = kRunState_Freewheel;
}

/*!
 * @brief Transition from Free-wheel to Ready state
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_TransRunFreewheelReady(void)
{
    /* Type the code to do when going from the RUN kRunState_FreeWheel to the RUN kRunState_Ready sub-state */
    /* Clear application parameters */
    M4_ClearFOCVariables();

    M4_MCDRV_PWM3PH_EN(&g_sM4Pwm3ph);

    /* Sub-state RUN READY */
    g_eM4StateRun = kRunState_Ready;
}

/*!
 * @brief Clear FOc variables in global variable
 *
 * @param void  No input parameter
 *
 * @return None
 */
RAM_FUNC_COLD
static void M4_ClearFOCVariables(void)
{
    g_sM4Drive.sAlignment.ui16TimeHalf = 0U;

    /* Clear FOC variables */
    g_sM4Drive.sFocPMSM.sIABC.fltA             = 0.0F;
    g_sM4Drive.sFocPMSM.sIABC.fltB             = 0.0F;
    g_sM4Drive.sFocPMSM.sIABC.fltC             = 0.0F;
    g_sM4Drive.sFocPMSM.sIAlBe.fltAlpha        = 0.0F;
    g_sM4Drive.sFocPMSM.sIAlBe.fltBeta         = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQ.fltD              = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQ.fltQ              = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQReq.fltD           = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQReq.fltQ           = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQError.fltD         = 0.0F;
    g_sM4Drive.sFocPMSM.sIDQError.fltQ         = 0.0F;
    g_sM4Drive.sFocPMSM.sDutyABC.f16A          = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16B          = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sDutyABC.f16C          = FRAC16(0.5);
    g_sM4Drive.sFocPMSM.sUAlBeReq.fltAlpha     = 0.0F;
    g_sM4Drive.sFocPMSM.sUAlBeReq.fltBeta      = 0.0F;
    g_sM4Drive.sFocPMSM.sUDQReq.fltD           = 0.0F;
    g_sM4Drive.sFocPMSM.sUDQReq.fltQ           = 0.0F;
    g_sM4Drive.sFocPMSM.sAnglePosEl.fltSin     = 0.0F;
    g_sM4Drive.sFocPMSM.sAnglePosEl.fltCos     = 0.0F;
    g_sM4Drive.sFocPMSM.sAnglePosEl.fltSin     = 0.0F;
    g_sM4Drive.sFocPMSM.sAnglePosEl.fltCos     = 0.0F;
    g_sM4Drive.sFocPMSM.sIdPiParams.bLimFlag   = FALSE;
    g_sM4Drive.sFocPMSM.sIqPiParams.bLimFlag   = FALSE;
    g_sM4Drive.sFocPMSM.sIdPiParams.fltIAccK_1 = 0.0F;
    g_sM4Drive.sFocPMSM.sIdPiParams.fltIAccK_1 = 0.0F;
    g_sM4Drive.sFocPMSM.sIqPiParams.fltIAccK_1 = 0.0F;
    g_sM4Drive.sFocPMSM.sIqPiParams.fltIAccK_1 = 0.0F;
    g_sM4Drive.sFocPMSM.bIdPiStopInteg = FALSE;
    g_sM4Drive.sFocPMSM.bIqPiStopInteg = FALSE;
    g_sM4Drive.sFocPMSM.sIqReqZCFilter.fltFltBfrX[0] = 0.0F;
    g_sM4Drive.sFocPMSM.sIqReqZCFilter.fltFltBfrY[0] = 0.0F;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sFocPMSM.sIqReqZCFilter);

    /* Clear Speed control state variables */
    g_sM4Drive.sSpeed.sSpeedRampParams.fltState  = 0.0F;
    g_sM4Drive.sSpeed.fltSpeed                   = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedFilt               = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedError              = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedRamp               = 0.0F;
    g_sM4Drive.sSpeed.fltSpeedCmdFilt            = 0.0F;
    g_sM4Drive.sSpeed.sSpeedPiParams.fltIAccK_1  = 0.0F;
    g_sM4Drive.sSpeed.sSpeedPiParams.bLimFlag    = FALSE;
    g_sM4Drive.sSpeed.sSpeedFilter.fltFltBfrX[0] = 0.0F;
    g_sM4Drive.sSpeed.sSpeedFilter.fltFltBfrY[0] = 0.0F;
    g_sM4Drive.sSpeed.bSpeedPiStopInteg          = FALSE;
    s_ui16M4SpeedFeedbackRejectStreak = 0U;

    g_sM4Drive.sSpeed.sSpeedCmdZCFilter.fltFltBfrX[0] = 0.0F;
    g_sM4Drive.sSpeed.sSpeedCmdZCFilter.fltFltBfrY[0] = 0.0F;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sSpeed.sSpeedFilter);
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sSpeed.sSpeedCmdZCFilter);

    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sFocPMSM.sSpeedElEstFilt);


    g_sM4Drive.sPosition.sPositionPiParams.fltIAccK_1  = 0.0F;
    g_sM4Drive.sPosition.sPositionPiParams.bLimFlag    = FALSE;
    g_sM4Drive.sPosition.bPositionPiStopInteg = FALSE;
    g_sM4Drive.sPosition.sSpeedReqZCFilter.fltFltBfrX[0] = 0.0F;
    g_sM4Drive.sPosition.sSpeedReqZCFilter.fltFltBfrY[0] = 0.0F;
    GDFLIB_FilterIIR1Init_FLT(&g_sM4Drive.sPosition.sSpeedReqZCFilter);

    g_sM4Drive.sPosition.fltPositionCmd_stored = 0.0F;
    g_sM4Drive.sPosition.fltFirstDerivation_stored = 0.0F;

    /* Init Blocked rotor filter */
    GDFLIB_FilterMAInit_FLT(0.0F, &g_sM4Drive.msM2BlockedRotorUqFilt);

    /* Clear Scalar control variables */
    g_sM4Drive.sScalarCtrl.fltFreqRamp                 = 0.0F;
    g_sM4Drive.sScalarCtrl.f16PosElScalar              = FRAC16(0.0);
    g_sM4Drive.sScalarCtrl.sUDQReq.fltD                = 0.0F;
    g_sM4Drive.sScalarCtrl.sUDQReq.fltQ                = 0.0F;
    g_sM4Drive.sScalarCtrl.sFreqIntegrator.f32IAccK_1  = 0;
    g_sM4Drive.sScalarCtrl.sFreqIntegrator.f16InValK_1 = 0;
    g_sM4Drive.sScalarCtrl.sFreqRampParams.fltState    = 0.0F;

    /* Clear Open Loop control variables */
    GFLIB_IntegratorInit_F16(FRAC16(0.0F), &g_sM4Drive.sOpenloop.sFreqIntegrator);
    g_sM4Drive.sOpenloop.f16PosElExt                   = FRAC16(0.0);
    g_sM4Drive.sOpenloop.f16Theta                      = FRAC16(0);
    g_sM4Drive.sOpenloop.sUDQReq.fltD                  = 0.0F;
    g_sM4Drive.sOpenloop.sUDQReq.fltQ                  = 0.0F;
    g_sM4Drive.sOpenloop.sIDQReq.fltD                  = 0.0F;
    g_sM4Drive.sOpenloop.sIDQReq.fltQ                  = 0.0F;
    g_sM4Drive.sOpenloop.fltFreqReq                    = 0.0F;

    /* Clear Startup variables */
    g_sM4Drive.sStartUp.f16PosMerged                      = 0;
    g_sM4Drive.sStartUp.f16PosEst                         = 0;
    g_sM4Drive.sStartUp.f16PosGen                         = 0;
    g_sM4Drive.sStartUp.f16RatioMerging                   = 0;
    g_sM4Drive.sStartUp.fltSpeedRampOpenLoop              = 0.0F;
    g_sM4Drive.sStartUp.fltSpeedReq                       = 0.0F;
    g_sM4Drive.sStartUp.sSpeedIntegrator.f32IAccK_1       = 0;
    g_sM4Drive.sStartUp.sSpeedIntegrator.f16InValK_1      = 0;
    g_sM4Drive.sStartUp.sSpeedRampOpenLoopParams.fltState = 0.0F;

    /* Clear BEMF and Tracking observers state variables */
    AMCLIB_PMSMBemfObsrvDQInit_A32fff(&g_sM4Drive.sFocPMSM.sBemfObsrv);
    AMCLIB_TrackObsrvInit_A32af(ACC32(0.0), &g_sM4Drive.sFocPMSM.sTo);
}

/*!
 * @brief Fault detention routine - check various faults
 *
 * @param void  No input parameter
 *
 * @return None
 */
FAULT_FUNC_LIB
static void M4_FaultDetection(void)
{
    /* Clearing actual faults before detecting them again  */
    /* Clear all pending faults */
    FAULT_CLEAR_ALL(g_sM4Drive.sFaultIdPending);

    /* Clear fault captured manually if required. */
    if (g_sM4Drive.bFaultClearMan)
    {
        /* Clear fault captured */
        FAULT_CLEAR_ALL(g_sM4Drive.sFaultIdCaptured);
        g_sM4Drive.bFaultClearMan = FALSE;
    }

    /* Fault:   DC-bus over-current */
    if (M4_MCDRV_PWM3PH_FLT_GET(&g_sM4Pwm3ph))
    {
       FAULT_SET(g_sM4Drive.sFaultIdPending, FAULT_I_DCBUS_OVER);
    }

    /* Fault:   DC-bus over-voltage */
    if (g_sM4Drive.sFocPMSM.fltUDcBusFilt > g_sM4Drive.sFaultThresholds.fltUDcBusOver)
    {
       FAULT_SET(g_sM4Drive.sFaultIdPending, FAULT_U_DCBUS_OVER);
    }

    /* Fault:   DC-bus under-voltage */
    if (g_sM4Drive.sFocPMSM.fltUDcBusFilt < g_sM4Drive.sFaultThresholds.fltUDcBusUnder)
    {
       FAULT_SET(g_sM4Drive.sFaultIdPending, FAULT_U_DCBUS_UNDER);
    }

    /* Check only in SPEED_FOC control, RUN state, kRunState_Spin and kRunState_FreeWheel sub-states */
    if ((g_sM4Drive.eControl == kControlMode_SpeedFOC) && (g_sM4Ctrl.eState == kSM_AppRun) &&
        (g_eM4StateRun == kRunState_Spin || g_eM4StateRun == kRunState_Freewheel))
    {
        /* Fault: Overload  */
        float_t fltSpeedFiltAbs = MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedFilt);
        float_t fltSpeedRampAbs = MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedRamp);

        if ((fltSpeedFiltAbs < g_sM4Drive.sFaultThresholds.fltSpeedMin) &&
            (fltSpeedRampAbs > g_sM4Drive.sFaultThresholds.fltSpeedMin) &&
            (g_sM4Drive.sSpeed.bSpeedPiStopInteg == TRUE))
        {
           FAULT_SET(g_sM4Drive.sFaultIdPending, FAULT_LOAD_OVER);
        }

        /* Fault: Over-speed  */
        if ((MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedFilt) > g_sM4Drive.sFaultThresholds.fltSpeedOver) &&
            (MLIB_Abs_FLT(g_sM4Drive.sSpeed.fltSpeedCmd) > g_sM4Drive.sFaultThresholds.fltSpeedMin))
        {
           FAULT_SET(g_sM4Drive.sFaultIdPending, FAULT_SPEED_OVER);
        }

        /* Fault: Blocked rotor detection */
        if(M4_POSPE_SENSOR() == 0U)
        {
            /* Filter of bemf Uq voltage */
            g_sM4Drive.fltBemfUqAvg =
                MLIB_Abs_FLT(GDFLIB_FilterMA_FLT(g_sM4Drive.sFocPMSM.sBemfObsrv.sEObsrv.fltQ, &g_sM4Drive.msM2BlockedRotorUqFilt));

            /* Check the bemf Uq voltage threshold only in kRunState_Spin - RUN state */
            if ((g_sM4Drive.fltBemfUqAvg < g_sM4Drive.sFaultThresholds.fltUqBemf) && (g_eM4StateRun == kRunState_Spin))
            {
                    g_sM4Drive.ui16BlockRotorCnt++;
            }
            else
            {
                    g_sM4Drive.ui16BlockRotorCnt = 0U;
            }
        }

        /* For bemf voltage detected above limit longer than defined period number set blocked rotor fault*/
        if (g_sM4Drive.ui16BlockRotorCnt > g_sM4Drive.sFaultThresholds.ui16BlockedPerNum)
        {
            FAULT_SET(g_sM4Drive.sFaultIdPending, FAULT_ROTOR_BLOCKED);
            g_sM4Drive.ui16BlockRotorCnt = 0U;
        }
    }

    /* Mask pending faults by enable structure */
    g_sM4Drive.sFaultIdPending &= g_sM4Drive.sFaultIdEnable;

    /* Pass fault to Fault ID Captured */
    g_sM4Drive.sFaultIdCaptured |= g_sM4Drive.sFaultIdPending;
}

RAM_FUNC_COLD
static float_t M4_FilterSpeedFeedback(float_t fltSpeedFeedback)
{
    float_t fltRamp = g_sM4Drive.sSpeed.fltSpeedRamp;
    float_t fltRampAbs = MLIB_Abs_FLT(fltRamp);
    float_t fltMin = g_sM4Drive.sFaultThresholds.fltSpeedMin;
    bool_t bOppositeSign = (((fltRamp > 0.0F) && (fltSpeedFeedback < 0.0F)) ||
                            ((fltRamp < 0.0F) && (fltSpeedFeedback > 0.0F)));

    if ((fltRampAbs > fltMin) &&
        (bOppositeSign == TRUE) &&
        (s_ui16M4SpeedFeedbackRejectStreak < M4_SPEED_FEEDBACK_REVERSAL_REJECT_LIMIT))
    {
        s_ui16M4SpeedFeedbackRejectStreak++;
        g_u16M4SpeedFeedbackRejects++;
        g_fltM4SpeedFeedbackRejected = fltSpeedFeedback;
        return g_sM4Drive.sSpeed.fltSpeedFilt;
    }

    s_ui16M4SpeedFeedbackRejectStreak = 0U;
    return fltSpeedFeedback;
}
/*******************************************************************************
 * API
 ******************************************************************************/

/*!
 * @brief Set application switch value to On or Off mode
 *
 * @param bValue  bool value, true - On of false - Off
 *
 * @return None
 */
RAM_FUNC_COLD
void M4_SetAppSwitch(bool_t bValue)
{
    g_bM4SwitchAppOnOff = bValue;
}

/*!
 * @brief Get application switch value
 *
 * @param void  No input parameter
 *
 * @return bool_t Return bool value, true or false
 */
RAM_FUNC_COLD
bool_t M4_GetAppSwitch(void)
{
    return (g_bM4SwitchAppOnOff);
}

/*!
 * @brief Get application state
 *
 * @param void  No input parameter
 *
 * @return uint16_t Return current application state
 */
RAM_FUNC_COLD
uint16_t M4_GetAppState(void)
{
    return ((uint16_t)g_sM4Ctrl.eState);
}

/*!
 * @brief Set spin speed of the motor in float value
 *
 * @param fltSpeedCmd  Speed command - set speed
 *
 * @return None
 */
RAM_FUNC_COLD
void M4_SetSpeed(float_t fltSpeedCmd)
{
    if (g_bM4SwitchAppOnOff)
    {
        /* Set speed */
        if (MLIB_Abs_FLT(fltSpeedCmd / g_fltM4speedAngularScale) < g_sM4Drive.sStartUp.fltSpeedCatchUp)
        {
            g_sM4Drive.sSpeed.fltSpeedCmd = 0.0F;
        }
        else if (MLIB_Abs_FLT(fltSpeedCmd / g_fltM4speedAngularScale) > M4_N_NOM)
        {
            g_sM4Drive.sSpeed.fltSpeedCmd = 0.0F;
        }
        else
        {
            g_sM4Drive.sSpeed.fltSpeedCmd = fltSpeedCmd / g_fltM4speedAngularScale;
        }
    }
    else
    {
        /* Set zero speed */
        g_sM4Drive.sSpeed.fltSpeedCmd = 0.0F;
    }
}

/*!
 * @brief Set position of the motor
 *
 * @param a32PositionCmdDemo  Position command - set position
 *
 * @return None
 */
RAM_FUNC_COLD
void M4_SetPosition(acc32_t a32PositionCmdDemo)
{
    if (g_bM4SwitchAppOnOff)
    {
        /* Set position */
        g_sM4Drive.sPosition.a32PositionCmd = a32PositionCmdDemo;
    }
    else
    {
        /* Set zero position */
        g_sM4Drive.sPosition.a32PositionCmd = ACC32(0.0);
    }
}

/*!
 * @brief Get spin speed of the motor in float value
 *
 * @param void  No input parameter
 *
 * @return float_t Float value of the current speed
 */
RAM_FUNC_COLD
float_t M4_GetSpeed(void)
{
    /* Return speed */
    return g_sM4Drive.sSpeed.fltSpeedCmd;
}





