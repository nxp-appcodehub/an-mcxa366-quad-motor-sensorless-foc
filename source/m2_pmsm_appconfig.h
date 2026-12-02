/*
    * Copyright 2025 NXP
    *
    * SPDX-License-Identifier: BSD-3-Clause
*/

/*
    * FILE NAME: ../../source/m2_pmsm_appconfig.h
    * DATE: Mon Sep 21 2026, 17:48:13
*/

/*
{
    "parameters": {
        "parametersPP": 7,
        "parametersRs": 7.8,
        "parametersLd": 0.0025,
        "parametersLq": 0.0035,
        "parametersKe": 0.0138,
        "parametersJ": 0.0000016,
        "parametersIphNom": 2,
        "parametersUphNom": 15,
        "parametersNnom": 4000,
        "parametersImax": 3.3,
        "parametersUdcbMax": 60.8,
        "parametersUdcbTrip": 29,
        "parametersUdcbUnder": 9,
        "parametersUdcbOver": 14.5,
        "parametersNover": 4399,
        "parametersNmin": 150,
        "parametersEblock": 1.4,
        "parametersEblockPer": 2000,
        "parametersNmax": 4400,
        "parametersUdcbIIRf0": 100,
        "parametersCalibDuration": 0.2,
        "parametersFaultDuration": 2,
        "parametersFreewheelDuration": 1.5,
        "parametersScalarUqMin": 1,
        "parametersAlignVoltage": 1.2,
        "parametersAlignDuration": 0.4,
        "parametersScalarVHzRatio": 100
    },
    "currentLoop": {
        "currentLoopSampleTime": 0.0000625,
        "currentLoopF0": 600,
        "currentLoopKsi": 1,
        "currentLoopOutputLimit": 90
    },
    "speedLoop": {
        "speedLoopSampleTime": 0.001,
        "speedLoopF0": 1,
        "speedLoopKsi": 1,
        "speedLoopIncUp": 2000,
        "speedLoopIncDown": 2000,
        "speedLoopCutOffFreq": 100,
        "speedLoopUpperLimit": 0.03,
        "speedLoopLowerLimit": -0.03,
        "speedLoopSLKp": 0.003,
        "speedLoopSLKi": 0.001,
        "speedLoopManualConstantTunning": false
    },
    "positionLoop": {
        "positionLoopSampleTime": 0.001,
        "positionLoopF0": 5,
        "positionLoopKsi": 1,
        "servo_positionLoopUpperLimit": 2000,
        "servo_positionLoopLowerLimit": -2000,
        "servo_speedLoopUpperLimit": 2,
        "servo_speedLoopLowerLimit": -2
    },
    "sensorless": {
        "sensorlessBemfObsrvF0": 600,
        "sensorlessBemfObsrvKsi": 1,
        "sensorlessTrackObsrvF0": 200,
        "sensorlessTrackObsrvKsi": 1,
        "sensorlessTrackObsrvIIRSpeedCutOff": 400,
        "sensorlessStartupRamp": 400,
        "sensorlessStartupCurrent": 0.05,
        "sensorlessMergingSpeed": 200,
        "sensorlessMergingCoeff": 100
    }
}
*/

/*
{
    "motorName": "DengFOC_2208",
    "motorDescription": "DengFOC 2208 BLDC, PP7, KV100, Rs=7.8ohm, Ld=2.5mH, Lq=3.5mH, 12V/3S"
}
*/

#ifndef __M2_PMSM_APPCONFIG_H
#define __M2_PMSM_APPCONFIG_H

/* PARAMETERS*/
#define M2_MOTOR_PP (7)
#define M2_I_PH_NOM (2.0F)
#define M2_N_NOM (2932.15F)
#define M2_I_MAX (3.3F)
/* Bus-voltage normalization full scale, in volts, used with M2_U_MAX
 * and the fixed 12 V fallback. This is not the DengFOC adapter divider
 * range and must not be retuned to match the supply voltage. Optional
 * bus sampling uses DENGFOC_POWER_ADC_FULL_SCALE_V instead. */
#define M2_U_DCB_MAX (60.8F)
/* Braking chopper threshold, in volts, not a protection level. The
 * state machine compares the filtered bus against it with hysteresis
 * and calls M2_BRAKE_SET or M2_BRAKE_CLEAR, both of which are empty
 * macros because this hardware has no braking resistor. */
#define M2_U_DCB_TRIP (29.0F)
/* Undervoltage threshold for the nominal 12 V bench supply, in volts.
 * Active only with DENGFOC_POWER_ADC_ENABLE=1 and dependent on a valid,
 * representative bus sample; this is not a qualified battery cutoff. */
#define M2_U_DCB_UNDERVOLTAGE (9.0F)
/* Overvoltage threshold for the nominal 12 V bench supply, in volts.
 * Active only with DENGFOC_POWER_ADC_ENABLE=1. Validate measurement
 * accuracy and regenerative transients before relying on this limit. */
#define M2_U_DCB_OVERVOLTAGE (14.5F)
#define M2_N_OVERSPEED (3224.64F)
#define M2_N_MIN (109.956F)
#define M2_E_BLOCK_TRH (1.4F)
#define M2_E_BLOCK_PER (2000)
#define M2_N_MAX (3225.37F)
#define M2_CALIB_DURATION (200)
#define M2_FAULT_DURATION (2000)
#define M2_FREEWHEEL_DURATION (1500)
#define M2_SCALAR_UQ_MIN (1.0F)
#define M2_ALIGN_VOLTAGE (1.2F)
#define M2_ALIGN_DURATION (6400)
#define M2_U_MAX (35.1029F)
#define M2_FREQ_MAX (513.333F)
#define M2_N_ANGULAR_MAX (1.36419F)
#define M2_UDCB_IIR_B0 (0.0192568F)
#define M2_UDCB_IIR_B1 (0.0192568F)
#define M2_UDCB_IIR_A1 (0.961486F)
#define M2_SCALAR_VHZ_FACTOR_GAIN (0.0321429F)
#define M2_SCALAR_INTEG_GAIN ACC32(0.0641667)
#define M2_SCALAR_RAMP_UP (0.0145833F)
#define M2_SCALAR_RAMP_DOWN (0.0145833F)
/* CURRENTLOOP*/
#define M2_D_KP_GAIN (11.0496F)
#define M2_D_KI_GAIN (1.11033F)
#define M2_Q_KP_GAIN (18.5894F)
#define M2_Q_KI_GAIN (1.55446F)
#define M2_Q_IIR_ZC_B0 (0.0771681F)
#define M2_Q_IIR_ZC_B1 (0.0771681F)
#define M2_Q_IIR_ZC_A1 (0.845664F)
#define M2_CLOOP_LIMIT (0.519615F)
/* SPEEDLOOP*/
#define M2_SPEED_RAMP_UP (1.46608F)
#define M2_SPEED_RAMP_DOWN (1.46608F)
#define M2_SPEED_LOOP_HIGH_LIMIT (0.03F)
#define M2_SPEED_LOOP_LOW_LIMIT (-0.03F)
#define M2_SPEED_PI_PROP_GAIN (0.000208139F)
#define M2_SPEED_PI_INTEG_GAIN (3.26943e-7F)
#define M2_SPEED_IIR_B0 (0.239057F)
#define M2_SPEED_IIR_B1 (0.239057F)
#define M2_SPEED_IIR_A1 (0.521886F)
#define M2_SPEED_IIR_ZC_B0 (0.00156833F)
#define M2_SPEED_IIR_ZC_B1 (0.00156833F)
#define M2_SPEED_IIR_ZC_A1 (0.996863F)
/* POSITIONLOOP*/
#define M2_SERVO_POSITION_P_HIGH_LIMIT (1466.08F)
#define M2_SERVO_POSITION_P_LOW_LIMIT (-1466.08F)
#define M2_SERVO_POSITION_P_PROP_GAIN (460.582F)
#define M2_SERVO_FEED_FRWD_K1 (29.3215F)
#define M2_SERVO_FEED_FRWD_K2 (0.466667F)
#define M2_SERVO_IIR_ZC_B0 (0.0154650F)
#define M2_SERVO_IIR_ZC_B1 (0.0154650F)
#define M2_SERVO_IIR_ZC_A1 (0.969070F)
#define M2_SERVO_SPEED_PI_PROP_GAIN (0.00156104F)
#define M2_SERVO_SPEED_PI_INTEG_GAIN (0.0000245208F)
#define M2_SERVO_SPEED_PI_HIGH_LIMIT (2.0F)
#define M2_SERVO_SPEED_PI_LOW_LIMIT (-2.0F)
/* SENSORLESS*/
#define M2_OL_START_RAMP_INC (0.0183260F)
#define M2_OL_START_I (0.05F)
#define M2_MERG_SPEED_TRH (146.608F)
#define M2_MERG_COEFF FRAC16(0.00146484)
#define M2_I_SCALE (0.836820F)
#define M2_U_SCALE (0.0209205F)
#define M2_E_SCALE (0.0209205F)
#define M2_WI_SCALE (0.0000732218F)
#define M2_BEMF_DQ_KP_GAIN (11.0496F)
#define M2_BEMF_DQ_KI_GAIN (2.22066F)
#define M2_TO_KP_GAIN (2513.27F)
#define M2_TO_KI_GAIN (98.6960F)
#define M2_TO_THETA_GAIN (0.0000198944F)
#define M2_TO_SPEED_IIR_B0 (0.0728205F)
#define M2_TO_SPEED_IIR_B1 (0.0728205F)
#define M2_TO_SPEED_IIR_A1 (0.854359F)
/* USER INPUT START */
#define AA 1
#define BB 3
#define CC 4
#define DD 2
/* USER INPUT END */
#endif /* __M2_PMSM_APPCONFIG_H */
