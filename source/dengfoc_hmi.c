/*
 * Copyright 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "dengfoc_hmi.h"

#include "board.h"
#include "dengfoc_motor_config.h"
#include "fsl_device_registers.h"
#include "fsl_gpio.h"
#include "fsl_lpadc.h"
#include "slcd_init.h"
#include "m1_sm_snsless_enc.h"
#include "m2_sm_snsless_enc.h"
#include "m3_sm_snsless_enc.h"
#include "m4_sm_snsless_enc.h"

#define HMI_BUTTON_DEBOUNCE_MS       (25U)
#define HMI_BUTTON_LONG_PRESS_MS     (800U)
#define HMI_SPEED_MIN_RPM            (-600.0F)
#define HMI_SPEED_MAX_RPM            (600.0F)
#define HMI_SPEED_CYCLE_COUNT        (10U)
#define HMI_MANUAL_DEFAULT_SPEED_RPM (300.0F)
#define HMI_SPEED_OVERRIDE_EPSILON   (0.0005F)
#define HMI_POWER_ADC_FRAC16_FULL    (32768.0F)
#define HMI_SLCD_UPDATE_PERIOD_MS    (250U)
#define HMI_AUTO_QUEUE_START_MS      (1000U)
#define HMI_AUTO_QUEUE_STEADY_MS   (2000U)
#define HMI_AUTO_QUEUE_PAUSE_MS      (500U)
#if DENGFOC_MOTOR_MODE_HAS_M4
#define HMI_AUTO_QUEUE_STEP_COUNT    (12U)
#elif DENGFOC_MOTOR_MODE_HAS_M3
#define HMI_AUTO_QUEUE_STEP_COUNT    (10U)
#elif DENGFOC_MOTOR_MODE_HAS_M2
#define HMI_AUTO_QUEUE_STEP_COUNT    (8U)
#else
#define HMI_AUTO_QUEUE_STEP_COUNT    (6U)
#endif

typedef struct _hmi_button_state
{
    uint8_t rawPressed;
    uint8_t stablePressed;
    uint8_t longEventSent;
    uint16_t stableTicks;
    uint16_t pressedTicks;
} hmi_button_state_t;

typedef struct _hmi_motor_shadow
{
    uint16_t appSwitch;
    uint16_t controlMode;
    float speedCmd;
} hmi_motor_shadow_t;

typedef struct _hmi_auto_queue_step
{
    float m1SpeedRpm;
    float m2SpeedRpm;
    float m3SpeedRpm;
    float m4SpeedRpm;
    uint16_t durationMs;
} hmi_auto_queue_step_t;

volatile uint16_t g_u16HmiEnabled = 1U;
volatile uint16_t g_u16HmiControlOwner = DENGFOC_HMI_OWNER_FREEMASTER;
volatile uint16_t g_u16HmiMode = DENGFOC_HMI_MODE_AUTO_QUEUE;
volatile uint16_t g_u16HmiSelectedMotor = DENGFOC_HMI_TARGET_ALL;
volatile uint16_t g_u16HmiSpeedPresetIndex = 0U;
volatile uint16_t g_u16HmiRunRequest = 0U;
volatile uint16_t g_u16HmiLastButtonEvent = 0U;
volatile uint16_t g_u16HmiSlcdInitialized = 0U;
volatile uint16_t g_u16HmiAutoQueueEnabled = 0U;
volatile uint16_t g_u16HmiAutoQueueStep = 0U;
volatile uint32_t g_u32HmiAutoQueueCycles = 0U;
volatile uint32_t g_u32HmiFmOverrideCount = 0U;
volatile float g_fltHmiSpeedPresetRpm = 0.0F;

volatile uint16_t g_u16PowerAdcRaw = 0U;
volatile uint16_t g_u16PowerAdcValid = 0U;
volatile uint16_t g_u16PowerAdcCmdSource = 0U;
volatile uint16_t g_u16PowerAdcTriggerSource = 0U;
volatile uint16_t g_u16PowerAdcLoopCount = 0U;
volatile uint32_t g_u32PowerAdcResfifoWord = 0U;
volatile uint32_t g_u32PowerAdcSampleCount = 0U;
volatile uint32_t g_u32PowerAdcMissCount = 0U;
volatile float g_fltPowerAdcBusVoltage = 12.0F;
volatile float g_fltPowerAdcBusVoltageScale = 36.3F;

static hmi_button_state_t s_sw2;
static hmi_button_state_t s_sw3;

static hmi_motor_shadow_t s_shadow[4];
static uint16_t s_autoQueueTickMs;
static uint16_t s_slcdTick;
static const float s_hmiSpeedCycleRpm[HMI_SPEED_CYCLE_COUNT] = {0.0F, 300.0F, 400.0F, 500.0F, 600.0F, 0.0F, -300.0F, -400.0F, -500.0F, -600.0F};
static const hmi_auto_queue_step_t s_hmiAutoQueue[HMI_AUTO_QUEUE_STEP_COUNT] = {
#if DENGFOC_MOTOR_MODE_HAS_M4
    { 300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    { 300.0F,  300.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    { 300.0F,  300.0F,  300.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    { 300.0F,  300.0F,  300.0F,  300.0F, HMI_AUTO_QUEUE_STEADY_MS },
    { 600.0F,  600.0F,  600.0F,  600.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  },
    {-300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    {-300.0F, -300.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    {-300.0F, -300.0F, -300.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    {-300.0F, -300.0F, -300.0F, -300.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {-600.0F, -600.0F, -600.0F, -600.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  }
#elif DENGFOC_MOTOR_MODE_HAS_M3
    { 300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    { 300.0F,  300.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    { 300.0F,  300.0F,  300.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    { 600.0F,  600.0F,  600.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  },
    {-300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    {-300.0F, -300.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    {-300.0F, -300.0F, -300.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {-600.0F, -600.0F, -600.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  }
#elif DENGFOC_MOTOR_MODE_HAS_M2
    { 300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    { 300.0F,  300.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    { 600.0F,  600.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  },
    {-300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_START_MS  },
    {-300.0F, -300.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {-600.0F, -600.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  }
#else
    { 300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    { 600.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  },
    {-300.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {-600.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_STEADY_MS },
    {   0.0F,    0.0F,    0.0F,    0.0F, HMI_AUTO_QUEUE_PAUSE_MS  }
#endif
};

static float HMI_AbsFloat(float value)
{
    return (value < 0.0F) ? -value : value;
}

static float HMI_ClampSpeedRpm(float speedRpm)
{
    float clampedSpeed = speedRpm;

    if (clampedSpeed < HMI_SPEED_MIN_RPM)
    {
        clampedSpeed = HMI_SPEED_MIN_RPM;
    }
    else if (clampedSpeed > HMI_SPEED_MAX_RPM)
    {
        clampedSpeed = HMI_SPEED_MAX_RPM;
    }
    else
    {
        /* In range. */
    }

    return clampedSpeed;
}

static uint16_t HMI_GetNearestSpeedCycleIndex(float speedRpm)
{
    uint16_t index;
    uint16_t nearestIndex = 0U;
    float nearestError = HMI_AbsFloat(speedRpm - s_hmiSpeedCycleRpm[0]);

    if ((speedRpm == 0.0F) && (g_u16HmiSpeedPresetIndex == 5U))
    {
        return 5U;
    }

    for (index = 1U; index < HMI_SPEED_CYCLE_COUNT; index++)
    {
        float error = HMI_AbsFloat(speedRpm - s_hmiSpeedCycleRpm[index]);

        if (error < nearestError)
        {
            nearestError = error;
            nearestIndex = index;
        }
    }

    return nearestIndex;
}

static void HMI_SetLocalSpeedRpm(float speedRpm)
{
    float clampedSpeed = HMI_ClampSpeedRpm(speedRpm);

    g_fltHmiSpeedPresetRpm = clampedSpeed;
    g_u16HmiSpeedPresetIndex = HMI_GetNearestSpeedCycleIndex(clampedSpeed);
}

static float HMI_GetNextCyclicSpeedRpm(void)
{
    uint16_t nextIndex = g_u16HmiSpeedPresetIndex + 1U;

    if (nextIndex >= HMI_SPEED_CYCLE_COUNT)
    {
        nextIndex = 0U;
    }

    g_u16HmiSpeedPresetIndex = nextIndex;
    g_fltHmiSpeedPresetRpm = s_hmiSpeedCycleRpm[nextIndex];

    return g_fltHmiSpeedPresetRpm;
}

static uint16_t HMI_GetLastMotorTarget(void)
{
#if DENGFOC_MOTOR_MODE_HAS_M4
    return DENGFOC_HMI_TARGET_M4;
#elif DENGFOC_MOTOR_MODE_HAS_M3
    return DENGFOC_HMI_TARGET_M3;
#elif DENGFOC_MOTOR_MODE_HAS_M2
    return DENGFOC_HMI_TARGET_M2;
#else
    return DENGFOC_HMI_TARGET_M1;
#endif
}

static void HMI_SnapshotMotor(uint16_t target)
{
    uint16_t index = target - 1U;

    switch (target)
    {
#if DENGFOC_MOTOR_MODE_HAS_M1
        case DENGFOC_HMI_TARGET_M1:
            s_shadow[index].appSwitch = (uint16_t)M1_GetAppSwitch();
            s_shadow[index].controlMode = (uint16_t)g_sM1Drive.eControl;
            s_shadow[index].speedCmd = g_sM1Drive.sSpeed.fltSpeedCmd;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
        case DENGFOC_HMI_TARGET_M2:
            s_shadow[index].appSwitch = (uint16_t)M2_GetAppSwitch();
            s_shadow[index].controlMode = (uint16_t)g_sM2Drive.eControl;
            s_shadow[index].speedCmd = g_sM2Drive.sSpeed.fltSpeedCmd;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
        case DENGFOC_HMI_TARGET_M3:
            s_shadow[index].appSwitch = (uint16_t)M3_GetAppSwitch();
            s_shadow[index].controlMode = (uint16_t)g_sM3Drive.eControl;
            s_shadow[index].speedCmd = g_sM3Drive.sSpeed.fltSpeedCmd;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
        case DENGFOC_HMI_TARGET_M4:
            s_shadow[index].appSwitch = (uint16_t)M4_GetAppSwitch();
            s_shadow[index].controlMode = (uint16_t)g_sM4Drive.eControl;
            s_shadow[index].speedCmd = g_sM4Drive.sSpeed.fltSpeedCmd;
            break;
#endif
        default:
            break;
    }
}

static void HMI_SnapshotAllMotors(void)
{
    uint16_t target;
    uint16_t lastTarget = HMI_GetLastMotorTarget();

    for (target = DENGFOC_HMI_TARGET_M1; target <= lastTarget; target++)
    {
        HMI_SnapshotMotor(target);
    }
}

static uint16_t HMI_MotorChangedFromShadow(uint16_t target)
{
    uint16_t changed = 0U;
    uint16_t index = target - 1U;

    switch (target)
    {
#if DENGFOC_MOTOR_MODE_HAS_M1
        case DENGFOC_HMI_TARGET_M1:
            changed = (((uint16_t)M1_GetAppSwitch() != s_shadow[index].appSwitch) ||
                       ((uint16_t)g_sM1Drive.eControl != s_shadow[index].controlMode) ||
                       (HMI_AbsFloat(g_sM1Drive.sSpeed.fltSpeedCmd - s_shadow[index].speedCmd) >
                        HMI_SPEED_OVERRIDE_EPSILON)) ? 1U : 0U;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
        case DENGFOC_HMI_TARGET_M2:
            changed = (((uint16_t)M2_GetAppSwitch() != s_shadow[index].appSwitch) ||
                       ((uint16_t)g_sM2Drive.eControl != s_shadow[index].controlMode) ||
                       (HMI_AbsFloat(g_sM2Drive.sSpeed.fltSpeedCmd - s_shadow[index].speedCmd) >
                        HMI_SPEED_OVERRIDE_EPSILON)) ? 1U : 0U;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
        case DENGFOC_HMI_TARGET_M3:
            changed = (((uint16_t)M3_GetAppSwitch() != s_shadow[index].appSwitch) ||
                       ((uint16_t)g_sM3Drive.eControl != s_shadow[index].controlMode) ||
                       (HMI_AbsFloat(g_sM3Drive.sSpeed.fltSpeedCmd - s_shadow[index].speedCmd) >
                        HMI_SPEED_OVERRIDE_EPSILON)) ? 1U : 0U;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
        case DENGFOC_HMI_TARGET_M4:
            changed = (((uint16_t)M4_GetAppSwitch() != s_shadow[index].appSwitch) ||
                       ((uint16_t)g_sM4Drive.eControl != s_shadow[index].controlMode) ||
                       (HMI_AbsFloat(g_sM4Drive.sSpeed.fltSpeedCmd - s_shadow[index].speedCmd) >
                        HMI_SPEED_OVERRIDE_EPSILON)) ? 1U : 0U;
            break;
#endif
        default:
            break;
    }

    return changed;
}

/*!
 * @brief Tells whether one given motor is switched on.
 *
 * This is the single place that answers "is motor N running", so the
 * button logic and the SLCD readout cannot drift apart.
 */
static uint16_t HMI_MotorIsRunning(uint16_t target)
{
    uint16_t running = 0U;

    switch (target)
    {
#if DENGFOC_MOTOR_MODE_HAS_M1
        case DENGFOC_HMI_TARGET_M1:
            running = (uint16_t)M1_GetAppSwitch();
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
        case DENGFOC_HMI_TARGET_M2:
            running = (uint16_t)M2_GetAppSwitch();
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
        case DENGFOC_HMI_TARGET_M3:
            running = (uint16_t)M3_GetAppSwitch();
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
        case DENGFOC_HMI_TARGET_M4:
            running = (uint16_t)M4_GetAppSwitch();
            break;
#endif
        default:
            running = 0U;
            break;
    }

    return running;
}

static uint16_t HMI_AnyMotorIsRunning(void)
{
    uint16_t target;
    uint16_t lastTarget = HMI_GetLastMotorTarget();
    uint16_t running = 0U;

    for (target = DENGFOC_HMI_TARGET_M1; target <= lastTarget; target++)
    {
        running |= HMI_MotorIsRunning(target);
    }

    return running;
}

/*!
 * @brief Tells whether one given motor sits in the FAULT state.
 *
 * The app switch cannot answer this, because the fault fast loop clears it
 * on every pass, which makes a faulted drive look merely idle. The state
 * machine state is the honest source, and Mx_GetAppState is already
 * exported for it.
 */
static uint16_t HMI_MotorIsFaulted(uint16_t target)
{
    uint16_t faulted = 0U;

    switch (target)
    {
#if DENGFOC_MOTOR_MODE_HAS_M1
        case DENGFOC_HMI_TARGET_M1:
            faulted = (M1_GetAppState() == (uint16_t)kSM_AppFault) ? 1U : 0U;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
        case DENGFOC_HMI_TARGET_M2:
            faulted = (M2_GetAppState() == (uint16_t)kSM_AppFault) ? 1U : 0U;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
        case DENGFOC_HMI_TARGET_M3:
            faulted = (M3_GetAppState() == (uint16_t)kSM_AppFault) ? 1U : 0U;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
        case DENGFOC_HMI_TARGET_M4:
            faulted = (M4_GetAppState() == (uint16_t)kSM_AppFault) ? 1U : 0U;
            break;
#endif
        default:
            faulted = 0U;
            break;
    }

    return faulted;
}

static void HMI_ApplyMotor(uint16_t target, uint16_t runRequest, float speedRpm)
{
    /* A faulted motor is never switched on from here.
     *
     * Without this guard a button press during a fault still reaches
     * Mx_SetAppSwitch(TRUE) followed by Mx_SetSpeed(), and the speed
    * command written after fault entry can outlive the fault: the fault
    * fast loop clears the switch but not the command, and
     * Mx_ClearFOCVariables does not clear it either. Mx_StateStopFast then
     * sees a non-zero command once the fault clears and starts the drive
     * on its own. Refusing the start request here keeps the recovery in the
     * user's hands. Stop requests are deliberately still accepted. */
    if ((runRequest != 0U) && (HMI_MotorIsFaulted(target) != 0U))
    {
        return;
    }

    switch (target)
    {
#if DENGFOC_MOTOR_MODE_HAS_M1
        case DENGFOC_HMI_TARGET_M1:
            if (runRequest != 0U)
            {
                g_sM1Drive.eControl = kControlMode_SpeedFOC;
                M1_SetAppSwitch(TRUE);
                M1_SetSpeed(speedRpm);
            }
            else
            {
                M1_SetSpeed(0.0F);
                M1_SetAppSwitch(FALSE);
            }
            HMI_SnapshotMotor(target);
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
        case DENGFOC_HMI_TARGET_M2:
            if (runRequest != 0U)
            {
                g_sM2Drive.eControl = kControlMode_SpeedFOC;
                M2_SetAppSwitch(TRUE);
                M2_SetSpeed(speedRpm);
            }
            else
            {
                M2_SetSpeed(0.0F);
                M2_SetAppSwitch(FALSE);
            }
            HMI_SnapshotMotor(target);
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
        case DENGFOC_HMI_TARGET_M3:
            if (runRequest != 0U)
            {
                g_sM3Drive.eControl = kControlMode_SpeedFOC;
                M3_SetAppSwitch(TRUE);
                M3_SetSpeed(speedRpm);
            }
            else
            {
                M3_SetSpeed(0.0F);
                M3_SetAppSwitch(FALSE);
            }
            HMI_SnapshotMotor(target);
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
        case DENGFOC_HMI_TARGET_M4:
            if (runRequest != 0U)
            {
                g_sM4Drive.eControl = kControlMode_SpeedFOC;
                M4_SetAppSwitch(TRUE);
                M4_SetSpeed(speedRpm);
            }
            else
            {
                M4_SetSpeed(0.0F);
                M4_SetAppSwitch(FALSE);
            }
            HMI_SnapshotMotor(target);
            break;
#endif
        default:
            break;
    }
}

static void HMI_ApplySelectedMotors(uint16_t runRequest, float speedRpm)
{
    uint16_t target;
    uint16_t lastTarget = HMI_GetLastMotorTarget();

    HMI_SetLocalSpeedRpm(speedRpm);
    speedRpm = g_fltHmiSpeedPresetRpm;
    g_u16HmiRunRequest = runRequest;

    if (g_u16HmiSelectedMotor == DENGFOC_HMI_TARGET_ALL)
    {
        for (target = DENGFOC_HMI_TARGET_M1; target <= lastTarget; target++)
        {
            HMI_ApplyMotor(target, runRequest, speedRpm);
        }
    }
    else
    {
        HMI_ApplyMotor(g_u16HmiSelectedMotor, runRequest, speedRpm);
    }
}

static void HMI_ApplyAutoQueueStep(uint16_t stepIndex)
{
    const hmi_auto_queue_step_t *step = &s_hmiAutoQueue[stepIndex];

#if DENGFOC_MOTOR_MODE_HAS_M1
    HMI_ApplyMotor(DENGFOC_HMI_TARGET_M1, (step->m1SpeedRpm != 0.0F) ? 1U : 0U, step->m1SpeedRpm);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
    HMI_ApplyMotor(DENGFOC_HMI_TARGET_M2, (step->m2SpeedRpm != 0.0F) ? 1U : 0U, step->m2SpeedRpm);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
    HMI_ApplyMotor(DENGFOC_HMI_TARGET_M3, (step->m3SpeedRpm != 0.0F) ? 1U : 0U, step->m3SpeedRpm);
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
    HMI_ApplyMotor(DENGFOC_HMI_TARGET_M4, (step->m4SpeedRpm != 0.0F) ? 1U : 0U, step->m4SpeedRpm);
#endif
    HMI_SetLocalSpeedRpm(step->m1SpeedRpm);
}

static void HMI_StartAutoQueue(void)
{
    g_u16HmiMode = DENGFOC_HMI_MODE_AUTO_QUEUE;
    g_u16HmiControlOwner = DENGFOC_HMI_OWNER_BUTTON;
    g_u16HmiSelectedMotor = DENGFOC_HMI_TARGET_ALL;
    g_u16HmiRunRequest = 1U;
    g_u16HmiAutoQueueEnabled = 1U;
    g_u16HmiAutoQueueStep = 0U;
    s_autoQueueTickMs = 0U;
    HMI_ApplyAutoQueueStep(0U);
}

static void HMI_StopAutoQueue(uint16_t stopMotors)
{
    g_u16HmiAutoQueueEnabled = 0U;
    s_autoQueueTickMs = 0U;

    if (stopMotors != 0U)
    {
        g_u16HmiSelectedMotor = DENGFOC_HMI_TARGET_ALL;
        HMI_ApplySelectedMotors(0U, 0.0F);
    }
}

static void HMI_RunAutoQueueTick(void)
{
    uint16_t durationMs;

    if (g_u16HmiAutoQueueEnabled == 0U)
    {
        return;
    }

    durationMs = s_hmiAutoQueue[g_u16HmiAutoQueueStep].durationMs;
    if (s_autoQueueTickMs < durationMs)
    {
        s_autoQueueTickMs++;
        return;
    }

    s_autoQueueTickMs = 0U;
    g_u16HmiAutoQueueStep++;
    if (g_u16HmiAutoQueueStep >= HMI_AUTO_QUEUE_STEP_COUNT)
    {
        g_u16HmiAutoQueueStep = 0U;
        g_u32HmiAutoQueueCycles++;
    }

    HMI_ApplyAutoQueueStep(g_u16HmiAutoQueueStep);
}

static void HMI_CheckFreeMasterOverride(void)
{
    uint16_t target;
    uint16_t lastTarget = HMI_GetLastMotorTarget();

    if (g_u16HmiControlOwner != DENGFOC_HMI_OWNER_BUTTON)
    {
        HMI_SnapshotAllMotors();
        return;
    }

    for (target = DENGFOC_HMI_TARGET_M1; target <= lastTarget; target++)
    {
        if (HMI_MotorChangedFromShadow(target) != 0U)
        {
            HMI_StopAutoQueue(0U);
            g_u16HmiControlOwner = DENGFOC_HMI_OWNER_FREEMASTER;
            g_u32HmiFmOverrideCount++;
            HMI_SnapshotAllMotors();
            break;
        }
    }
}

static uint16_t HMI_UpdateButton(hmi_button_state_t *button, uint8_t rawPressed)
{
    uint16_t eventMask = 0U;

    if (rawPressed != button->rawPressed)
    {
        button->rawPressed = rawPressed;
        button->stableTicks = 0U;
    }
    else if (button->stableTicks < HMI_BUTTON_DEBOUNCE_MS)
    {
        button->stableTicks++;
    }
    else if (button->stablePressed != rawPressed)
    {
        button->stablePressed = rawPressed;
        if (rawPressed != 0U)
        {
            button->pressedTicks = 0U;
            button->longEventSent = 0U;
        }
        else
        {
            if (button->longEventSent == 0U)
            {
                eventMask |= 1U;
            }
            button->pressedTicks = 0U;
        }
    }
    else
    {
        /* No state change. */
    }

    if (button->stablePressed != 0U)
    {
        if (button->pressedTicks < 0xFFFFU)
        {
            button->pressedTicks++;
        }

        if ((button->pressedTicks >= HMI_BUTTON_LONG_PRESS_MS) && (button->longEventSent == 0U))
        {
            button->longEventSent = 1U;
            eventMask |= 2U;
        }
    }

    return eventMask;
}

static void HMI_HandleButtonEvents(void)
{
    uint16_t sw2Events;
    uint16_t sw3Events;
    float speedRpm;
    uint8_t sw2Pressed = (GPIO_PinRead(BOARD_SW2_GPIO, BOARD_SW2_GPIO_PIN) == 0U) ? 1U : 0U;
    uint8_t sw3Pressed = (GPIO_PinRead(BOARD_SW3_GPIO, BOARD_SW3_GPIO_PIN) == 0U) ? 1U : 0U;

    sw2Events = HMI_UpdateButton(&s_sw2, sw2Pressed);
    sw3Events = HMI_UpdateButton(&s_sw3, sw3Pressed);

    if ((sw2Events & 3U) != 0U)
    {
        g_u16HmiLastButtonEvent = 1U;
        g_u16HmiSelectedMotor = DENGFOC_HMI_TARGET_ALL;

        if (g_u16HmiAutoQueueEnabled != 0U)
        {
            HMI_StopAutoQueue(1U);
        }
        else if (HMI_AnyMotorIsRunning() != 0U)
        {
            g_u16HmiControlOwner = DENGFOC_HMI_OWNER_BUTTON;
            HMI_ApplySelectedMotors(0U, 0.0F);
        }
        else if (g_u16HmiMode == DENGFOC_HMI_MODE_AUTO_QUEUE)
        {
            HMI_StartAutoQueue();
        }
        else
        {
            g_u16HmiControlOwner = DENGFOC_HMI_OWNER_BUTTON;
            if (g_fltHmiSpeedPresetRpm == 0.0F)
            {
                HMI_SetLocalSpeedRpm(HMI_MANUAL_DEFAULT_SPEED_RPM);
            }
            HMI_ApplySelectedMotors(1U, g_fltHmiSpeedPresetRpm);
        }
    }

    if ((sw3Events & 1U) != 0U)
    {
        g_u16HmiLastButtonEvent = 3U;
        g_u16HmiSelectedMotor = DENGFOC_HMI_TARGET_ALL;

        if ((g_u16HmiAutoQueueEnabled == 0U) && (HMI_AnyMotorIsRunning() == 0U))
        {
            g_u16HmiMode = (g_u16HmiMode == DENGFOC_HMI_MODE_AUTO_QUEUE) ?
                           DENGFOC_HMI_MODE_MANUAL : DENGFOC_HMI_MODE_AUTO_QUEUE;
            if ((g_u16HmiMode == DENGFOC_HMI_MODE_MANUAL) && (g_fltHmiSpeedPresetRpm == 0.0F))
            {
                HMI_SetLocalSpeedRpm(HMI_MANUAL_DEFAULT_SPEED_RPM);
            }
            HMI_SnapshotAllMotors();
        }
        else if ((g_u16HmiAutoQueueEnabled == 0U) && (g_u16HmiMode == DENGFOC_HMI_MODE_MANUAL))
        {
            g_u16HmiControlOwner = DENGFOC_HMI_OWNER_BUTTON;
            speedRpm = HMI_GetNextCyclicSpeedRpm();
            HMI_ApplySelectedMotors(1U, speedRpm);
        }
        else
        {
            /* Ignore SW3 while the automatic queue owns the motors. */
        }
    }
}

static float HMI_GetMotorActualSpeedRpm(uint16_t target)
{
    float speedRpm = 0.0F;

    switch (target)
    {
#if DENGFOC_MOTOR_MODE_HAS_M1
        case DENGFOC_HMI_TARGET_M1:
            speedRpm = g_sM1Drive.sSpeed.fltSpeedFilt * g_fltM1speedAngularScale;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M2
        case DENGFOC_HMI_TARGET_M2:
            speedRpm = g_sM2Drive.sSpeed.fltSpeedFilt * g_fltM2speedAngularScale;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M3
        case DENGFOC_HMI_TARGET_M3:
            speedRpm = g_sM3Drive.sSpeed.fltSpeedFilt * g_fltM3speedAngularScale;
            break;
#endif
#if DENGFOC_MOTOR_MODE_HAS_M4
        case DENGFOC_HMI_TARGET_M4:
            speedRpm = g_sM4Drive.sSpeed.fltSpeedFilt * g_fltM4speedAngularScale;
            break;
#endif
        default:
            break;
    }

    return speedRpm;
}

static float HMI_GetSelectedDisplaySpeedRpm(void)
{
    uint16_t target;
    uint16_t lastTarget = HMI_GetLastMotorTarget();

     /* Report the estimated speed of the first motor that is switched on.
         The panel shows observer feedback, not the command, so a motor that
       trips reads back as zero: the state machine clears both the app
       switch and the filtered speed on the fault path. */
    for (target = DENGFOC_HMI_TARGET_M1; target <= lastTarget; target++)
    {
        if (HMI_MotorIsRunning(target) != 0U)
        {
            return HMI_GetMotorActualSpeedRpm(target);
        }
    }

    /* Nothing is running, so there is no speed to report. */
    return 0.0F;
}

static void HMI_InitSlcd(void)
{
    BOARD_InitSLCD();
    g_u16HmiSlcdInitialized = 1U;
    SLCD_DisplayMode(g_u16HmiMode);
}

static void HMI_UpdateSlcdStatus(void)
{
    float displaySpeedRpm;

    if (g_u16HmiSlcdInitialized == 0U)
    {
        return;
    }

    s_slcdTick++;
    if (s_slcdTick < HMI_SLCD_UPDATE_PERIOD_MS)
    {
        return;
    }
    s_slcdTick = 0U;

    if ((g_u16HmiAutoQueueEnabled == 0U) && (HMI_AnyMotorIsRunning() == 0U))
    {
        SLCD_DisplayMode(g_u16HmiMode);
        return;
    }

    displaySpeedRpm = HMI_GetSelectedDisplaySpeedRpm();
    if (displaySpeedRpm >= 0.0F)
    {
        displaySpeedRpm += 0.5F;
    }
    else
    {
        displaySpeedRpm -= 0.5F;
    }

    SLCD_DisplaySpeed((int16_t)displaySpeedRpm);
}

/*!
 * @brief Holds every faulted motor in the off state.
 *
 * RUN-to-FAULT clears the speed command, but an external write during FAULT
 * can set it again. The fault fast loop clears the app switch, not the speed
 * command, and Mx_StateStopFast accepts a non-zero speed command as a start
 * request. Reapplying the stop command once per millisecond prevents such a
 * command from being retained through fault recovery.
 *
 * HMI_ApplyMotor is used rather than the setters directly because it also
 * refreshes the shadow copy. A silent write would otherwise look like a
 * FreeMASTER edit to HMI_MotorChangedFromShadow and hand control away.
 *
 * The automatic queue is dropped as well, so that recovery never restarts
 * the motors behind the user's back.
 */
static void HMI_EnforceFaultSafeStop(void)
{
    uint16_t target;
    uint16_t lastTarget = HMI_GetLastMotorTarget();
    uint16_t faultSeen = 0U;

    for (target = DENGFOC_HMI_TARGET_M1; target <= lastTarget; target++)
    {
        if (HMI_MotorIsFaulted(target) == 0U)
        {
            continue;
        }

        faultSeen = 1U;
        HMI_ApplyMotor(target, 0U, 0.0F);
    }

    if ((faultSeen != 0U) && (g_u16HmiAutoQueueEnabled != 0U))
    {
        HMI_StopAutoQueue(0U);
    }
}

void DENGFOC_HMI_Init(void)
{
    HMI_SetLocalSpeedRpm(g_fltHmiSpeedPresetRpm);
    HMI_SnapshotAllMotors();
    HMI_InitSlcd();
}

void DENGFOC_HMI_SlowTick1ms(void)
{
    if (g_u16HmiEnabled == 0U)
    {
        HMI_SnapshotAllMotors();
        HMI_UpdateSlcdStatus();
        return;
    }

    HMI_EnforceFaultSafeStop();
    HMI_CheckFreeMasterOverride();
    HMI_HandleButtonEvents();
    HMI_RunAutoQueueTick();
    HMI_UpdateSlcdStatus();

}

void DENGFOC_HMI_UpdatePowerAdcSample(void)
{
#if (DENGFOC_POWER_ADC_ENABLE != 0U)
    /* Consume the POWER_ADC entry that ADC1 CMD5 left in the result FIFO.
     *
    * Call order inside the fast ISR is: the enabled state machines pop their
    * current entries, PWM LDOK is committed, then this hook runs. The
     * voltage entry is therefore the only one still queued.
     *
     * FCOUNT is tested instead of the VALID flag because reading RESFIFO
     * already pops an entry on this device family, so probing with VALID
     * would consume the sample. If nothing is queued the sample is counted
    * as missed, validity is cleared and the function returns without
    * reading RESFIFO, which keeps the current path unaffected.
     *
     * The value published here is used by the control: MCDRV_CurrGet and
     * MCDRV_VoltDcBusGet read g_u16PowerAdcRaw in the next fast-loop period
     * (one-period delay) while g_u16PowerAdcValid is set, and fall back to
     * the fixed 12 V value otherwise. */
    uint32_t u32Count = (ADC1->FCTRL & ADC_FCTRL_FCOUNT_MASK)
                        >> ADC_FCTRL_FCOUNT_SHIFT;

    g_u16PowerAdcLoopCount = (uint16_t)u32Count;

    if (0U == u32Count)
    {
        g_u32PowerAdcMissCount++;
        g_u16PowerAdcValid = 0U;
        return;
    }

    {
        uint32_t u32Word = ADC1->RESFIFO;

        g_u32PowerAdcResfifoWord = u32Word;
        g_u16PowerAdcValid =
            (0U != (u32Word & ADC_RESFIFO_VALID_MASK)) ? 1U : 0U;
        g_u16PowerAdcCmdSource = (uint16_t)((u32Word & ADC_RESFIFO_CMDSRC_MASK)
                                            >> ADC_RESFIFO_CMDSRC_SHIFT);
        g_u16PowerAdcTriggerSource =
            (uint16_t)((u32Word & ADC_RESFIFO_TSRC_MASK)
                       >> ADC_RESFIFO_TSRC_SHIFT);
        g_u16PowerAdcRaw = (uint16_t)(u32Word & ADC_RESFIFO_D_MASK);
        g_u32PowerAdcSampleCount++;

        /* The raw code is handled the same way the reference drivers do.
         * The reference stores the LPADC result straight into a frac16_t
         * and then calls MLIB_ConvSc_FLTsf() with the voltage scale. The
         * fractional full scale is the one this file already declares as
         * HMI_POWER_ADC_FRAC16_FULL, which matches FRAC16() in
         * mlib_types.h. The scale constant is the bus voltage that would
         * produce a full scale reading through the adapter divider, that
         * is the reference voltage times (100 k + 10 k) / 10 k = 11. */
        g_fltPowerAdcBusVoltage = ((float)g_u16PowerAdcRaw
                                   / HMI_POWER_ADC_FRAC16_FULL)
                                  * g_fltPowerAdcBusVoltageScale;
    }
#else
    /* POWER_ADC sampling is off, see DENGFOC_POWER_ADC_ENABLE in
     * dengfoc_motor_config.h. The call site is kept so the option
     * can be turned on without changing the fast-loop structure. */
#endif
}

