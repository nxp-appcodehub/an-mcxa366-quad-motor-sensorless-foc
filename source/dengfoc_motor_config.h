/*
 * Copyright 2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _DENGFOC_MOTOR_CONFIG_H_
#define _DENGFOC_MOTOR_CONFIG_H_

/*******************************************************************************
 * USER EDIT AREA
 *
 * Users normally edit only this block.
 *
 * Motor selection (DENGFOC_TRAINING_MOTOR_MODE):
 *   1U = M1 only.
 *   2U = M1 + M2.
 *   3U = M1 + M2 + M3 + M4, the default four-motor configuration.
 *
 * The configuration intentionally exposes only these three modes.
 * Do not edit DENGFOC_Mx_ENABLE directly; the internal derived configuration
 * below expands this mode into the required continuous M1/M2/M3/M4 enable map.
 * Skipped combinations such as M3-only or M1+M4 need a separate ADC FIFO and
 * FreeMASTER mapping update and are not a user option.
 *
 * Phase order:
 *   0U = direct logical B/C submodule order.
 *   1U = swap logical phase B/C for that motor.
 *
 * The default is the four-motor configuration with direct phase order. To
 * start with a single motor, set DENGFOC_TRAINING_MOTOR_MODE to
 * DENGFOC_TRAINING_MOTOR_MODE_M1_ONLY. If a motor turns in the wrong
 * direction, stop it and set the matching DENGFOC_Mx_REVERSE_PHASE_ORDER
 * to 1U.
 ******************************************************************************/
#define DENGFOC_TRAINING_MOTOR_MODE_M1_ONLY (1U)
#define DENGFOC_TRAINING_MOTOR_MODE_M1_M2   (2U)
#define DENGFOC_TRAINING_MOTOR_MODE_4M      (3U)

#ifndef DENGFOC_TRAINING_MOTOR_MODE
#define DENGFOC_TRAINING_MOTOR_MODE DENGFOC_TRAINING_MOTOR_MODE_4M
#endif

/* DC-bus voltage sampling.
 *
 *   0U = off, the default. The state machines normalize with the fixed bus
 *        voltage in MCDRV_VoltDcBusGet() and no extra LPADC command runs.
 *   1U = on. ADC1 gains one more chained command that converts the adapter
 *        DC-bus divider on P1_11 / ADC1_A9, and
 *        DENGFOC_HMI_UpdatePowerAdcSample() publishes the result through the
 *        g_u16PowerAdcRaw and g_fltPowerAdcBusVoltage FreeMASTER variables.
 *        The measured value replaces the fixed value in the control path
 *        (MCDRV_CurrGet / MCDRV_VoltDcBusGet), is used for the DC-bus ripple
 *        compensation, and arms the under-voltage and over-voltage faults.
 *        The control uses the previous interrupt's published sample. A missed
 *        sample selects the fixed 12 V fallback on the next control update.
 *
 * HARDWARE PREREQUISITE for the 1U setting.
 *
 * P1_11 is a shared pin. On FRDM-MCXA366 it is also CAN0_RXD, wired to pin 4
 * of the CAN transceiver U5. RXD is an output of that transceiver, U5 is
 * powered from VDD_BOARD and P5V0, and its S pin is held low by R76, so U5
 * starts in normal mode and drives the net no matter how the pin mux is
 * configured. Its output impedance is orders of magnitude below the adapter
 * divider, so the divider loses and the pin sits near the supply rail. The
 * ADC then reads close to full scale and the bus voltage looks far too high.
 *
 * Remove U5 from the FRDM board before enabling this option. This removes
 * the conflicting driver, but does not establish measurement accuracy.
 * Verify divider tolerances, ADC settling and calibration on the actual
 * board. Only one bus is sampled and its value is shared by all motors;
 * this does not independently monitor the two V3pro supplies.
 */
#ifndef DENGFOC_POWER_ADC_ENABLE
#define DENGFOC_POWER_ADC_ENABLE (0U)
#endif

/* ADC1 channel used when DENGFOC_POWER_ADC_ENABLE is 1U. ADC1 already uses
 * channels 12, 8, 1 and 21 for the four motor currents, so channel 9, the
 * one brought out on P1_11, is free. */
#ifndef DENGFOC_POWER_ADC_ADC1_CHANNEL
#define DENGFOC_POWER_ADC_ADC1_CHANNEL (9U)
#endif

/* DC-bus full scale in volts when DENGFOC_POWER_ADC_ENABLE is 1U.
 *
 * This is a property of the board, not of the motor. The adapter divides
 * the bus with R73 = 100 k and R74 = 10 k, a ratio of 1 to 11, and the ADC
 * reference is 3.3 V, so a full scale reading corresponds to 3.3 times 11,
 * that is 36.3 V. The state machines program this into
 * g_fltMxDCBvoltageScale in place of the inherited Mx_U_DCB_MAX, which
 * describes the reference hardware and not this adapter.
 *
 * Nominal conversion: Vbus = raw_code / 32768 * 36.3 V, using the
 * left-aligned ADC result. This is a scaling formula, not a calibration.
 *
 * The trip levels in the appconfig headers stay in volts and therefore
 * keep their meaning: 9.0 V under-voltage, 14.5 V over-voltage
 * (Mx_U_DCB_UNDERVOLTAGE / Mx_U_DCB_OVERVOLTAGE). */
#ifndef DENGFOC_POWER_ADC_FULL_SCALE_V
#define DENGFOC_POWER_ADC_FULL_SCALE_V (36.3F)
#endif


/* Software phase over-current protection.
 *
 * The DengFOC V3pro board has no comparator output that could be routed to the
 * FlexPWM fault inputs, so a hardware (cycle-by-cycle) over-current trip is not
 * available without a hardware change. This option adds a software trip that
 * uses the phase currents already sampled for the FOC:
 *
 *   - At the end of every fast-loop interrupt (16 kHz), the largest of |Ia|,
 *     |Ib|, |Ic| of each motor is compared with DENGFOC_SW_OC_LIMIT_A. Only
 *     motors in RUN are checked, and not during the CALIB sub-state, in which
 *     the current offsets are not valid yet.
 *   - DENGFOC_SW_OC_FILTER_COUNT consecutive samples above the limit trip the
 *     protection. The default requires two consecutive over-limit samples,
 *     taken 62.5 us apart at the 16 kHz fast-loop rate.
 *   - On a trip, all FlexPWM0/FlexPWM1 outputs are disabled, MOTOR_EN (P4_7) is
 *     driven low for DENGFOC_SW_OC_HOLD_MS, which switches off the 10 V
 *     gate-driver supply of both V3pro boards, and every enabled motor is sent
 *     to FAULT with FAULT_I_DCBUS_OVER captured. MOTOR_EN is shared by all
 *     four motors, so one trip stops all of them. The motors return to STOP
 *     after the normal 2 s fault release time and are not restarted
 *     automatically.
 *
 * Limit selection. The current-sense full scale is +/-3.3 A (0.01 ohm shunt,
 * INA240A2 gain 50 V/V, 1.65 V reference, see M1_I_MAX). The 1.5 A limit is
 * a demo setting for the specified unloaded motors, not a general motor or
 * power-stage rating. Check normal and transient currents when changing the
 * motor, supply or load, and keep the limit below M1_I_MAX.
 *
 * Currents below the threshold and faults between samples are not detected.
 * This is neither stall detection nor hardware short-circuit protection.
 * Physical shutdown time depends on the threshold-crossing phase relative
 * to sampling, ADC/ISR latency and gate-driver supply turn-off. */
#ifndef DENGFOC_SW_OC_ENABLE
#define DENGFOC_SW_OC_ENABLE (1U)
#endif

#ifndef DENGFOC_SW_OC_LIMIT_A
#define DENGFOC_SW_OC_LIMIT_A (1.5F)
#endif

#ifndef DENGFOC_SW_OC_FILTER_COUNT
#define DENGFOC_SW_OC_FILTER_COUNT (2U)
#endif

#ifndef DENGFOC_SW_OC_HOLD_MS
#define DENGFOC_SW_OC_HOLD_MS (1000U)
#endif

#ifndef DENGFOC_M1_REVERSE_PHASE_ORDER
#define DENGFOC_M1_REVERSE_PHASE_ORDER (0U)
#endif

#ifndef DENGFOC_M2_REVERSE_PHASE_ORDER
#define DENGFOC_M2_REVERSE_PHASE_ORDER (0U)
#endif

#ifndef DENGFOC_M3_REVERSE_PHASE_ORDER
#define DENGFOC_M3_REVERSE_PHASE_ORDER (0U)
#endif

#ifndef DENGFOC_M4_REVERSE_PHASE_ORDER
#define DENGFOC_M4_REVERSE_PHASE_ORDER (0U)
#endif

/*******************************************************************************
 * INTERNAL DERIVED CONFIGURATION
 *
 * Do not edit the definitions below unless you change the firmware topology
 * itself.
 ******************************************************************************/

/*
 * Logical motor-control topology.
 *
 * SINGLE_M1: run only logical M1.
 * SINGLE_M2: run only logical M2.
 * DUAL: run logical M1 and M2 from the same PWM trigger/ADC1 ISR.
 * QUAD: run logical M1/M2/M3/M4 from one shared ADC1 ISR (four independent
 * motors, the default).
 */
#define DENGFOC_MOTOR_MODE_SINGLE_M1 (1U)
#define DENGFOC_MOTOR_MODE_SINGLE_M2 (2U)
#define DENGFOC_MOTOR_MODE_DUAL      (3U)
#define DENGFOC_MOTOR_MODE_QUAD      (4U)
#if defined(DENGFOC_M1_ENABLE) || defined(DENGFOC_M2_ENABLE) || \
    defined(DENGFOC_M3_ENABLE) || defined(DENGFOC_M4_ENABLE)
#error "Edit DENGFOC_TRAINING_MOTOR_MODE instead of DENGFOC_Mx_ENABLE"
#endif

#if (DENGFOC_TRAINING_MOTOR_MODE == DENGFOC_TRAINING_MOTOR_MODE_M1_ONLY)
#define DENGFOC_M1_ENABLE (1U)
#define DENGFOC_M2_ENABLE (0U)
#define DENGFOC_M3_ENABLE (0U)
#define DENGFOC_M4_ENABLE (0U)
#elif (DENGFOC_TRAINING_MOTOR_MODE == DENGFOC_TRAINING_MOTOR_MODE_M1_M2)
#define DENGFOC_M1_ENABLE (1U)
#define DENGFOC_M2_ENABLE (1U)
#define DENGFOC_M3_ENABLE (0U)
#define DENGFOC_M4_ENABLE (0U)
#elif (DENGFOC_TRAINING_MOTOR_MODE == DENGFOC_TRAINING_MOTOR_MODE_4M)
#define DENGFOC_M1_ENABLE (1U)
#define DENGFOC_M2_ENABLE (1U)
#define DENGFOC_M3_ENABLE (1U)
#define DENGFOC_M4_ENABLE (1U)
#else
#error "DENGFOC_TRAINING_MOTOR_MODE must be 1U (M1), 2U (M1+M2), or 3U (M1+M2+M3+M4)"
#endif

#if (((DENGFOC_M1_ENABLE != 0U) && (DENGFOC_M1_ENABLE != 1U)) || \
     ((DENGFOC_M2_ENABLE != 0U) && (DENGFOC_M2_ENABLE != 1U)) || \
     ((DENGFOC_M3_ENABLE != 0U) && (DENGFOC_M3_ENABLE != 1U)) || \
     ((DENGFOC_M4_ENABLE != 0U) && (DENGFOC_M4_ENABLE != 1U)))
#error "DENGFOC_Mx_ENABLE must be 0U or 1U"
#endif

#if (((DENGFOC_M1_REVERSE_PHASE_ORDER != 0U) && (DENGFOC_M1_REVERSE_PHASE_ORDER != 1U)) || \
     ((DENGFOC_M2_REVERSE_PHASE_ORDER != 0U) && (DENGFOC_M2_REVERSE_PHASE_ORDER != 1U)) || \
     ((DENGFOC_M3_REVERSE_PHASE_ORDER != 0U) && (DENGFOC_M3_REVERSE_PHASE_ORDER != 1U)) || \
     ((DENGFOC_M4_REVERSE_PHASE_ORDER != 0U) && (DENGFOC_M4_REVERSE_PHASE_ORDER != 1U)))
#error "DENGFOC_Mx_REVERSE_PHASE_ORDER must be 0U or 1U"
#endif

#if ((DENGFOC_M1_ENABLE == 0U) && (DENGFOC_M2_ENABLE == 0U) && \
     (DENGFOC_M3_ENABLE == 0U) && (DENGFOC_M4_ENABLE == 0U))
#error "At least one motor must be enabled"
#endif

#if ((DENGFOC_M1_ENABLE == 0U) || \
     ((DENGFOC_M2_ENABLE == 0U) && ((DENGFOC_M3_ENABLE != 0U) || (DENGFOC_M4_ENABLE != 0U))) || \
     ((DENGFOC_M3_ENABLE == 0U) && (DENGFOC_M4_ENABLE != 0U)))
#error "Enable motors in order: M1, then M2, then M3, then M4"
#endif

#ifndef DENGFOC_MOTOR_MODE
#if ((DENGFOC_M2_ENABLE == 0U) && (DENGFOC_M3_ENABLE == 0U) && (DENGFOC_M4_ENABLE == 0U))
#define DENGFOC_MOTOR_MODE DENGFOC_MOTOR_MODE_SINGLE_M1
#elif ((DENGFOC_M2_ENABLE != 0U) && (DENGFOC_M3_ENABLE == 0U) && (DENGFOC_M4_ENABLE == 0U))
#define DENGFOC_MOTOR_MODE DENGFOC_MOTOR_MODE_DUAL
#elif ((DENGFOC_M2_ENABLE != 0U) && (DENGFOC_M3_ENABLE != 0U) && (DENGFOC_M4_ENABLE != 0U))
#define DENGFOC_MOTOR_MODE DENGFOC_MOTOR_MODE_QUAD
#else
#error "M1+M2+M3 without M4 needs a separate ADC FIFO scheduling update"
#endif
#endif

/*
 * Physical DengFOC adapter-board motor selection.
 *
 * User-facing hardware names are M1/M2/M3/M4:
 *   hardware M1 = logical M1, FLEXPWM0 A.
 *   hardware M2 = logical M2, FLEXPWM0 B.
 *   hardware M3 = logical M3, FLEXPWM1 A.
 *   hardware M4 = logical M4, FLEXPWM1 B.
 *
 * M1_M2: logical M1/M2 on FLEXPWM0 A/B.
 * M3_M4: logical M1/M2 on FLEXPWM1 A/B (hardware M3/M4 only).
 * 4M_MIRROR: two logical commands mirrored to four physical outputs:
 *   M1 command -> hardware M1 + M3, M2 command -> hardware M2 + M4.
 * 4M_INDEPENDENT: four logical state machines mapped one-to-one:
 *   M1 -> hardware M1, M2 -> hardware M2, M3 -> hardware M3, M4 -> hardware M4.
 *   This is the mapping selected by the four-motor configuration.
 * M1_M2 or 4M_INDEPENDENT is selected automatically from the motor mode; M3_M4 and
 * 4M_MIRROR can only be selected by defining DENGFOC_BOARD_MOTOR_PAIR at build
 * time and are not part of the documented configurations.
 *
 * The DC-bus voltage is fixed at 12 V unless DENGFOC_POWER_ADC_ENABLE is 1U
 * (P1_11 / ADC1_A9, see above).
 */
#define DENGFOC_BOARD_PAIR_M1_M2          (1U)
#define DENGFOC_BOARD_PAIR_M3_M4          (2U)
#define DENGFOC_BOARD_PAIR_4M_MIRROR      (3U)
#define DENGFOC_BOARD_PAIR_4M_INDEPENDENT (4U)

#ifndef DENGFOC_BOARD_MOTOR_PAIR
#if ((DENGFOC_M3_ENABLE != 0U) || (DENGFOC_M4_ENABLE != 0U))
#define DENGFOC_BOARD_MOTOR_PAIR DENGFOC_BOARD_PAIR_4M_INDEPENDENT
#else
#define DENGFOC_BOARD_MOTOR_PAIR DENGFOC_BOARD_PAIR_M1_M2
#endif
#endif

#define DENGFOC_BOARD_PAIR_IS_4M \
    ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_MIRROR) || \
     (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT))

#define DENGFOC_BOARD_PAIR_USES_M1_M2 \
    ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_M1_M2) || DENGFOC_BOARD_PAIR_IS_4M)

#define DENGFOC_BOARD_PAIR_USES_M3_M4 \
    ((DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_M3_M4) || DENGFOC_BOARD_PAIR_IS_4M)

#ifndef DENGFOC_4M_MIRROR_FORCE_SCALAR
#define DENGFOC_4M_MIRROR_FORCE_SCALAR (1U)
#endif

#ifndef DENGFOC_4M_INDEPENDENT_FORCE_SCALAR
#define DENGFOC_4M_INDEPENDENT_FORCE_SCALAR (0U)
#endif

/*
 * Per-motor direction switches used by the PWM and ADC drivers.
 * User-facing M1/M2/M3/M4 map to logical M1/M2/M3/M4. The 0U/1U values select
 * direct or swapped B/C phase mapping and inherit the user-edit direction bits
 * above. When B/C swap is enabled, the current driver also treats the second
 * measured shunt as logical phase C for closed-loop FOC.
 */
#ifndef DENGFOC_4M_M1_REVERSE_PHASE_ORDER
#define DENGFOC_4M_M1_REVERSE_PHASE_ORDER DENGFOC_M1_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_M2_REVERSE_PHASE_ORDER
#define DENGFOC_4M_M2_REVERSE_PHASE_ORDER DENGFOC_M2_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_M3_REVERSE_PHASE_ORDER
#define DENGFOC_4M_M3_REVERSE_PHASE_ORDER DENGFOC_M3_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_M4_REVERSE_PHASE_ORDER
#define DENGFOC_4M_M4_REVERSE_PHASE_ORDER DENGFOC_M4_REVERSE_PHASE_ORDER
#endif

/* Per-output direction bits of the 4M_MIRROR mapping. */
#ifndef DENGFOC_4M_MIRROR_M0_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_M0_REVERSE_PHASE_ORDER DENGFOC_4M_M1_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_MIRROR_M1_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_M1_REVERSE_PHASE_ORDER DENGFOC_4M_M2_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_MIRROR_M2_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_M2_REVERSE_PHASE_ORDER DENGFOC_4M_M3_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_MIRROR_M3_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_M3_REVERSE_PHASE_ORDER DENGFOC_4M_M4_REVERSE_PHASE_ORDER
#endif

/* 4M_MIRROR direction bits by hardware motor name. */
#ifndef DENGFOC_4M_MIRROR_HW_M1_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_HW_M1_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_M0_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_MIRROR_HW_M2_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_HW_M2_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_M1_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_MIRROR_HW_M3_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_HW_M3_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_M2_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_MIRROR_HW_M4_REVERSE_PHASE_ORDER
#define DENGFOC_4M_MIRROR_HW_M4_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_M3_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_INDEPENDENT_M1_REVERSE_PHASE_ORDER
#define DENGFOC_4M_INDEPENDENT_M1_REVERSE_PHASE_ORDER DENGFOC_4M_M1_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_INDEPENDENT_M2_REVERSE_PHASE_ORDER
#define DENGFOC_4M_INDEPENDENT_M2_REVERSE_PHASE_ORDER DENGFOC_4M_M2_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_INDEPENDENT_M3_REVERSE_PHASE_ORDER
#define DENGFOC_4M_INDEPENDENT_M3_REVERSE_PHASE_ORDER DENGFOC_4M_M3_REVERSE_PHASE_ORDER
#endif

#ifndef DENGFOC_4M_INDEPENDENT_M4_REVERSE_PHASE_ORDER
#define DENGFOC_4M_INDEPENDENT_M4_REVERSE_PHASE_ORDER DENGFOC_4M_M4_REVERSE_PHASE_ORDER
#endif

#if (DENGFOC_BOARD_MOTOR_PAIR == DENGFOC_BOARD_PAIR_4M_INDEPENDENT)
#define DENGFOC_4M_ACTIVE_M1_REVERSE_PHASE_ORDER DENGFOC_4M_INDEPENDENT_M1_REVERSE_PHASE_ORDER
#define DENGFOC_4M_ACTIVE_M2_REVERSE_PHASE_ORDER DENGFOC_4M_INDEPENDENT_M2_REVERSE_PHASE_ORDER
#define DENGFOC_4M_ACTIVE_M3_REVERSE_PHASE_ORDER DENGFOC_4M_INDEPENDENT_M3_REVERSE_PHASE_ORDER
#define DENGFOC_4M_ACTIVE_M4_REVERSE_PHASE_ORDER DENGFOC_4M_INDEPENDENT_M4_REVERSE_PHASE_ORDER
#else
#define DENGFOC_4M_ACTIVE_M1_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_HW_M1_REVERSE_PHASE_ORDER
#define DENGFOC_4M_ACTIVE_M2_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_HW_M2_REVERSE_PHASE_ORDER
#define DENGFOC_4M_ACTIVE_M3_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_HW_M3_REVERSE_PHASE_ORDER
#define DENGFOC_4M_ACTIVE_M4_REVERSE_PHASE_ORDER DENGFOC_4M_MIRROR_HW_M4_REVERSE_PHASE_ORDER
#endif

#if (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_SINGLE_M1)
#define DENGFOC_MOTOR_MODE_HAS_M1 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M2 (0U)
#define DENGFOC_MOTOR_MODE_HAS_M3 (0U)
#define DENGFOC_MOTOR_MODE_HAS_M4 (0U)
#elif (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_SINGLE_M2)
#define DENGFOC_MOTOR_MODE_HAS_M1 (0U)
#define DENGFOC_MOTOR_MODE_HAS_M2 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M3 (0U)
#define DENGFOC_MOTOR_MODE_HAS_M4 (0U)
#elif (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_DUAL)
#define DENGFOC_MOTOR_MODE_HAS_M1 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M2 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M3 (0U)
#define DENGFOC_MOTOR_MODE_HAS_M4 (0U)
#elif (DENGFOC_MOTOR_MODE == DENGFOC_MOTOR_MODE_QUAD)
#define DENGFOC_MOTOR_MODE_HAS_M1 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M2 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M3 (1U)
#define DENGFOC_MOTOR_MODE_HAS_M4 (1U)
#else
#error "Unsupported DENGFOC_MOTOR_MODE"
#endif

#if ((DENGFOC_MOTOR_MODE_HAS_M1 != DENGFOC_M1_ENABLE) || \
     (DENGFOC_MOTOR_MODE_HAS_M2 != DENGFOC_M2_ENABLE) || \
     (DENGFOC_MOTOR_MODE_HAS_M3 != DENGFOC_M3_ENABLE) || \
     (DENGFOC_MOTOR_MODE_HAS_M4 != DENGFOC_M4_ENABLE))
#error "DENGFOC_MOTOR_MODE must match DENGFOC_TRAINING_MOTOR_MODE derived enables"
#endif

#if ((DENGFOC_BOARD_MOTOR_PAIR != DENGFOC_BOARD_PAIR_M1_M2) && \
     (DENGFOC_BOARD_MOTOR_PAIR != DENGFOC_BOARD_PAIR_M3_M4) && \
     (DENGFOC_BOARD_MOTOR_PAIR != DENGFOC_BOARD_PAIR_4M_MIRROR) && \
     (DENGFOC_BOARD_MOTOR_PAIR != DENGFOC_BOARD_PAIR_4M_INDEPENDENT))
#error "Unsupported DENGFOC_BOARD_MOTOR_PAIR"
#endif

/* Fast-loop service order: M1, M2, M3, M4.
 *
 * This order is not arbitrary and the two places that depend on it must agree.
 * ADC0->RESFIFO and ADC1->RESFIFO are pop-on-read, and the LPADC command chain
 * in mc_periph_init.c converts the four motors in a fixed sequence, so the Nth
 * entry popped belongs to the Nth converted motor. MCDRV_CurrGet() pops one
 * entry per motor in the order the fast ISR calls the state machines. If the
 * call order in main.c and the command chain in mc_periph_init.c ever
 * disagree, every motor is handed another motor's phase currents.
 */

#endif /* _DENGFOC_MOTOR_CONFIG_H_ */
