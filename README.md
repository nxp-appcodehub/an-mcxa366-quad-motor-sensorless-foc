# NXP Application Code Hub
[<img src="https://mcuxpresso.nxp.com/static/icon/nxp-logo-color.svg" width="100"/>](https://www.nxp.com)

## AN15273: Quad-Motor Sensorless FOC on MCX A366

This AN15273 example implements sensorless field-oriented control (FOC) of four 
independent three-phase PMSM/BLDC motors on a single NXP MCX A366 microcontroller. 
It runs on the FRDM-MCXA366 board together with the DengFOC adapter board V1.1, 
two DengFOC V3pro dual-channel power-stage boards, and four DengFOC 2208 motors.

The MCX A366 runs at 240 MHz. FlexPWM0 drives motors M1/M2 and FlexPWM1 drives
motors M3/M4, all at 16 kHz and synchronized to each other. ADC0 and ADC1 are
hardware-triggered from the PWM through INPUTMUX and sample two phase currents
of every motor. The ADC1 interrupt runs the four fast control loops (16 kHz)
one after another, and CTIMER0 generates the 1 kHz slow (speed) loop. Each motor
has its own command, feedback path, state machine and control data, so the four
motors can run at different speeds and in different directions.

The control software is built on the NXP Real Time Control Embedded Software
Library (RTCESL) floating-point libraries. It provides the complete FOC chain:
two in-line shunt current sensing, Clarke/Park transforms, a back-EMF observer with a
tracking observer for sensorless position and speed estimation, current and
speed PI loops, space vector modulation, and a scalar (open-loop) commissioning
mode. Two build options select where the motor-control hot path executes (flash
or SRAM/SRAMX0) and whether the on-chip Math Acceleration Unit (MAU) is used.

Two user interfaces are provided:

- The on-board **segment LCD (SLCD) and push buttons SW2/SW3** run a built-in
  four-motor speed sequence or manual speed steps without a PC.
- **FreeMASTER** provides a control project for the four motors and a Motor
  Control Application Tuning (MCAT) project.

The example showcases:

- Four sensorless FOC motor instances on one MCU, with a 16 kHz fast loop and a
  1 kHz slow loop
- Synchronized FlexPWM0/FlexPWM1 generation and PWM-triggered ADC0/ADC1 current
  sampling
- RTCESL floating-point motor-control libraries with optional MAU acceleration
- Optional SRAM/SRAMX0 execution of the motor-control hot path
- Stand-alone SLCD and push-button user interface
- FreeMASTER control panel, scopes and MCAT tuning
- Build-time selection of M1, M1+M2 or all four motors
- Software phase over-current protection

The system block diagram is shown below.

[<p align="left"><img src="./images/block_diagram.png" alt="Quad-motor sensorless FOC system block diagram" width="800"/></p>](./images/block_diagram.png)

#### Boards: FRDM-MCXA366
#### Categories: Motor Control
#### Peripherals: PWM, ADC, TIMER, UART
#### Toolchains: VS Code

## Table of Contents
1. [Software](#step1)
2. [Hardware](#step2)
3. [Setup](#step3)
4. [Results](#step4)
5. [FAQs](#step5)
6. [Support](#step6)
7. [Release Notes](#step7)

## 1. Software<a name="step1"></a>

The following software is required to build and run this example:

1. [VS Code](https://code.visualstudio.com/)
2. [MCUXpresso for VS Code extension](https://marketplace.visualstudio.com/items?itemName=NXPSemiconductors.mcuxpresso)
3. [MCUX SDK](https://mcuxpresso.nxp.com/select) for FRDM-MCXA366, version 2026.03.00.
  The required SDK sources are included; the standalone CMake build does not
  require a separate SDK download.
4. The Arm GNU toolchain that ships with [MCUXpresso IDE](https://www.nxp.com/mcuxpresso/ide).
   The project links with the NXP Redlib C library (`--specs=redlib.specs`),
   which only the MCUXpresso IDE toolchain provides.
5. [FreeMASTER](https://www.nxp.com/design/software/development-software/freemaster-run-time-debugging-tool:FREEMASTER) 3.2.6 or later

The performance builds use MCUXpresso for VS Code extension 26.9.44 and the
Arm GNU Toolchain 14.2.Rel1 (GCC 14.2.1) supplied with MCUXpresso IDE 25.6.136.

For detailed instructions on setting up the development environment, refer to [Getting Started with MCUXpresso for VS Code](https://www.nxp.com/design/design-center/training/TIP-GETTING-STARTED-WITH-MCUXPRESSO-FOR-VS-CODE).

## 2. Hardware<a name="step2"></a>

The following hardware is required to run this example:

1. [FRDM-MCXA366 development board](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-MCXA366)
2. One [DengFOC](http://dengfoc.com/) adapter board V1.1
3. Two DengFOC V3pro power-stage boards (two motor channels each)
4. Four DengFOC 2208 three-phase BLDC motors
5. Two current-limited 12 V DC power supplies, one per V3pro board
6. One USB Type-C cable (programming, debugging and FreeMASTER communication)
7. Host PC

| FRDM-MCXA366 | DengFOC adapter board V1.1 | DengFOC V3pro |
|:---:|:---:|:---:|
| <img src="./images/frdm_mcxa366.png" alt="FRDM-MCXA366" width="260"> | <img src="./images/dengfoc_adapter_v1_1.png" alt="DengFOC adapter board V1.1" width="200"> | <img src="./images/dengfoc_v3pro.png" alt="DengFOC V3pro" width="230"> |

- **FRDM-MCXA366** - MCX A366 development board with an on-board MCU-Link
  debugger and Arduino UNO R3 compatible headers. The example uses its SLCD,
  push buttons SW2/SW3 and RGB LED.
- **DengFOC adapter board V1.1** - plugs onto the FRDM headers J1-J4 and
  provides the V3pro headers J5/J6 and J7/J8, so one FRDM-MCXA366 drives two
  V3pro boards (four motors). It routes the PWM signals, the current-sense
  signals and the common enable signal `MOTOR_EN`.
- **DengFOC V3pro** - dual-channel power stage. Each channel has a three-phase
  MOSFET inverter, an FD6287 gate driver and two in-line current-sense circuits
  (0.01 ohm shunt + INA240A2, +/-3.3 A full scale). Each phase is driven by one
  PWM signal; the FD6287 generates the complementary gate signals and inserts
  the dead time. `MOTOR_EN` enables the 10 V gate-driver supply.

Motor parameters used by the firmware (`source/m1_pmsm_appconfig.h`, identical
for M2 to M4):

| Characteristic | Symbol | Value | Unit |
|---|:---:|---:|:---:|
| Number of pole pairs | PP | 7 | - |
| Phase resistance | Rs | 7.8 | ohm |
| d-axis inductance | Ld | 2.5 | mH |
| q-axis inductance | Lq | 3.5 | mH |
| Back-EMF constant | Ke | 0.0138 | V.s/rad |
| Rated speed | Nnom | 4000 | rpm |
| Supply voltage | Udc | 12 | V |

### 2.1 System connection

[<p align="left"><img src="./images/demo_connection.png" alt="Quad-motor demo connection" width="560"/></p>](./images/demo_connection.png)

1. Plug the DengFOC adapter board onto the FRDM-MCXA366 headers J1-J4.
2. Plug the two DengFOC V3pro boards onto the adapter board headers J5/J6 and
   J7/J8.
3. Connect the three phase wires of each motor (M1 to M4) to the 3-phase
   connector of the nearest V3pro board.
4. Connect a 12 V supply to the `DC IN` connector of each V3pro board. Do
   **not** switch it on until the firmware is programmed.
5. Connect the USB Type-C cable to the FRDM-MCXA366 connector marked MCU-Link.

### 2.2 Signal mapping

The adapter board routes all board-to-board signals; they are listed here for
reference.

| Motor | PWM outputs, phase A/B/C | ADC0 current sample | ADC1 current sample |
|:---:|---|---|---|
| M1 | PWM0_A0/A1/A2 (`P3_0`, `P3_8`, `P3_10`) | ADC0_A22 (`P1_6`) | ADC1_A12 (`P1_14`) |
| M2 | PWM0_B0/B1/B2 (`P3_1`, `P3_9`, `P3_11`) | ADC0_A7 (`P2_7`) | ADC1_A8 (`P1_10`) |
| M3 | PWM1_A0/A1/A2 (`P3_16`, `P3_14`, `P3_12`) | ADC0_A19 (`P1_3`) | ADC1_A1 (`P2_5`) |
| M4 | PWM1_B0/B1/B2 (`P3_17`, `P3_15`, `P3_13`) | ADC0_A1 (`P2_4`) | ADC1_A21 (`P3_30`) |

| Signal | Pin | Function |
|---|---|---|
| `MOTOR_EN` | `P4_7` | Common enable of the 10 V gate-driver supply of both V3pro boards. Driven high at start-up; driven low only by the over-current protection. |
| LPUART2 TXD / RXD | `P2_2` / `P2_3` | FreeMASTER, through the MCU-Link virtual COM port |
| SW2 / SW3 | `P1_7` / `P0_6` | Push buttons |
| DC-bus voltage (optional) | `P1_11` (ADC1_A9) | See [FAQs](#step5) |

Each FlexPWM submodule runs in independent mode and serves two motors: PWM_A
(VAL2/VAL3) drives M1 or M3, and PWM_B (VAL4/VAL5) drives M2 or M4. The third
phase current is calculated in software (Ia + Ib + Ic = 0). After each PWM
trigger, ADC0 and ADC1 convert the four motors one after another (M1 to M4);
only the two samples of the same motor are simultaneous.

When the PWM outputs of a motor are disabled (STOP, FREEWHEEL, FAULT), the
10 kohm pull-downs on the V3pro hold the FD6287 inputs low, so the low-side
MOSFETs of that motor are on and the rotor is braked rather than coasting.
This is a property of the single-input-per-phase power stage; only `MOTOR_EN`,
which is shared by both V3pro boards, switches all MOSFETs off.

### 2.3 Control timing

| Item | Setting |
|---|---|
| Core / FlexPWM clock | 240 MHz (PLL1) |
| PWM | 16 kHz (62.5 us), center-aligned; FlexPWM1 counters initialized by `PWM0_SM0_OUT_TRIG1` |
| Current sampling | ADC0 + ADC1 at 60 MHz, triggered by `PWM0_SM0_OUT_TRIG1` (end of the PWM period) through INPUTMUX |
| Fast loop | 16 kHz, ADC1 interrupt (priority 0), motors in the order M1, M2, M3, M4 |
| Slow loop | 1 kHz, CTIMER0 interrupt (priority 2): speed loops, push buttons, SLCD |
| FreeMASTER | LPUART2, 115200 bit/s, polled from the main loop |

## 3. Setup<a name="step3"></a>

### 3.1 Import and build

1. Install VS Code, the MCUXpresso for VS Code extension and MCUXpresso IDE
   (for the toolchain with Redlib). The toolchain is detected automatically;
   otherwise set the `ARMGCC_DIR` environment variable to the MCUXpresso IDE
   toolchain directory.
2. In the MCUXpresso for VS Code **Quickstart Panel**, click
   **Application Code Hub**, search for the quad-motor MCX A366 example, and
   import it to a local directory without spaces or special characters.
   On Windows, use a short extraction path such as `C:\MCX\quad`; deep directory
   trees can exceed the Arm GNU tools' dependency-file path limit.
3. When prompted during import, select the Arm GNU toolchain supplied with
   MCUXpresso IDE (with Redlib support). Build the project from the **Projects**
   panel.
4. Program the image with the debug button (CMSIS-DAP, or J-Link if the
   MCU-Link runs J-Link firmware) and reset the board.
5. Switch on the 12 V supplies.

Keep both motor supplies off while programming, resetting or halting the MCU
with a debugger. A halted control loop cannot perform software protection.

> **Note:** The default build task (`.vscode/tasks.json`) and the debug
> configuration named `Debug` (`.vscode/launch.json`) use the `debug` preset.
> Both `debug` and `release` compile with `-O3`; `debug` adds full debug
> information (`-g3`), while `release` uses `-g`. Release also defines `NDEBUG`
> and disables standard assertions, while Debug retains them; their memory
> usage and timing need not match. The four named performance
> configurations below inherit `release` and have matching build/debug
> entries; no task or ELF-path edits are needed to select one.

### 3.2 Configuration options

The four AN performance cases are provided as configure and build presets:

| Preset | `CODE_IN_SRAM` | `RTCESL_MAU` | Hot-path execution location |
|---|---|---|---|
| `FLASH_MAUOFF` | `OFF` | `OFF` | Flash |
| `FLASH_MAUON` | `OFF` | `ON` | Flash |
| `RAM_MAUOFF` | `ON` | `OFF` | SRAM / SRAMX0 |
| `RAM_MAUON` | `ON` | `ON` | SRAM / SRAMX0 |

Each preset fixes both options and uses its own same-named output directory,
so switching cases does not reuse another case's CMake cache or ELF. All four
use the Release `-O3` / Redlib configuration. CMake 3.27 or newer is required
for the supplied preset format.

The verified default four-motor builds use 8096 of 8192 SRAMX0 bytes for
`RAM_MAUOFF` and 7592 bytes for `RAM_MAUON`, leaving 96 and 600 bytes,
respectively. Recheck the linker memory report when changing hot-path code or
the compiler; the remaining space is not a runtime stack margin.

Open the example directory as the VS Code workspace folder. In **Run and
Debug**, select the case name and start debugging. Its pre-launch task runs
the matching configure and build presets, then the debugger programs that
case's ELF. The fixed pre-launch task replaces the extension's automatic
build for these entries. The named tasks invoke CMake with explicit presets;
the default project build uses CMake Tools and configures before building.
Install CMake and Ninja with the MCUXpresso Installer and ensure `cmake` is
available on PATH when launching VS Code. For build-only use, run **Tasks: Run Build Task** and
select `CMake: build <case>`.

Alternatively, run these commands from the example directory, replacing
`RAM_MAUON` with the required case name:

```sh
cmake --preset RAM_MAUON
cmake --build --preset RAM_MAUON
```

There is no need to edit the MAU or RAM options manually for these four cases.
Other application settings remain available below.

| Option | Where | Default | Description |
|---|---|---|---|
| `DENGFOC_TRAINING_MOTOR_MODE` | `source/dengfoc_motor_config.h` | `..._4M` | `..._M1_ONLY` (M1), `..._M1_M2` (M1 + M2) or `..._4M` (all four motors). Other combinations are not supported. |
| `DENGFOC_Mx_REVERSE_PHASE_ORDER` | `source/dengfoc_motor_config.h` | `0U` | `1U` swaps phases B and C of motor x, for a motor that turns the wrong way. |
| `DENGFOC_SW_OC_ENABLE` | `source/dengfoc_motor_config.h` | `1U` | Software over-current protection, see [3.3](#oc). |
| `DENGFOC_SW_OC_LIMIT_A` | `source/dengfoc_motor_config.h` | `1.5F` | Over-current limit in A (full scale 3.3 A). |
| `DENGFOC_POWER_ADC_ENABLE` | `source/dengfoc_motor_config.h` | `0U` | DC-bus voltage measurement, see [FAQs](#step5). |
| `M1_ADC_SAMPLE_TIME` | `source/mc_periph_init.h` | `kLPADC_SampleTimeADCK3` | LPADC sample time of the current conversions. |
| `CODE_IN_SRAM` | Selected CMake preset | `OFF` in default build | `ON` places the motor-control hot path in SRAM and SRAMX0 (`linker/MCXA366_flash_sram.ld`). |
| `RTCESL_MAU` | Selected CMake preset | `OFF` in default build | `ON` makes the RTCESL functions use the MAU (`RTCESL_MAU_ON=1`). |

### 3.3 Protection<a name="oc"></a>

- **Software over-current protection.** At the end of every fast loop, the
  largest absolute phase current of each motor in RUN (except CALIB) is compared with
  `DENGFOC_SW_OC_LIMIT_A` (1.5 A). After two consecutive samples above the
  limit, all PWM outputs are disabled, `MOTOR_EN` is driven low for 1 s
  (gate-driver supply of both V3pro boards off), and all motors go to FAULT.
  The motors return to STOP 2 s after the fault has gone and are not restarted
  automatically. The FreeMASTER variables `g_u32SwOcTripCount`,
  `g_u16SwOcTripMotor` and `g_fltSwOcTripCurrent` show the last trip; they are
  registered for FreeMASTER but not part of the shipped projects, so add them
  to the variable list of a project to watch them. The
  two consecutive over-limit samples are taken 62.5 us apart. Physical shutdown
  time also depends on when the current crosses the limit, ADC/ISR latency and
  gate-driver supply turn-off. This is not hardware short-circuit
  protection; the FlexPWM fault inputs are not used.
- **Other faults.** The over-speed fault is active. The DC-bus under-voltage
  (9 V) and over-voltage (14.5 V) faults are active only with
  `DENGFOC_POWER_ADC_ENABLE = 1U`. Stall and overload detection are not
  enabled.

> **Safety:** Use current-limited 12 V supplies and run the motors without
> mechanical load. To stop, stop the motors first (SW2 or the FreeMASTER run
> switches), then switch off the 12 V supplies. If a motor vibrates, makes
> abnormal noise or cannot be stopped, switch off the 12 V supplies
> immediately.

## 4. Results<a name="step4"></a>

### 4.1 SLCD and push buttons

After reset the SLCD shows `AU` (automatic mode). While the motors run, it shows
the estimated speed of the first motor whose run switch is on (normally M1); a negative speed is
shown with the sign icon.

| Mode and state | SW2 | SW3 |
|---|---|---|
| `AU` (automatic), stopped | Start the automatic sequence | Switch to `HA` mode |
| `AU` (automatic), running | Stop the sequence and the motors | No function |
| `HA` (hand-operated), stopped | Start all motors (default 300 rpm) | Switch to `AU` mode |
| `HA` (hand-operated), running | Stop all motors | Select the next speed step |

- **Automatic sequence:** M1 to M4 start one after another at 300 rpm (1 s
  apart), all four run at 300 rpm and then at 600 rpm (2 s each), stop for
  0.5 s, and the pattern repeats in the reverse direction.
- **Speed steps in `HA` mode:** `0 -> 300 -> 400 -> 500 -> 600 -> 0 -> -300 ->
  -400 -> -500 -> -600 rpm`.

The RGB LED shows the state of M1: green in INIT or RUN, red in STOP, blinking
red in FAULT. A steady blue LED means that the ADC calibration failed at
start-up and the firmware has halted.

### 4.2 FreeMASTER

The FreeMASTER projects are in `motor_control/freemaster`:

- `quad_motor_sensorless_foc.pmpx` - control page with one panel per motor,
  scopes and recorders.
- `quad_motor_sensorless_foc_mcat.pmpx` - Motor Control Application Tuning
  (MCAT): motor parameters, loop bandwidths and observer settings.

Both projects scan all COM ports when connecting (`COM_ALL`, 115200 bit/s), so
no port selection is needed. Click **GO!** to connect. Only one project can be
connected at a time.

FreeMASTER and the push buttons share the control: changing a motor's run
switch, control mode or speed command in FreeMASTER cancels a running automatic
sequence and passes the control to FreeMASTER; pressing a push button takes it
back. When the sequence is canceled, the other motors keep their last command;
stop them with SW2 or their run switches. The items below exist for every motor
with the prefix `M1` to `M4`:

| Purpose | FreeMASTER item | Notes |
|---|---|---|
| Run switch | `Mx Application Switch` | `ON` requests RUN; `OFF` stops a running motor. A non-zero speed command can also start a stopped motor. |
| Control mode | `Mx MCAT Control` | `SCALAR CONTROL` (open loop) or `SPEED_FOC` (closed loop) |
| Open-loop frequency | `Mx Scalar Freq Required` | -20 to -5 Hz, 0 Hz, or 5 to 20 Hz |
| Closed-loop speed | `Mx Speed Required` | -600 to -300 rpm, 0 rpm, or 300 to 600 rpm (limit of the control page) |
| Feedback | `Mx Speed Estimated`, `Mx Phase Current A/B/C`, `Mx Id`, `Mx Iq`, `Mx Position Estimated` | Estimated speed, currents and rotor position |
| Faults | `Mx Application State`, `Mx Fault Pending`, `Mx Fault Captured`, `Mx Fault Clear` | State machine state and fault handling |

Recommended commissioning order for each motor:

Before changing direction or control mode, stop the motor and confirm that the
rotor has physically stopped. Software STOP is not a standstill measurement.

> **Start behavior:** Setting a non-zero speed command is itself a start request,
> even when the run switch was `OFF`. The control page rejects `Apply` for a
> stopped motor; use `Start` to apply the target and run. Direct FreeMASTER
> variable writes still follow the firmware's start behavior. Keep the motor
> clear before writing a speed command; `OFF` is not an interlock.

1. Check that FreeMASTER is connected, no fault is present and the run switch
   is `OFF`.
2. **Open loop:** select `SCALAR CONTROL`, set `Mx Scalar Freq Required` to
   5 Hz, 10 Hz and then 20 Hz (negative for reverse), and set the run switch
  `ON`. The motor must turn smoothly. Verify the direction against the motor
  wiring and the configured phase order.
3. **Current check:** while the motor turns, the phase currents must be periodic
  and consistent with the rotation. `Id` is regulated near zero in `SPEED_FOC`,
  not in open-loop scalar control; `Iq` is the torque-producing component.
4. **Closed loop:** set the run switch `OFF`, select `SPEED_FOC`, set
   `Mx Speed Required` (300 rpm to 600 rpm) and set the run switch `ON`.

### 4.3 Expected behavior

- In `SCALAR CONTROL`, each motor turns smoothly at 5, 10 and 20 Hz in both
  directions.
- In `SPEED_FOC`, the estimated speed of every motor follows its own target
  from 300 rpm to 600 rpm in both directions, without large oscillation and
  without faults. The four motors can run at different speeds and directions
  at the same time.

The 300 to 600 rpm range is a limit of the demo user interfaces, chosen for
unloaded bench motors. The firmware switches from open-loop start-up to the
sensorless observer at 200 rpm and is parameterized for a rated speed of
4000 rpm.

### 4.4 Control-loop CPU loading and memory usage<a name="cpu-loading"></a>

The measurements use four unloaded motors commanded to +600 rpm in sensorless
speed FOC, with a 240 MHz CPU, a 16 kHz fast loop and a 1 kHz slow loop.
All configurations use Release optimization (`-O3`, Redlib, `RTCESL_PQ_OFF=1`),
software over-current protection enabled and optional bus ADC disabled.

Loading is calculated from the `g_sCpuLoad` cumulative counters over five approximately
two-second intervals after RUN/SPIN is reached. Fast-loop and slow-loop cycles
use the same measured elapsed-cycle denominator. Fast-loop preemption is
subtracted from slow-loop elapsed time, and Total loading is Fast plus Slow.

| Configuration | Flash | SRAM / SRAMX0 | Fast-loop loading | Slow-loop loading | Total loading |
|---|---:|---:|---:|---:|---:|
| `FLASH_MAUOFF`<br>(code in Flash, MAU off) | 108.8 KB | 21.1 KB / 0 KB | 66.58% | 1.36% | 67.94% |
| `FLASH_MAUON`<br>(code in Flash, MAU on) | 108.2 KB | 21.1 KB / 0 KB | 54.01% | 1.35% | 55.36% |
| `RAM_MAUOFF`<br>(hot path in SRAM/SRAMX0, MAU off) | 109.3 KB | 30.1 KB / 7.9 KB | 43.64% | 0.94% | 44.58% |
| `RAM_MAUON`<br>(hot path in SRAM/SRAMX0, MAU on) | 108.7 KB | 30.0 KB / 7.4 KB | 38.52% | 0.94% | 39.46% |

LPCAC instruction caching and Flash speculation are enabled. Memory figures
are linker-region usage (1 KB = 1024 bytes); SRAM includes the 4 KB heap and
4 KB stack reservations. SRAMX1 is reserved for LPCAC.

## 5. FAQs<a name="step5"></a>

### The build fails at link time

The project needs the Redlib C library of the MCUXpresso IDE toolchain. Install
MCUXpresso IDE, or set `ARMGCC_DIR` to its toolchain directory.

### FreeMASTER cannot connect

Close any other program using the MCU-Link virtual COM port, run FreeMASTER as 
an administrator, ensure that only one FreeMASTER project is connected, reconnect 
the USB cable, and click **GO!** again.

### How can I measure control-loop CPU loading?

The released firmware already exposes `g_sCpuLoad` through FreeMASTER TSA;
no code changes are needed. Use the normal FreeMASTER serial connection
(115200 baud) to read its complete 24-byte frame, for example with FreeMASTER
Lite `GetSymbolInfo` and `ReadMemory`. The field layout is in
[source/main.c](source/main.c). Accept a snapshot only when
`ui32SlowCountBegin` and `ui32SlowCountEnd` match.

Take two snapshots about 2 seconds apart during steady running. Below,
`delta` means the unsigned 32-bit difference (after minus before, modulo 2^32):

```text
Fast (%)  = 100.0 * delta(ui32FastCycles) / delta(ui32ElapsedCycles)
Slow (%)  = 100.0 * delta(ui32SlowCycles) / delta(ui32ElapsedCycles)
Total (%) = Fast + Slow
```

Slow cycles already exclude fast-loop preemption. For the reference test
conditions, see [Section 4.4](#cpu-loading).

### All motors stopped and the LED blinks red

A fault is active. Read `Mx Fault Captured` in FreeMASTER; bit 0
(`FAULT_I_DCBUS_OVER`) is set by the over-current protection, bit 4 by the
over-speed fault. The motors return to STOP 2 s after the fault has gone and
must be restarted with SW2 or the FreeMASTER run switch. `Mx Fault Clear`
clears the captured flags.

### A motor turns in the wrong direction

Stop the motor, set the matching `DENGFOC_Mx_REVERSE_PHASE_ORDER` to `1U` in
`source/dengfoc_motor_config.h` and rebuild.

### How do I measure the DC-bus voltage?

With power off, remove the FRDM-MCXA366 CAN transceiver U5, which shares
`P1_11` (ADC1_A9) with the adapter's voltage divider. Set
`DENGFOC_POWER_ADC_ENABLE` to `1U` in `source/dengfoc_motor_config.h` and rebuild.
This enables bus-voltage sampling and under-/over-voltage faults.

The single measurement is shared by all enabled motors; it does not monitor
the two V3pro supplies independently. Check which supply feeds the divider
and verify measurement accuracy and settling before relying on voltage protection.
Check `g_u16PowerAdcValid`: a missing sample uses the fixed 12 V fallback,
so a displayed 12 V alone does not confirm a valid measurement or supply power.

### FreeMASTER MCAT reports unknown symbols

Some MCAT PWM diagnostic watches are unavailable or do not provide independent
per-motor values. Flash parameter storage is not supported; set motor parameters
in `m1_pmsm_appconfig.h` through `m4_pmsm_appconfig.h` and rebuild.
For normal operation, use `quad_motor_sensorless_foc.pmpx` and monitor
`Mx Phase Current`, `Mx Speed Estimated` and motor state variables.

## 6. Support<a name="step6"></a>

#### Project Metadata

<!----- Boards ----->
[![Board badge](https://img.shields.io/badge/Board-FRDM&ndash;MCXA366-blue)]()

<!----- Categories ----->
[![Category badge](https://img.shields.io/badge/Category-MOTOR%20CONTROL-yellowgreen)](https://mcuxpresso.nxp.com/appcodehub?category=motor_control)

<!----- Peripherals ----->
[![Peripheral badge](https://img.shields.io/badge/Peripheral-PWM-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=pwm)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-ADC-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=adc)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-TIMER-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=timer)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-UART-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=uart)

<!----- Toolchains ----->
[![Toolchain badge](https://img.shields.io/badge/Toolchain-VS%20CODE-orange)](https://mcuxpresso.nxp.com/appcodehub?toolchain=vscode)

Questions regarding the content/correctness of this example can be entered as Issues within this GitHub repository.

> **Warning**: For more general technical questions regarding NXP Microcontrollers and the difference in expected functionality, enter your questions on the [NXP Community Forum](https://community.nxp.com/).

[![Follow us on Youtube](https://img.shields.io/badge/Youtube-Follow%20us%20on%20Youtube-red.svg)](https://www.youtube.com/NXP_Semiconductors)
[![Follow us on LinkedIn](https://img.shields.io/badge/LinkedIn-Follow%20us%20on%20LinkedIn-blue.svg)](https://www.linkedin.com/company/nxp-semiconductors)
[![Follow us on Facebook](https://img.shields.io/badge/Facebook-Follow%20us%20on%20Facebook-blue.svg)](https://www.facebook.com/nxpsemi/)
[![Follow us on X](https://img.shields.io/badge/X-Follow%20us%20on%20X-black.svg)](https://x.com/NXP)

## 7. Release Notes<a name="step7"></a>

| Version | Description / Update | Date |
|:-------:|----------------------|-----:|
| 1.0 | Initial release on Application Code Hub | November 30<sup>th</sup> 2026 |
