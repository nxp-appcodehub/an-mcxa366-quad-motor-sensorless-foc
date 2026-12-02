# ==========================================================================
# CMakeLists.txt - VS Code for MCUXpresso (CMake) build for
#                  an-mcxa366-quad-motor-sensorless-foc
#
# Four-motor sensorless PMSM field-oriented control demo running on the
# FRDM-MCXA366 board with the DengFOC hardware kit.
#
# Target : NXP MCXA366VLQ (Cortex-M33F, single-precision hard FPU + DSP)
# Library: Redlib (nohost, integer printf)
# RTCESL : CM33F_RTCESL_4.8.1_MCUX prebuilt archives + mcaa_lib
#
# The compile and link options follow the MCUXpresso IDE managed-make build
# of this project.
# ==========================================================================
cmake_minimum_required(VERSION 3.22.0)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

project(an-mcxa366-quad-motor-sensorless-foc LANGUAGES C ASM)

set(MCUX_SDK_PROJECT_NAME an-mcxa366-quad-motor-sensorless-foc)

# --------------------------------------------------------------------------
# Build type default
# --------------------------------------------------------------------------
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE debug)
endif()

# --------------------------------------------------------------------------
# CPU / FPU architecture flags (shared by compiler, assembler, linker)
# --------------------------------------------------------------------------
set(CPU_FLAGS "-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb")

# --------------------------------------------------------------------------
# Code placement selector
#
# Two code placement configurations are provided, the same as in the
# reference application notes AN14717 and AN14805:
#
#   CODE_IN_SRAM=OFF (default)  "flash"
#     Everything executes from flash. linker/MCXA366_flash.ld, whose .text is
#     a plain *(.text*) glob, identical to AN14717 Debug/Release and AN14805
#     Debug/Release.
#
#   CODE_IN_SRAM=ON             "RAM"
#     Based on the AN14805 triple-motor Debug_SRAMX configuration:
#       - the CODE_IN_SRAM and CODE_IN_SRAMX macros select the code sections
#         of the motor-control functions
#         (rtcesl/CM33F_RTCESL_4.8.1_MCUX/MLIB/Include/RTCESL_cfg.h)
#       - linker/MCXA366_flash_sram.ld collects *(.ramfunc*) into .data > SRAM
#         at 0x20000000, and the per-period fast path plus the five RTCESL
#         math archives into .data_RAM3 > SRAMX0, the 8 KB zero-wait-state
#         CODE-bus RAM
#
# AN14717 uses a different RAM form (RAM_FUNC=1 -> .ramfunc.$SRAMX0, whole hot
# path inside the 8 KB SRAMX0) because it only has two motors. With four motors
# the hot path does not fit there, which is the same situation AN14805 is in, so
# the AN14805 form is the one ported here.
#
# --gc-sections, --sort-section=alignment and --cref are passed in both
# configurations, as in the reference projects.
# --------------------------------------------------------------------------
option(CODE_IN_SRAM "Run the motor-control hot path from SRAM/SRAMX0" OFF)

# --------------------------------------------------------------------------
# MAU selector
#
# The RTCESL 4.8.1 predicate is
#     #if (defined (RTCESL_MAU_ON) & RTCESL_MAU_ON==1)
# i.e. the macro must be defined and have the value 1. The MAU is therefore
# selected by the value passed here (RTCESL_MAU_ON=0 or 1), as in AN14717.
# The default is OFF, as in AN14717 and AN14805.
# --------------------------------------------------------------------------
option(RTCESL_MAU "Use the MAU hardware math accelerator" OFF)




# --------------------------------------------------------------------------
# Preprocessor definitions
# --------------------------------------------------------------------------
set(APP_DEFINES

    __REDLIB__
    SLCD_PANEL_OD_6010_H
    CPU_MCXA366VLQ
    CPU_MCXA366VLQ_cm33
    MCUXPRESSO_SDK
    MC_EXAMPLE
    RTCESL_PQ_OFF=1
    SDK_DEBUGCONSOLE=1

    MCUX_META_BUILD
    MCXA366_SERIES
    PMSM_SNSLESS
    PMSM_SNSLESS_ENC
    MID_EN
    CR_INTEGER_PRINTF
    PRINTF_FLOAT_ENABLE=0
    __MCUXPRESSO
    __USE_CMSIS
    DEBUG
)

# Hot-path placement defines, see the CODE_IN_SRAM comment above.
# CODE_IN_SRAM sends the RAM_FUNC_LIB functions to .ramfunc, which the linker
# script maps into SRAM on the system bus. CODE_IN_SRAMX additionally sends the
# per-period fast path to .ramfunc.$SRAMX0, the 8 KB zero-wait-state block on
# the CODE bus. Both are defined from the one CMake option.
if(CODE_IN_SRAM)
    list(APPEND APP_DEFINES CODE_IN_SRAM)
    list(APPEND APP_DEFINES CODE_IN_SRAMX)
endif()

# MAU selector, see the RTCESL_MAU comment above. The stock RTCESL predicate
# tests "defined(RTCESL_MAU_ON) & RTCESL_MAU_ON==1", so the state is carried by
# the value. RTCESL_MAU_ON=0 is what AN14717 passes for MAU off; the
# RTCESL_MAU_OFF macro is not used, because defining both names at once makes
# RTCESL_cfg.h emit its "Wrong configuration" warning.
if(RTCESL_MAU)
    list(APPEND APP_DEFINES RTCESL_MAU_ON=1)
else()
    list(APPEND APP_DEFINES RTCESL_MAU_ON=0)
endif()





# --------------------------------------------------------------------------
# Include directories
# --------------------------------------------------------------------------
set(APP_INCLUDES
    ${CMAKE_CURRENT_SOURCE_DIR}/source
    ${CMAKE_CURRENT_SOURCE_DIR}/slcd
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/CMSIS
    ${CMAKE_CURRENT_SOURCE_DIR}/CMSIS/m-profile
    ${CMAKE_CURRENT_SOURCE_DIR}/device
    ${CMAKE_CURRENT_SOURCE_DIR}/device/periph2
    ${CMAKE_CURRENT_SOURCE_DIR}/utilities
    ${CMAKE_CURRENT_SOURCE_DIR}/component/lists
    ${CMAKE_CURRENT_SOURCE_DIR}/utilities/str
    ${CMAKE_CURRENT_SOURCE_DIR}/utilities/debug_console_lite
    ${CMAKE_CURRENT_SOURCE_DIR}/component/uart
    ${CMAKE_CURRENT_SOURCE_DIR}/freemaster/src/common
    ${CMAKE_CURRENT_SOURCE_DIR}/freemaster/src/platforms/gen32le
    ${CMAKE_CURRENT_SOURCE_DIR}/freemaster/src/drivers/mcuxsdk/can
    ${CMAKE_CURRENT_SOURCE_DIR}/freemaster/src/drivers/mcuxsdk/serial
    ${CMAKE_CURRENT_SOURCE_DIR}/rtcesl/CM33F_RTCESL_4.8.1_MCUX/AMCLIB/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/rtcesl/CM33F_RTCESL_4.8.1_MCUX/GDFLIB/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/rtcesl/CM33F_RTCESL_4.8.1_MCUX/GFLIB/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/rtcesl/CM33F_RTCESL_4.8.1_MCUX/GMCLIB/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/rtcesl/CM33F_RTCESL_4.8.1_MCUX/MLIB/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/mc_algorithms
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/state_machine
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/mc_state_machine
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/freemaster
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/docs
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/mc_identification
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/mc_algorithms/mcaa_lib/cm33f_mcux/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/mc_drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/board
)

# --------------------------------------------------------------------------
# Application / SDK source files
# --------------------------------------------------------------------------
set(APP_SOURCES
    # utilities
    utilities/str/fsl_str.c
    utilities/debug_console_lite/fsl_debug_console.c
    utilities/fsl_assert.c
    utilities/fsl_memcpy.S
    # startup / device
    startup/startup_MCXA366.c
    device/system_MCXA366.c
    # source
    source/clock_config.c
    source/dengfoc_hmi.c
    source/main.c
    source/mc_periph_init.c
    source/peripherals.c
    source/pin_mux.c
    source/semihost_hardfault.c
    source/slcd_init.c
    # slcd
    slcd/OD-6010.c
    slcd/slcd_engine.c
    # motor_control - state machine
    motor_control/pmsm/pmsm_float/state_machine/state_machine.c
    motor_control/pmsm/pmsm_float/mc_state_machine/m1_sm_snsless_enc.c
    motor_control/pmsm/pmsm_float/mc_state_machine/m2_sm_snsless_enc.c
    motor_control/pmsm/pmsm_float/mc_state_machine/m3_sm_snsless_enc.c
    motor_control/pmsm/pmsm_float/mc_state_machine/m4_sm_snsless_enc.c
    # motor_control - identification
    motor_control/pmsm/pmsm_float/mc_identification/hall_calib.c
    motor_control/pmsm/pmsm_float/mc_identification/ke_measure.c
    motor_control/pmsm/pmsm_float/mc_identification/mech_measure.c
    motor_control/pmsm/pmsm_float/mc_identification/mid_auxiliary.c
    motor_control/pmsm/pmsm_float/mc_identification/mid_mc_api_connector.c
    motor_control/pmsm/pmsm_float/mc_identification/mid_sm_states.c
    motor_control/pmsm/pmsm_float/mc_identification/pp_measure.c
    # motor_control - drivers / algorithms / tsa
    motor_control/pmsm/pmsm_float/mc_drivers/mcdrv_adc_mcxa20.c
    motor_control/pmsm/pmsm_float/mc_drivers/mcdrv_enc_eqd.c
    motor_control/pmsm/pmsm_float/mc_drivers/mcdrv_pwm3ph_epwm.c
    motor_control/pmsm/pmsm_float/mc_algorithms/pmsm_control.c
    motor_control/pmsm/pmsm_float/fm_tsa_pmsm.c
    # freemaster - serial drivers
    freemaster/src/drivers/mcuxsdk/serial/freemaster_serial_lpsci.c
    freemaster/src/drivers/mcuxsdk/serial/freemaster_serial_lpuart.c
    freemaster/src/drivers/mcuxsdk/serial/freemaster_serial_miniusart.c
    freemaster/src/drivers/mcuxsdk/serial/freemaster_serial_uart.c
    freemaster/src/drivers/mcuxsdk/serial/freemaster_serial_usart.c
    freemaster/src/drivers/mcuxsdk/serial/freemaster_serial_usb.c
    # freemaster - network drivers
    freemaster/src/drivers/mcuxsdk/network/freemaster_net_lwip_tcp.c
    freemaster/src/drivers/mcuxsdk/network/freemaster_net_lwip_udp.c
    freemaster/src/drivers/mcuxsdk/network/freemaster_net_segger_rtt.c
    # freemaster - can drivers
    freemaster/src/drivers/mcuxsdk/can/freemaster_flexcan.c
    freemaster/src/drivers/mcuxsdk/can/freemaster_flexcanfd.c
    freemaster/src/drivers/mcuxsdk/can/freemaster_mcan.c
    freemaster/src/drivers/mcuxsdk/can/freemaster_mscan.c
    # freemaster - common
    freemaster/src/common/freemaster_appcmd.c
    freemaster/src/common/freemaster_can.c
    freemaster/src/common/freemaster_net.c
    freemaster/src/common/freemaster_pdbdm.c
    freemaster/src/common/freemaster_pipes.c
    freemaster/src/common/freemaster_protocol.c
    freemaster/src/common/freemaster_rec.c
    freemaster/src/common/freemaster_scope.c
    freemaster/src/common/freemaster_serial.c
    freemaster/src/common/freemaster_sha.c
    freemaster/src/common/freemaster_tsa.c
    freemaster/src/common/freemaster_ures.c
    freemaster/src/common/freemaster_utils.c
    # drivers
    drivers/fsl_clock.c
    drivers/fsl_common.c
    drivers/fsl_common_arm.c
    drivers/fsl_ctimer.c
    drivers/fsl_eqdc.c
    drivers/fsl_gpio.c
    drivers/fsl_inputmux.c
    drivers/fsl_lpadc.c
    drivers/fsl_lpcmp.c
    drivers/fsl_lpuart.c
    drivers/fsl_reset.c
    drivers/fsl_slcd.c
    drivers/fsl_spc.c
    # component
    component/uart/fsl_adapter_lpuart.c
    component/lists/fsl_component_generic_list.c
    # board
    board/board.c
)

# --------------------------------------------------------------------------
# RTCESL / mcaa prebuilt library search paths
# --------------------------------------------------------------------------
set(RTCESL_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/rtcesl/CM33F_RTCESL_4.8.1_MCUX)
set(MCAA_ROOT   ${CMAKE_CURRENT_SOURCE_DIR}/motor_control/pmsm/pmsm_float/mc_algorithms/mcaa_lib/cm33f_mcux)

set(LIB_SEARCH_DIRS
    ${RTCESL_ROOT}/AMCLIB
    ${RTCESL_ROOT}/GFLIB
    ${RTCESL_ROOT}/GDFLIB
    ${RTCESL_ROOT}/GMCLIB
    ${RTCESL_ROOT}/MLIB
    ${MCAA_ROOT}
)

# --------------------------------------------------------------------------
# Executable target
# --------------------------------------------------------------------------
add_executable(${MCUX_SDK_PROJECT_NAME} ${APP_SOURCES})

target_include_directories(${MCUX_SDK_PROJECT_NAME} PRIVATE ${APP_INCLUDES})
target_compile_definitions(${MCUX_SDK_PROJECT_NAME} PRIVATE ${APP_DEFINES})

# Common C compile options
target_compile_options(${MCUX_SDK_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:C>:-std=gnu99>
    -ffunction-sections
    -fdata-sections
    -fno-builtin
    -fno-common
    # Optimisation level, taken from the reference .cproject files:
    #   AN14805 Debug / Release / Debug_SRAMX : gnu.c.optimization.level.most -> -O3
    #   AN14717 Debug                         : gnu.c.optimization.level.most -> -O3
    #   AN14717 Release / Release_sramx       : option carries no value, so it
    #                                           inherits the release superClass
    #                                           default -> -Os
    # This project follows AN14805, hence -O3 for both presets. Debug uses -g3
    # and keeps standard assertions; Release uses -g and CMake's NDEBUG flag.
    # With -O3, stepping jumps and some locals show as optimized out; to
    # step through one file at source level, build only that file with -O0.
    #
    # The flag has to be set here, not left to CMAKE_C_FLAGS_RELEASE. CMake puts
    # CMAKE_C_FLAGS_<CONFIG> before target_compile_options on the command line,
    # so whatever is appended here comes last and wins. Appending a different
    # level here (for example -Os) would silently override the -O3 that
    # CMAKE_C_FLAGS_RELEASE places earlier on the same line.
    $<$<CONFIG:debug>:-O3>
    $<$<CONFIG:debug>:-g3>
    $<$<CONFIG:release>:-O3>
    $<$<CONFIG:release>:-g>

    -imacros "${CMAKE_CURRENT_SOURCE_DIR}/source/mcux_config.h"
)

# The CPU_FLAGS must reach compiler and assembler for every source.
separate_arguments(CPU_FLAGS_LIST NATIVE_COMMAND "${CPU_FLAGS}")
target_compile_options(${MCUX_SDK_PROJECT_NAME} PRIVATE ${CPU_FLAGS_LIST})

# Redlib C library
target_compile_options(${MCUX_SDK_PROJECT_NAME} PRIVATE --specs=redlib.specs)

# redlib.specs injects "-nostdinc", which disables ALL default system include
# paths, including the arm-none-eabi-gcc builtin header directory
# (.../lib/gcc/arm-none-eabi/<ver>/include). That builtin directory is the only
# place arm_acle.h ships, and the newer CMSIS (cmsis_gcc.h) plus RTCESL
# (MLIB_PQ.h) pull it in. Redlib's own include dirs do not provide arm_acle.h,
# so with -nostdinc the compile fails with "arm_acle.h: No such file or
# directory". Re-add just the GCC builtin include directory as a system include
# so those intrinsics headers resolve, without otherwise re-enabling the full
# standard C library headers that redlib intentionally replaces. The directory
# is resolved from the active compiler via -print-file-name=include so this
# stays portable across toolchain install locations.
execute_process(
    COMMAND "${CMAKE_C_COMPILER}" ${CPU_FLAGS_LIST} -print-file-name=include
    OUTPUT_VARIABLE GCC_BUILTIN_INCLUDE_DIR
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
if(GCC_BUILTIN_INCLUDE_DIR AND EXISTS "${GCC_BUILTIN_INCLUDE_DIR}/arm_acle.h")
    target_compile_options(${MCUX_SDK_PROJECT_NAME} PRIVATE
        "-isystem" "${GCC_BUILTIN_INCLUDE_DIR}")
else()
    message(FATAL_ERROR
        "Could not locate the GCC builtin include directory containing "
        "arm_acle.h via -print-file-name=include (got "
        "'${GCC_BUILTIN_INCLUDE_DIR}'). redlib.specs uses -nostdinc, so this "
        "directory must be re-added explicitly for CMSIS/RTCESL intrinsics "
        "headers to resolve.")
endif()


# --------------------------------------------------------------------------
# Linker configuration
#
# linker/MCXA366_flash.ld      : flash configuration, plain *(.text*)
# linker/MCXA366_flash_sram.ld : RAM configuration (CODE_IN_SRAM=ON)
#
# Both configurations use the same linker flags.
# --------------------------------------------------------------------------
# The RAM script also places the code of the five RTCESL archives in SRAMX0.
# The vector table and .after_vectors stay in .text at flash address 0 in both
# configurations.
if(CODE_IN_SRAM)
    set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/linker/MCXA366_flash_sram.ld)
else()
    set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/linker/MCXA366_flash.ld)
endif()

message(STATUS "CODE_IN_SRAM  = ${CODE_IN_SRAM}")
message(STATUS "RTCESL_MAU    = ${RTCESL_MAU}")
message(STATUS "Linker script = ${LINKER_SCRIPT}")



foreach(dir ${LIB_SEARCH_DIRS})
    target_link_options(${MCUX_SDK_PROJECT_NAME} PRIVATE -L${dir})
endforeach()

# The main linker script INCLUDEs MCXA366_flash_memory.ld and
# MCXA366_flash_library.ld. ld resolves INCLUDE via its -L search paths, not
# relative to the script's own directory, so add linker/ as a search path.
target_link_options(${MCUX_SDK_PROJECT_NAME} PRIVATE -L${CMAKE_CURRENT_SOURCE_DIR}/linker)


target_link_options(${MCUX_SDK_PROJECT_NAME} PRIVATE
    ${CPU_FLAGS_LIST}
    --specs=redlib.specs
    -nostdlib
    -Wl,-no-warn-rwx-segments
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    -Wl,--sort-section=alignment

    -Wl,--cref
    -Wl,-Map=${MCUX_SDK_PROJECT_NAME}.map
    -T${LINKER_SCRIPT}
)


# RTCESL archives must be linked as a group (interdependent symbols).
target_link_libraries(${MCUX_SDK_PROJECT_NAME} PRIVATE
    -Wl,--start-group
    -lAMCLIB -lGFLIB -lGDFLIB -lGMCLIB -lMLIB -lmcaa_lib
    -Wl,--end-group
)

set_target_properties(${MCUX_SDK_PROJECT_NAME} PROPERTIES
    OUTPUT_NAME "${MCUX_SDK_PROJECT_NAME}.elf"
    LINK_DEPENDS ${LINKER_SCRIPT}
)

# --------------------------------------------------------------------------
# Post-build: produce .bin and print size
# --------------------------------------------------------------------------
add_custom_command(TARGET ${MCUX_SDK_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary
            ${MCUX_SDK_PROJECT_NAME}.elf ${MCUX_SDK_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} ${MCUX_SDK_PROJECT_NAME}.elf
    COMMENT "Generating ${MCUX_SDK_PROJECT_NAME}.bin and size report"
)
