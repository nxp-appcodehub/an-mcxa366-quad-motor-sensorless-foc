# Copyright 2026 NXP
#
# SPDX-License-Identifier: BSD-3-Clause
#
# armgcc.cmake - arm-none-eabi-gcc toolchain file for MCXA366 (Cortex-M33F)
#
# Generated for the VS Code for MCUXpresso (CMake) port of
# an-mcxa366-quad-motor-sensorless-foc. It selects a bundled MCUXpresso IDE
# arm-none-eabi toolchain; set ARMGCC_DIR explicitly to pin a tested version.
#
# Override ARMGCC_DIR via -DARMGCC_DIR=... or an environment variable if you
# install the toolchain somewhere else.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Resolve the toolchain root.
# Priority: -DARMGCC_DIR=... cache var, ARMGCC_DIR env var, then auto-detect a
# bundled MCUXpresso IDE install. No machine-specific toolchain version is
# hard-coded, so the project is portable across machines.
if(NOT ARMGCC_DIR)
    if(DEFINED ENV{ARMGCC_DIR} AND NOT "$ENV{ARMGCC_DIR}" STREQUAL "")
        set(ARMGCC_DIR "$ENV{ARMGCC_DIR}")
    else()
        if(CMAKE_HOST_WIN32)
            file(GLOB _mcux_tool_dirs "C:/NXP/MCUXpressoIDE_*/ide/tools")
        else()
            file(GLOB _mcux_tool_dirs
                 "/usr/local/MCUXpressoIDE_*/ide/tools"
                 "$ENV{HOME}/MCUXpressoIDE_*/ide/tools")
        endif()
        if(_mcux_tool_dirs)
            list(SORT _mcux_tool_dirs)
            list(REVERSE _mcux_tool_dirs)
            list(GET _mcux_tool_dirs 0 ARMGCC_DIR)
        endif()
    endif()
endif()

if(NOT ARMGCC_DIR OR NOT EXISTS "${ARMGCC_DIR}/bin")
    message(FATAL_ERROR
        "Could not locate the arm-none-eabi toolchain root (ARMGCC_DIR).\n"
        "Set it explicitly, e.g.\n"
        "  cmake -DARMGCC_DIR=/path/to/MCUXpressoIDE_x.x.x/ide/tools ...\n"
        "or export ARMGCC_DIR in your environment.")
endif()

set(TOOLCHAIN_BIN "${ARMGCC_DIR}/bin")

if(CMAKE_HOST_WIN32)
    set(TOOLCHAIN_EXT ".exe")
else()
    set(TOOLCHAIN_EXT "")
endif()

set(CMAKE_C_COMPILER   "${TOOLCHAIN_BIN}/arm-none-eabi-gcc${TOOLCHAIN_EXT}")
set(CMAKE_CXX_COMPILER "${TOOLCHAIN_BIN}/arm-none-eabi-g++${TOOLCHAIN_EXT}")
set(CMAKE_ASM_COMPILER "${TOOLCHAIN_BIN}/arm-none-eabi-gcc${TOOLCHAIN_EXT}")
set(CMAKE_OBJCOPY      "${TOOLCHAIN_BIN}/arm-none-eabi-objcopy${TOOLCHAIN_EXT}")
set(CMAKE_OBJDUMP      "${TOOLCHAIN_BIN}/arm-none-eabi-objdump${TOOLCHAIN_EXT}")
set(CMAKE_SIZE         "${TOOLCHAIN_BIN}/arm-none-eabi-size${TOOLCHAIN_EXT}")

# Do not try to link a full test executable during compiler detection; the
# target has no default C runtime, so build a static library probe instead.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_C_COMPILER_FORCED   TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

set(CMAKE_FIND_ROOT_PATH "${ARMGCC_DIR}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
