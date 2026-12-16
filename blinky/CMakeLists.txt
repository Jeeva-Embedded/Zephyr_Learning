# SPDX-License-Identifier: Apache-2.0
#
# CMakeLists.txt = build instructions for this application.
# CMake syntax:  command(argument argument ...)
#   '#' starts a comment
#   ${NAME}       reads a CMake variable
#   $ENV{NAME}    reads a Windows environment variable

# Refuse to run with a CMake older than 3.20 (Zephyr needs it)
cmake_minimum_required(VERSION 3.20.0)

# Out-of-tree boards live in <repo>/boards/<vendor>/<board>
# list(APPEND LIST value) adds a value to a list.
# ${CMAKE_CURRENT_LIST_DIR} = folder of this file (blinky), so "/.." is
# Desktop\Zephyr, where the "boards" folder is. This is how Zephyr finds
# gen4_inverter_rev3. It must come BEFORE find_package(Zephyr).
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)

# Load the whole Zephyr build system. HINTS tells CMake to look in the
# folder given by the ZEPHYR_BASE environment variable.
# REQUIRED = stop with an error if Zephyr is not found.
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

# Name of this project
project(blinky)

# Add our C files to the target "app" (created by Zephyr).
# PRIVATE = these files are only part of this app.
# Every new .c file you create must be listed here.
target_sources(app PRIVATE
  src/main.c
  src/analog.c
  src/sixstep.c
  src/app_config.c
  src/as5047d.c
  src/encoder.c
  src/encoder_tim2.c
    src/encoder_calib.c
    src/can_motor.c
  src/monitor.c
  src/motor_pwm.c
  src/shell_cmds.c
)
