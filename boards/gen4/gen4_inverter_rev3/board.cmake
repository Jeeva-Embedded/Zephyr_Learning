# SPDX-License-Identifier: Apache-2.0

# Runner order = preference order: the first include becomes the default
# runner for `west flash` / `west debug`.
#
# --reset-mode=hw needs NRST (PG10) wired to the probe's reset pin.
# If your SWD cable only has SWDIO/SWCLK/GND, override with:
#   west flash -r stm32cubeprogrammer --reset-mode=sw
board_runner_args(stm32cubeprogrammer "--port=swd" "--reset-mode=hw")
board_runner_args(jlink "--device=STM32G431CB" "--speed=4000")

# 1st: STM32CubeProgrammer (default)
include(${ZEPHYR_BASE}/boards/common/stm32cubeprogrammer.board.cmake)
# 2nd: OpenOCD, uses support/openocd.cfg from this board directory
include(${ZEPHYR_BASE}/boards/common/openocd-stm32.board.cmake)
# 3rd: SEGGER J-Link
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
