# TIM1 PWM with LL drivers inside the Zephyr app

A guide for writing the TIM1 code yourself. It is based on your
`MotorCode_rev8` project (CubeMX + HAL, STM32G431) and on what exists in the
Zephyr v4.5.0 tree installed on this PC. Every LL function, constant and pin
name below was checked against that tree.

---

## 1. What rev8 does today (your starting point)

| Item | rev8 value | Meaning |
|---|---|---|
| SYSCLK | **150 MHz** (16 MHz HSE, PLL M=4, N=75, R=2) | The Zephyr board runs at **170 MHz**, see section 2 |
| TIM1 prescaler | 4 | Timer counts at 150 / 5 = 30 MHz |
| TIM1 period (ARR) | 1499 | 30 MHz / 1500 = **20 kHz** PWM, edge-aligned (count up) |
| Dead time | 90 | 90 × (1 / 150 MHz) = **600 ns** |
| CHx polarity | high | HIN (high-side input of the IRS2003) is active high |
| CHxN polarity | **low** | LIN-bar (low-side input) is active low |
| CHxN idle state | set | LIN high = low side off when outputs are idle |
| Off-state bits OSSR / OSSI | **disabled** | See section 5: disabled channels float |
| Break input | disabled | No hardware over-current cut-off |
| Update interrupt | TIM1_UP_TIM16 | Runs `CalcSector_fromEncoder()` + commutation at 20 kHz |
| Six-step | `sixSector.c` | Switches channels by writing `CCER` and `CCMRx` directly |

`sixSector.c` already talks to the registers directly (`TIM1->CCER`,
`TIM1->CCMR1`). That part ports to Zephyr almost unchanged. Only the HAL calls
(`HAL_TIM_PWM_Start`, `__HAL_TIM_SET_COMPARE`, the `MX_TIM1_Init` structures)
need LL replacements.

---

## 2. First decision: 150 MHz or 170 MHz

**Done: option A.** The board now runs at 150 MHz, and `blinky/src/motor_pwm.c` implements this guide.

Your control code has the 20 kHz period baked in: `duty*100/1499.0`,
`duty > 14`, the PID output scale. Two options:

| Option | What changes | Result |
|---|---|---|
| **A. Run Zephyr at 150 MHz** (simplest port) | In `gen4_inverter_rev3.dts`: `&pll { mul-n = <75>; }` and `&rcc { clock-frequency = <DT_FREQ_M(150)>; }` | PSC 4, ARR 1499, dead time 90 work exactly as in rev8 |
| **B. Stay at 170 MHz** | PSC 0, ARR 8499 → 20 kHz; dead time 102 → 600 ns | 8500 duty steps instead of 1500 (finer), but every `1499` in your code must change |

With option A, Zephyr recalculates the UART baud rate, flash wait states and
the I2C/SPI timing by itself. Nothing else in the app needs to change.

Dead-time formula (CKD = DIV1, values 0..127): `DTG = dead_time_ns × f_timer_MHz / 1000`.

---

## 3. How LL code lives inside Zephyr

1. **Keep `&timers1` disabled in the devicetree** (it is: it is never
   mentioned in the board file). Zephyr then never touches TIM1, so your
   code owns it completely.
2. **Headers:** Zephyr provides family-independent wrappers:
   ```c
   #include <stm32_ll_tim.h>
   #include <stm32_ll_bus.h>
   #include <stm32_ll_gpio.h>
   ```
3. **No Kconfig needed** for the register-level LL functions
   (`LL_TIM_SetPrescaler`, `LL_TIM_OC_SetMode`, ...): they are
   `__STATIC_INLINE` in the header. Only the struct-based `LL_TIM_Init()`,
   `LL_TIM_OC_Init()` and `LL_TIM_BDTR_Init()` live in a `.c` file, which is
   compiled only with `CONFIG_USE_STM32_LL_TIM`. That symbol has no prompt, so
   `prj.conf` cannot set it. Use the inline functions and you avoid this.
4. **Pins:** use LL GPIO. The alternate functions, from
   `stm32g431c(6-8-b)tx-pinctrl.dtsi`, are **not all the same**:
   PA8, PA9, PA10, PB13 and PB14 are **AF6**, but **PB15 (TIM1_CH3N) is AF4**
   (`tim1_ch3n_pb15` = `STM32_PINMUX('B', 15, AF4)`). With AF6, PB15 is
   connected to another peripheral and held low, which turned phase C's low
   MOSFET on at idle. An earlier version of this guide said "AF6 for all six"
   after checking only two pins: check every pin.
   GPIOA/GPIOB clocks are already on because Zephyr's GPIO driver uses those ports.
5. **Interrupt:** TIM1 update is IRQ 25 (`TIM1_UP_TIM16_IRQn` in
   `stm32g431xx.h`; the devicetree names it `"up"`). Connect it with Zephyr's
   macro instead of a CubeMX `TIM1_UP_TIM16_IRQHandler`:
   ```c
   IRQ_CONNECT(TIM1_UP_TIM16_IRQn, 0, tim1_up_isr, NULL, 0);
   irq_enable(TIM1_UP_TIM16_IRQn);
   ```
   Priority 0 = highest Zephyr priority. For the tightest timing later, look at
   `CONFIG_ZERO_LATENCY_IRQS` and the `IRQ_ZERO_LATENCY` flag (the ISR then
   runs even while the kernel has interrupts locked, but it may call **no**
   Zephyr API at all).
6. **Rules inside the ISR:** clear the flag first
   (`LL_TIM_ClearFlag_UPDATE(TIM1)`), keep it short, never call `printk`,
   `k_msleep`, mutexes or anything that can block. Pass data to threads
   through `volatile`/atomic variables or `k_sem_give()`.

---

## 4. Setup order (write this as `motor_pwm_init()`)

The order matters: the outputs must be in a safe state **before** the main
output enable (MOE) is set.

```c
/* 1. Clock on */
LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);

/* 2. Time base: 20 kHz (option A values shown) */
LL_TIM_SetPrescaler(TIM1, 4);
LL_TIM_SetAutoReload(TIM1, 1499);
LL_TIM_SetCounterMode(TIM1, LL_TIM_COUNTERMODE_UP);
LL_TIM_SetClockDivision(TIM1, LL_TIM_CLOCKDIVISION_DIV1);
LL_TIM_EnableARRPreload(TIM1);

/* 3. For CH1, CH2, CH3 (and their N outputs):
 *    - LL_TIM_OC_SetMode(..., LL_TIM_OCMODE_FORCED_INACTIVE)  start "off"
 *    - LL_TIM_OC_ConfigOutput(TIM1, LL_TIM_CHANNEL_CH1,
 *          LL_TIM_OCPOLARITY_HIGH | LL_TIM_OCIDLESTATE_LOW);    HIN
 *    - LL_TIM_OC_ConfigOutput(TIM1, LL_TIM_CHANNEL_CH1N,
 *          LL_TIM_OCPOLARITY_LOW  | LL_TIM_OCIDLESTATE_HIGH);   LIN-bar
 *    - LL_TIM_OC_EnablePreload(...)
 *    - LL_TIM_OC_SetCompareCH1(TIM1, 0);                         duty 0
 */

/* 4. Dead time and safe off-states (see section 5) */
LL_TIM_OC_SetDeadTime(TIM1, 90);
LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE);

/* 5. Load PSC/ARR/CCR now (they are preloaded) */
LL_TIM_GenerateEvent_UPDATE(TIM1);
LL_TIM_ClearFlag_UPDATE(TIM1);

/* 6. Pins to their TIM1 alternate function (AF6, except PB15 = AF4):
 *    LL_GPIO_SetAFPin_8_15(GPIOA, LL_GPIO_PIN_8, LL_GPIO_AF_6);
 *    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_8, LL_GPIO_MODE_ALTERNATE);
 *    ... set the AF *before* switching the mode to alternate.
 */

/* 7. Interrupt, counter, and only then the main output enable */
LL_TIM_EnableIT_UPDATE(TIM1);
LL_TIM_EnableCounter(TIM1);
/* LL_TIM_EnableAllOutputs(TIM1);  <- only when a "pwm on" command asks for it */
```

Replacements for the HAL calls in `sixSector.c`:

| rev8 (HAL) | LL |
|---|---|
| `__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, d)` | `LL_TIM_OC_SetCompareCH1(TIM1, d)` |
| `TIM_CCxChannelCmd(TIM1, TIM_CHANNEL_1, TIM_CCx_DISABLE)` | `LL_TIM_CC_DisableChannel(TIM1, LL_TIM_CHANNEL_CH1)` |
| `HAL_TIM_PWM_Start` / `HAL_TIMEx_PWMN_Start` | `LL_TIM_CC_EnableChannel(...)` + `LL_TIM_EnableAllOutputs(TIM1)` |
| `HAL_TIM_PeriodElapsedCallback` (TIM1 part) | Your `tim1_up_isr()` |
| `setCHx_PwmMode()` etc. (register writes) | Keep as they are, or use `LL_TIM_OC_SetMode(..., LL_TIM_OCMODE_PWM1)` |

---

## 5. Review finding: what the pins do when a channel is "off"

With CHx polarity high and CHxN polarity low, this is what reaches the
IRS2003 inputs:

| State | CCxE | CCxNE | OC mode | HIN | LIN-bar | Half-bridge |
|---|---|---|---|---|---|---|
| PWM (high side switching) | 1 | 1 | PWM1 | PWM | inverted PWM with dead time | Complementary |
| Low side on (`setCHx(OFF)` + forced active) | 0 | 1 | forced active | see below | **low** | Low MOSFET on |
| Phase off (`CHx_Off()`) | 0 | 1 | forced inactive | see below | high | Both off |
| `TurnOffAllChannels()` | 0 | 0 | any | see below | see below | Should be both off |

"See below": a channel output whose enable bit is 0 is driven **only if
OSSR = 1** (while MOE = 1), or OSSI = 1 (while MOE = 0). rev8 has both
**disabled**, so in those rows the timer releases the pin and it floats.
The MOSFETs then stay off only because of pull resistors inside the IRS2003
(or on the PCB).

- **Recommended:** `LL_TIM_SetOffStates(TIM1, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_ENABLE)`.
  Disabled outputs are then actively driven to their inactive level
  (HIN low, LIN-bar high) instead of floating.
- **Check on the IRS2003 datasheet:** which internal pull resistors HIN and
  LIN-bar have. Before your code runs (reset, during flashing, during boot)
  the pins are in their reset state and *only* those pulls keep the MOSFETs off.
- **Also on the datasheet:** whether the IRS2003 has its own cross-conduction
  prevention and internal dead time. If it does, that is a hardware backstop,
  but keep the timer dead time anyway.
- **Break input (future):** rev8 doesn't use it. The pinctrl file offers
  `tim1_bkin_pb12`, and PB12 carries `BUS_VOLTAGE_OUT` on this board. A
  comparator (COMP) feeding the internal break (BKIN) can cut all outputs
  in hardware within nanoseconds. Software (ADC watchdog) takes microseconds.

---

## 6. Conflicts to plan for

| Resource | Zephyr app today | rev8 | What to decide |
|---|---|---|---|
| ADC1 | Zephyr ADC driver: PB1 (IN12), PB0 (IN15) | DMA, TIM4 trigger, watchdog on PB12 (IN11) for over/under-voltage | One owner per ADC. When you port the rev8 ADC code, switch the Zephyr `&adc1` node off and make `monitor.c` read your DMA buffer |
| ADC2 | Zephyr ADC driver: PA7 (IN4), PB2 (IN12) | DMA, TIM15 trigger, watchdog on PA7 for over-current | Same as ADC1 |
| SPI1 / AS5047D | `encoder.c` (with mutex) | `AS5x47P.c` writes the settings for ABI mode | `as5047d.c` can only read; ABI setup needs a write function |
| TIM2 | unused | Encoder mode on PA0/PA1 (A/B), 2048 counts | Port as LL too; pins `tim2_ch1_pa0`, `tim2_ch2_pa1` exist |
| PA2 | unused | EXTI, encoder index | Zephyr GPIO interrupt (`gpio_pin_interrupt_configure_dt`) |

---

## 7. Testing without an oscilloscope

You have a current-limited supply but no scope or logic analyzer. That is
enough for a careful first test, not for verifying dead time.

1. **Register check first (no switching).** Add a shell command
   `tim1 regs` that prints `TIM1->CR1, CCMR1, CCMR2, CCER, BDTR, PSC, ARR, CCR1..3`.
   Compare each bit against the RM0440 reference manual before enabling MOE.
2. **Motor disconnected, supply at the lowest voltage that powers the logic,
   current limit about 100 mA.** If something shoots through, the supply
   limits the damage (the bus capacitors still discharge once).
3. **Slow PWM you can see with a multimeter:** PSC 14999, ARR 9999 at
   150 MHz gives **1 Hz** (each step lasts 0.5 s). Measure HIN and LIN-bar
   of each phase with a multimeter. You should see them alternate, and never
   HIN = 3.3 V while LIN-bar = 0 V on the same phase.
4. **Watch the supply current.** It must not rise when you run `pwm on`.
   If it jumps to the limit, run `pwm off` (or cut the supply) at once.
5. **Only then** 20 kHz, still without a motor.
6. **Before the motor:** a USB logic analyzer (8 channels, about the price
   of a meal) shows all six signals and the dead time. Strongly recommended
   before the first real spin.

Shell commands worth adding: `pwm on`, `pwm off` (`LL_TIM_DisableAllOutputs`),
`pwm duty <n>`, `pwm phase <A|B|C> <high|low|off>` (for step 3), `tim1 regs`.
Make `pwm off` the first thing you write and test.

---

## 8. Send me for review

When you have a first version, tell me the file names. I'll check it against
this guide and RM0440: init order, polarity/idle bits, dead time, ISR rules,
and what the pins do at boot, at `pwm off`, and on a fault.
