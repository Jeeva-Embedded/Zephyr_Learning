# Zephyr_Learning

Zephyr RTOS board bring-up for the **Gen4 inverter REV3** motor board
(STM32G431CBT6, LQFP48): a custom out-of-tree board definition and a
`blinky` bring-up application.

| | |
|---|---|
| Zephyr | v4.5.0 |
| Zephyr SDK | 1.0.1 (`arm-zephyr-eabi` gcc 14.3.0) |
| Board name | `gen4_inverter_rev3` (vendor folder `gen4`, hardware model v2) |
| MCU | STM32G431CBT6: Cortex-M4F, run at 150 MHz (170 MHz max), 128 KB flash, 32 KB RAM |
| Probe | STLINK-V3MINIE over SWD |

**New to Zephyr?** Start with
[docs/ZEPHYR_BRINGUP_GUIDE.md](docs/ZEPHYR_BRINGUP_GUIDE.md): what an RTOS
and Zephyr are, installation, devicetree, Kconfig, drivers, creating this
board, the build and linker, and the bring-up procedure, start to end.

---

## Status

| Item | State |
|---|---|
| Clocks: 16 MHz HSE → PLL → 150 MHz (as MotorCode_rev8) | ✅ Verified: console baud rate, 20 kHz PWM and 1 kHz timers all correct at 150 MHz |
| Flashing over SWD (hardware reset via NRST) | ✅ Verified |
| Console on USART3 (PB10/PB11) | ✅ Verified (appears on the ST-LINK virtual COM port) |
| Heartbeat LED (PB9) and LED D1 (PC13) | ✅ Verified, blinking in anti-phase |
| AS5047D encoder on SPI1 | ✅ Verified on the motor: angle valid with the magnet (MAGL=0, AGC about 196–200) |
| Analog monitoring: Vbus, Ibus, thermistors, MCU temp, VDDA | ✅ Running on hardware: all channels read plausible values. ⏳ Vbus/Ibus scaling not yet checked against a meter or load |
| UART shell (all the commands below) | ✅ Verified on hardware |
| TIM1 PWM to the IRS2003 drivers (`pwm` commands) | ✅ Verified on hardware, no motor: idle state "both off" on all six inputs; 20 kHz, 20 % duty on each phase in turn gives HIN high ≈ 17 %, LIN-bar low ≈ 82 %, a small both-off gap and 0 overlaps (`pwm check`). ⏳ Dead time not measured directly (needs a scope or logic analyzer); motor commutation not ported yet |
| Encoder A/B on TIM2 + index on PA2, AS5047D ABI setup (as MotorCode_rev8) | ✅ Verified on hardware with the motor: ABI setup and zero position read back OK, TIM2 within −1…+2 counts of the SPI angle turning forward and −1…+4 turning backward (over ~30 hand turns, no drift), index on every pass through zero in both directions |
| ADC protection (LL, as MotorCode_rev8): watchdogs for under/over-voltage and over-current, software over-temperature and thermistor checks, all switching the gate outputs off | ✅ Verified on hardware at 48 V: over-voltage and under-voltage trip on the correct side of the limit and switch the outputs off; MOSFET over-temperature trips. ⏳ Over-current and thermistor open/short not yet triggered (need real current / an unplugged sensor) |
| Six-step commutation from the encoder + open-loop duty ramp (rev8 `sixSector.c`, `RampDuty.c`) | ✅ Verified on hardware at 48 V, no load: 10 % duty runs a steady 135 rpm in both directions (CW counts up, CCW down; shaft direction confirmed the same as MotorCode_rev8), about 66 commutations/s as expected for 5 pole pairs, about 0.02 A bus current, clean ramp up / hold / ramp down, no faults |
| Closed-loop speed control (rev8 `RampRPM.c`, `PID.c`, `EncSpeed.c`), gains from rev8's EEPROM | ✅ Verified on hardware at 48 V, no load, Kp 0.023 / Ki 0.001 / FF 60 %: 300 rpm reached in both directions and held at exactly 300; a change to 600 rpm while running settled at 598–600; ramp down and stop clean; no tracking-error trips (largest error 51 rpm, limit 100) |
| Encoder calibration (rev8 `EncoderCalibration.c`): `enc calibrate` finds the zero offset, `enc calibrate save` stores it | ✅ Run on board 2: rotor stepped one full turn, result 1124 matches the stored 14192 within 39 counts (about 4° electrical) once one pole pair (3277 counts) is allowed for. Repeat runs gave 1111 and 1116 (within 5 counts). 1116 saved on board 2 (replacing rev8's 14192): the motor holds 300 rpm at 19.8 % duty versus 20.1 % before, so the switching is at least as good |
| CAN FD interface (rev8 `FDCAN.c`, `CAN_Motor.c`): 500 kbit/s, data 1 Mbit/s, rev8 IDs and messages, address = rev8 motor ID | ✅ On board 2: bit timing read back from the chip matches rev8 exactly (PCLK1/10 = 15 MHz, 30 tq / 15 tq, 80 %, SJW 6 / 3); internal loopback of a 12-byte CAN FD frame passes; motor still runs normally. ⏳ Not yet tested on a real bus (needs the motherboard or a USB-CAN adapter) |
| rev8 start-up checks (EEPROM values, encoder setup), fault LED, `cfg set`, `motor pid save`, `reboot` | ✅ Verified on board 2 (see "rev8 features ported in the final audit"). ⏳ The invalid-EEPROM path is not tested yet |
| M24C02 EEPROM on I2C1 (saved settings, `cfg` commands) | ✅ Verified on hardware: save, read-back and load after reset (address 0x50, WC allows writes) |

---

## Hardware (from the schematic)

| Function | Pin(s) | Notes |
|---|---|---|
| HSE crystal | PF0 / PF1 | 16 MHz |
| Heartbeat LED, alias `led0` | PB9 | Active high (PB9 → LED → 1k → GND) |
| LED D1, alias `led1` | PC13 | Active low (3V3 → 1k → LED → PC13) |
| Console USART3 | TX PB10, RX PB11 | 115200 8N1 |
| SWD | PA13 (SWDIO), PA14 (SWCLK) | |
| NRST | PG10 | Wired to the probe |
| BOOT0 | PB8 | 10k pull-down: boots from flash |
| SPI1: AS5047D encoder | SCK PB3, MISO PB4, MOSI PB5, CS PB6 | SPI mode 1, 4.69 MHz (150 MHz / 32, as in MotorCode_rev8), CS is a GPIO |
| I2C1: M24C02 EEPROM | SCL PA15, SDA PB7 | 400 kHz, address 0x50 |
| FDCAN1 | RX PA11, TX PA12 | CAN FD, 500 kbit/s nominal, 1 Mbit/s data, clock PCLK1 / 10 = 15 MHz |
| Gate drivers (3 × IRS2003), TIM1 | HIN: PA8, PA9, PA10 (AF6). LIN-bar: PB13, PB14 (AF6), PB15 (**AF4**) | 20 kHz center-aligned, 600 ns dead time; idle = all MOSFETs off |
| Encoder A/B, TIM2 | PA0 (A), PA1 (B) | 2048 counts per turn; index pulse on PA2 resets the count |
| Test points | PC14, PC15 | No LED fitted |
| DC bus voltage `BUS_VOLTAGE_OUT` | PB12 (ADC1_IN11), as in MotorCode_rev8 | 100k over 10k‖10k: V_bus = V_pin × 21 (full scale ≈ 69 V). Also wired to PB1, which is left unused |
| DC bus current `CS_OUT` | PA7 (ADC2_IN4) | 6 mΩ shunt R51 + INA180A1 (gain 20) + 100k/100nF filter (≈16 Hz): I = V_pin / 0.12 (full scale 27.5 A) |
| MOSFET temperature | PB2 (ADC2_IN12) | RT1 to GND, 10k pull-up R32. RT1 = Murata NCP18XH103F03RB, 10 kΩ NTC, B25/85 = 3434 K |
| Motor temperature (J12) | PB0 (ADC1_IN15) | External sensor to GND, 10k pull-up R69 |

---

## Repository layout

```
Zephyr_Learning/
├── boards/                              BOARD_ROOT: custom boards
│   └── gen4/gen4_inverter_rev3/
│       ├── board.yml                    board name, vendor, SoC
│       ├── Kconfig.gen4_inverter_rev3   selects SOC_STM32G431XX
│       ├── gen4_inverter_rev3.dts       hardware description (pins, clocks, peripherals)
│       ├── gen4_inverter_rev3_defconfig default Kconfig options for the board
│       ├── board.cmake                  flash runners (CubeProgrammer, OpenOCD, J-Link)
│       ├── support/openocd.cfg          OpenOCD settings (ST-LINK, SWD, STM32G4)
│       └── dts/bindings/ams,as5047d.yaml devicetree binding for the encoder
├── docs/ZEPHYR_BRINGUP_GUIDE.md         beginner guide: RTOS, Zephyr, install, board, build, linker
├── docs/TIM1_GUIDE.md                   how to write the TIM1 PWM code with LL drivers
└── blinky/                              bring-up application
    ├── CMakeLists.txt                   build script, adds BOARD_ROOT
    ├── prj.conf                         app Kconfig options (GPIO, UART, SPI, ADC, sensors, shell)
    ├── boards/gen4_inverter_rev3.overlay names the ADC channels the app reads (zephyr,user)
    └── src/
        ├── main.c                       LED blink loop, start-up of the modules below
        ├── app.h                        blink_set_ms() / blink_get_ms() for the shell
        ├── shell_cmds.c                 all UART shell commands (see "Shell commands")
        ├── app_config.c / app_config.h  settings saved in the M24C02 EEPROM (CRC-checked)
        ├── encoder.c / encoder.h        AS5047D start-up check, ABI setup (rev8), angle and diagnostics
        ├── encoder_tim2.c / .h          TIM2 encoder mode on PA0/PA1, index on PA2 (LL drivers)
        ├── as5047d.c / as5047d.h        AS5047D SPI read (2-frame protocol, parity check)
        ├── analog.c / analog.h          ADC1/ADC2 (LL), protection watchdogs and checks, faults
        ├── sixstep.c / sixstep.h        six-step commutation (20 kHz TIM1 interrupt), duty ramp, speed PID
        ├── encoder_calib.c / .h         rev8 encoder zero-offset calibration
        ├── can_motor.c / can_motor.h    CAN FD, rev8 protocol (commands, runtime data, errors)
        ├── monitor.c / monitor.h        formats the analog values + background stream thread
        └── motor_pwm.c / motor_pwm.h    TIM1 3-phase PWM with LL drivers (20 kHz, 600 ns dead time)
```

**Devicetree** (`.dts`) describes *what hardware exists and how it is wired*.
**Kconfig** (`_defconfig`, `prj.conf`) selects *which software is compiled in*.

---

## One-time setup (Windows)

These are already installed on the development PC:

| What | Location |
|---|---|
| Zephyr workspace (source + Python venv with `west`, `cmake`, `ninja`) | `C:\Users\Jeeva\zephyrproject` |
| Zephyr SDK (compiler, OpenOCD) | `C:\Users\Jeeva\zephyr-sdk-1.0.1` |
| STM32CubeProgrammer | `C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer` |

The workspace only fetches the modules this board needs
(`hal_stm32`, `cmsis`, `cmsis_6`), via `west config manifest.project-filter`.

---

## Build, flash and run

### 1. Load the tools (every new PowerShell window)

```powershell
$env:Path = "C:\Users\Jeeva\zephyrproject\.venv\Scripts;$env:Path"; $env:ZEPHYR_BASE = "C:\Users\Jeeva\zephyrproject\zephyr"; $env:ZEPHYR_SDK_INSTALL_DIR = "C:\Users\Jeeva\zephyr-sdk-1.0.1"
```

Check it worked (should print `West version: v1.5.0`):

```powershell
west --version
```

### 2. Go to the repository

```powershell
cd C:\Users\Jeeva\Desktop\Zephyr
```

### 3. Build

Clean ("pristine") build. Use it the first time, and after changing the
`.dts`, `board.yml`, `Kconfig` or `prj.conf`:

```powershell
west build -b gen4_inverter_rev3 blinky -p
```

Quick rebuild after editing only `.c` / `.h` files:

```powershell
west build
```

Expected memory use:

```
FLASH:  104544 B / 128 KB  (79.76%)
RAM:     15424 B /  32 KB  (47.07%)
```

### 4. Flash

Connect the STLINK-V3MINIE (SWDIO, SWCLK, GND, NRST) and power the board.

```powershell
west flash
```

Alternative runners:

```powershell
west flash -r openocd
```

```powershell
west flash -r jlink
```

If NRST is not wired to the probe:

```powershell
west flash -r stm32cubeprogrammer --reset-mode=sw
```

### 5. Open the shell

The ST-LINK virtual COM port (here `COM4`) carries USART3.
Settings: **115200 baud, 8 data bits, no parity, 1 stop bit**.
Use a terminal that sends Enter as CR (PuTTY and Tera Term do by default).

```powershell
python -m serial.tools.miniterm COM4 115200 --filter direct
```

Exit with **Ctrl+]**. Only one program can open a COM port at a time.
`--filter direct` passes the shell's colour codes through to the terminal.
Without it, miniterm prints them as text such as `␛[1;32m`.

---

## Expected behaviour

**LEDs:** the heartbeat LED (PB9) and D1 (PC13) blink in anti-phase,
switching every **500 ms** by default (change it live with `blink <ms>`).
While a fault is latched, PB9 blinks once a second instead and D1 is off.

**Console:** after a reset:

```
*** Booting Zephyr OS build v4.5.0 ***
Gen4 inverter REV3 ready. Type 'help' for commands.
AS5047D: DIAAGC 0x01c5 LF=1 COF=0 MAGH=0 MAGL=0 AGC=197
CFG: empty (nothing saved yet), using defaults
ENC: ABI settings ok (S1 0x0021 S2 0x0004), zero ok, magnet errors on
ENC: TIM2 started at count 838 (SPI angle 6703)
CAN: 500 kbit/s, data 1 Mbit/s (CAN FD), address 2
gen4:~$
```

(Board 2, on the motor. Without a magnet the AS5047D line shows `MAGL=1 AGC=255`.)
Extra lines appear only for problems: `REV8: ...` when the EEPROM settings
are invalid, `PROT: fault at boot: ...` when a protection limit is exceeded.
Nothing more prints by itself: values are read with shell commands.

### Shell commands

Typing tips: **Tab** completes a command, **↑ / ↓** recall earlier ones,
and a command on its own (for example `motor`) lists its sub-commands.

**Basic**

| Command | What it does |
|---|---|
| `help` | List every command |
| `status` | Clock, uptime, blink delay, LED toggle count, streaming state |
| `blink` / `blink 200` | Show / set the LED blink delay in ms (50..60000) |
| `reboot` | Restart the board (rev8 menu 9) |
| `clear` | Clear the terminal screen (built-in) |
| `kernel uptime` / `kernel thread stacks` | Time since boot / stack use of every thread (built-in) |

**Measurements**

| Command | What it does |
|---|---|
| `mon` | Read all measurements once (see the `mon` line below) |
| `mon stream 500` / `mon stream off` | Print them every 500 ms (100..60000) / stop |

**Encoder (AS5047D)**

| Command | What it does |
|---|---|
| `enc` | Angle once, over SPI |
| `enc diag` | Magnet diagnostics (DIAAGC register, see below) |
| `enc abi` | SPI angle vs TIM2 A/B count, their difference, direction, index count |
| `enc watch 10` | The same, 4 times a second for 10 s, while turning the shaft by hand |
| `enc sync` | Reload TIM2 from the averaged SPI angle |
| `enc calibrate` | Run rev8's zero-offset calibration (rotor steps one turn, about 32 s, nothing on the shaft); shows the result only |
| `enc calibrate save [value]` | Save the result (or a given value) to EEPROM 0x12 and the encoder |

**Settings (EEPROM)**

| Command | What it does |
|---|---|
| `cfg show` | Blink and stream settings, live and saved |
| `cfg save` / `cfg erase` | Save them (read back to verify) / erase them (defaults from the next boot) |
| `cfg rev8` | rev8's settings: Kp, Ki, feed-forward, start offset, motor ID, zero offset, direction |
| `cfg set id <2..9>` | CAN address (rev8 menu 2) |
| `cfg set offset <0..16383>` | Encoder zero offset (rev8 menu 3) |
| `cfg set dir <0\|1>` | Default direction, 0 = CW, 1 = CCW (rev8 menu 4) |
| `eeprom read eeprom@50 0 32` | Raw dump of the first 32 EEPROM bytes (built-in; also `write`, `fill`, `size`) |

`cfg set` values are written and read back at once, and take effect after `reboot`.

**Protection**

| Command | What it does |
|---|---|
| `prot` | Limits, live Vbus/Ibus, watchdog trip count, active faults |
| `prot uv 40` / `prot ov 50` / `prot oc 12` | Under-voltage, over-voltage (V), over-current (A) limit |
| `prot fet 110` / `prot mot 125` | MOSFET / motor temperature limit (°C) |
| `prot regs` | ADC register dump |
| `prot motntc off` / `on` | Ignore the motor thermistor checks until reset (bench only, e.g. no sensor on J12), then `fault clear` |
| `fault` / `fault clear` | Show active faults / clear them (they come straight back if the cause is still there) |

`prot` limits are RAM only: rev8's 40 V / 50 V / 12 A / 110 °C / 125 °C load at every reset.
While a fault is latched, PB9 blinks once a second and D1 is off.

**PWM: gate-driver tests (no motor connected)**

| Command | What it does |
|---|---|
| `pwm status` | Outputs on/off, frequency, duty, phase states, the six gate-input pin levels |
| `pwm regs` | TIM1 and GPIO register dump |
| `pwm on` / `pwm off` | Enable the gate outputs (MOE) / disable them and set all phases off |
| `pwm phase a pwm` | Phase a, b or c to `off`, `low` (low MOSFET on) or `pwm` |
| `pwm duty 20` | Duty cycle for PWM phases, 0..95 % |
| `pwm freq 1hz` / `pwm freq 20k` | Slow test mode (multimeter) / normal 20 kHz |
| `pwm pintest` | Diagnose the LIN-bar pins PB13–PB15 (outputs must be off) |
| `pwm check 2000` | Read the pins for 2 s; stops everything if HIN and LIN-bar of a phase are both active |

**Motor**

| Command | What it does |
|---|---|
| `motor run cw 15 5` | Open loop: ramp to 15 % duty, run 5 s, ramp down. 0 s = until stopped; optional ramp ms (default 1000) |
| `motor speed cw 300 10` | Closed loop: ramp to 300 rpm (default 2000 ms, or a 4th value), hold 10 s, ramp down. 0 s = until `motor stop` |
| `motor target 600` | Change the speed while a closed-loop run is holding (optional ramp ms, default 1000) |
| `motor stop` | Ramp down and stop |
| `motor off` | **Emergency stop:** outputs off immediately |
| `motor status` / `motor watch 10` | State, duty, sector, encoder count, speed, commutations / the same 4 times a second |
| `motor loop 5` | Target, speed, error, P / I / feed-forward terms and duty, every 250 ms |
| `motor pid` | Show Kp, Ki, feed-forward %, start offset |
| `motor pid 0.023 0.001 60 0` | Set them (RAM only) |
| `motor pid save` | Save them to the EEPROM (rev8 menu 5) |

**CAN**

| Command | What it does |
|---|---|
| `can` | Status, error counters, frame counts, and the bit timing read back from the chip |
| `can selftest` | Internal loopback test (no bus needed) |
| `can check` | Send rev8's CANCHK frame; reports whether anyone acknowledged it |
| `can monitor on\|off` | Print every received frame |
| `can log on\|off` | Also send runtime frames during runs started from the shell |
| `can id <n>` | Change the address (RAM only; `cfg set id` saves it) |

**A safe motor test:** `fault` (none) → `mon` (voltage OK) → `motor speed cw 300 10`
→ `motor loop 5` → `motor off` if anything looks wrong.

A `mon` line looks like:

```
MON: Vbus 40.02 V | Ibus 0.00 A | T_fet 26.33 C (9500 ohm) | T_motor open (3289 mV) | MCU 27.29 C | VDDA 3.29 V
```

| Field | Meaning |
|---|---|
| `Vbus` | DC bus voltage (about 0 V when only the 3.3 V debug supply powers the board) |
| `Ibus` | DC bus current, averaged by the 16 Hz filter. Reads 0 for regenerative current and until the motor is driven |
| `T_fet` | MOSFET temperature from the RT1 NTC (beta equation, about ±1 °C from 25 to 85 °C), with the measured resistance in brackets |
| `T_motor` | Resistance of the motor sensor on J12; converted to °C once its type is known. `open` = nothing connected |
| `MCU` | STM32 die temperature (factory calibrated) |
| `VDDA` | Real analog supply, measured with the internal reference. The ADC driver uses it to scale every millivolt reading |

### Reading the encoder output

| Output | Meaning |
|---|---|
| `LF=1`, `MAGH=0`, `MAGL=0`, AGC away from 0 and 255 | Magnet OK, angle valid |
| `MAGL=1` (AGC near 255) | Field too weak: magnet missing, too far, or off-centre |
| `MAGH=1` (AGC near 0) | Field too strong: magnet too close |
| Angle jumps randomly with the shaft still | No magnet (noise). Expected when testing the board alone |
| `failed (-74, ...)` | Parity error: SPI wiring, mode or noise |
| `failed (-5, 0x....)` | Sensor error flag; the hex value is the ERRFL register |

---

## Common changes

| Change | Where |
|---|---|
| Blink delay (live) | Shell command `blink <ms>` |
| Blink delay at power-up | `BLINK_MS_DEFAULT` in `blinky/src/main.c` (milliseconds) |
| Add a shell command | Write a handler and `SHELL_CMD_ARG_REGISTER(...)` in `blinky/src/shell_cmds.c` |
| Shell prompt text | `CONFIG_SHELL_PROMPT_UART` in `blinky/prj.conf` |
| LED pins or polarity | `leds` node in `gen4_inverter_rev3.dts` |
| Console UART or baud rate | `chosen` and `&usart3` in `gen4_inverter_rev3.dts` |
| CAN bit rates | `bitrate` / `bitrate-data` in `&fdcan1`, `gen4_inverter_rev3.dts` |
| CAN address, encoder offset, direction | Shell `cfg set id`, `cfg set offset` or `cfg set dir`, then `reboot` |
| Speed-loop gains | Shell `motor pid <Kp> <Ki> <FF> <offset>`, then `motor pid save` |
| Add a saved setting | New field in `struct cfg_block` in `blinky/src/app_config.c`, bump `CFG_VERSION` |
| Add a new `.c` file | List it in `target_sources(...)` in `blinky/CMakeLists.txt` |
| Browse Kconfig options | `west build -t menuconfig` |
| RAM / flash usage details | `west build -t ram_report` / `west build -t rom_report` |

Check the final result of a build in:
- `build/zephyr/zephyr.dts`: merged devicetree (pins, clocks)
- `build/zephyr/.config`: final Kconfig options

---

## Design notes

### ADC protection (`analog.c`)

Zephyr's ADC driver only converts when asked, so nothing would watch the bus
between two reads. The app therefore runs ADC1 and ADC2 itself with LL drivers,
the way MotorCode_rev8 does, and disables Zephyr's ADC nodes in the devicetree.

- **Timers start the conversions, as in rev8:** TIM4 triggers ADC1 (bus
  voltage) at 10 kHz and TIM15 triggers ADC2 (bus current) at 1 kHz. The bus
  voltage and current are in the regular group; the thermistors, MCU
  temperature and VREFINT are in the injected group, which runs automatically
  after every regular conversion. Every value sits in its own data register,
  with no DMA.
- **Why not convert continuously:** the first version did, at about 1 MHz.
  Every conversion takes a little charge from the input, and the
  current-sense input sits behind a 100 kΩ filter resistor, so it read 0.49 A
  with no current. At 1 kHz it reads 0.00 A.
- **Hardware analog watchdog 1** on each ADC compares every sample with the
  limits: a window of 40–50 V on Vbus and an upper limit of 12 A on Ibus
  (rev8 `Constants.h`). Each trigger averages 4 samples (oversampling, as in
  rev8). Out of limits, an interrupt clears TIM1's MOE bit, which drives all
  six gate inputs to "both MOSFETs off".
- **Threshold units:** with oversampling on, the watchdog compares its
  thresholds with the 12-bit result **divided by 16**. This was found on the
  board, and rev8's own values fit the same rule: 154 / 198 / 111 × 16 =
  41.9 V / 53.9 V / 11.9 A. So the limits work to about 0.27 V and 0.11 A.
  The thresholds can only be written while the ADC is stopped, so
  `analog.c` stops, writes and restarts the ADCs.
- **Software checks every 10 ms:** MOSFET temperature above 110 °C, motor
  temperature above 125 °C (3 checks in a row), and a thermistor open or
  shorted (10 checks in a row, as in rev8).
- **Faults latch.** The motor won't start until `fault clear`, and a fault
  whose cause is still present comes straight back.
- **The bus-current reading is slow by design of the board:** the INA180 output
  passes through a 100 kΩ / 100 nF filter (time constant 10 ms). Over-current
  is detected within tens of milliseconds, not microseconds.

**Under-voltage at 24 V.** rev8's 40 V limit means a 24 V bench supply gives an
under-voltage fault at boot. For bench tests, lower it first with `prot uv 20`,
then run `fault clear`.

Differences from rev8, on purpose:
- ADC1 runs at 10 kHz instead of rev8's 500 Hz, so the voltage limits react
  within about 0.1 ms.
- rev8 reports a broken thermistor above raw 2300. With this board's 10 kΩ
  pull-up and 10 kΩ NTC, raw 2300 is reached at about 20 °C, so rev8 would
  flag a good sensor in a cold room. Here "open" means above raw 4000.
- rev8 floats the gate inputs on a fault (`TurnOffAllChannels`); here they are
  driven to "both off".

### Six-step commutation (`sixstep.c`)

This is a direct port of rev8 `sixSector.c`. On every TIM1 update (20 kHz),
the code takes the TIM2 count modulo 409 (counts per electrical turn, with
5 pole pairs) and works out the sector: 68 counts per sector, with sector 1
starting at count 34. On a sector change it applies rev8's CW or CCW table.
The phases switch only while running with duty above 14 counts, as in rev8.

The open-loop duty ramp follows rev8 `RampDuty.c`: 20 ms steps, ramp up, hold,
ramp down, stop. Duty is capped at 95 %, so the low-side MOSFET still turns on
every period to recharge the bootstrap capacitor. rev8's closed-loop speed
control (PID) is not ported yet.

### EEPROM settings block

**Shared with MotorCode_rev8.** rev8 stores its settings at 0x02–0x15 (Kp, Ki, start offset, feed-forward, motor ID, encoder zero offset, direction). This app's block lives at **0x80**. Older versions put it at 0x00 and overwrote rev8's settings on any board where `cfg save` or `cfg erase` was run.

The M24C02 (IC6, 256 bytes, 16-byte pages) uses Zephyr's `atmel,at24` driver,
which supports compatible 24-series EEPROMs. Settings are a 20-byte block at
offset 0x80: a magic number `G4CF`, a layout version, the length, the values, and a
CRC-32. A blank EEPROM (all `0xFF`) fails the magic check, so the firmware keeps
its defaults until the first `cfg save`. After writing, `cfg save` reads the
block back. If the WC (write-control) pin is held high, the chip silently
ignores writes, and this check reports it as an error instead.

### Clocks, pins and peripherals

- **Clock tree:** 16 MHz HSE / M 4 = 4 MHz → × N 75 = 300 MHz VCO → / R 2 =
  **150 MHz** SYSCLK. AHB, APB1 and APB2 also run at 150 MHz. Zephyr's
  clock driver enables Range 1 boost mode (≥ 150 MHz) and sets 4 flash wait
  states automatically from this value.
- **Encoder CS on PB6:** PB6 has no SPI1 NSS function on this package
  (there is no `spi1_nss_pb6` pinctrl node), so CS is driven as a GPIO with
  `cs-gpios`.
- **Why not Zephyr's AS5048 driver:** it sends both 16-bit frames in one CS
  assertion and byte-swaps the data. The AS5047D needs CS to go high between
  frames, because each answer comes in the frame after its command. So
  `as5047d.c` performs two separate transfers and checks parity and the
  error flag.
- **Pins to keep in mind:** PB3, PB4 and PA15 are JTAG pins after reset
  (PB3 is also SWO); they're free for SPI1/I2C1 because only SWD is used.
  PC13 can sink only about 3 mA, which is enough for D1 through 1k.
- **ADC setup:** ADC1 and ADC2 share the `adc12_common` block, clocked
  synchronously at HCLK / 4 = 37.5 MHz. Every channel samples for 247.5
  ADC cycles (about 6.6 µs), long enough for the high-impedance RC-filtered
  inputs. With the `vref` node enabled, the ADC driver measures the real VDDA
  from VREFINT, so millivolt readings don't assume exactly 3.300 V.
  Thermistors are read ratiometrically: their pull-ups and the ADC
  reference are both VDDA.
- **The bus current sense is not suitable for FOC:** it is a single shunt in
  the DC return, filtered at about 16 Hz, so it gives averaged bus current
  only, not phase currents.

### Closed-loop speed control (sixstep.c, second half)

A port of rev8's `EncSpeed.c`, `RampRPM.c` and `PID.c`, with the same units
and maths:

- **Speed:** every 1 ms (every 20th TIM1 interrupt, like rev8's TIM7) the
  encoder counts moved in the commanded direction go into a 16-entry buffer.
  The sum over 16 ms gives rpm = counts × 1.83 and rev8's "s16" unit =
  rpm × 32. Movement against the command counts as 0, as in rev8.
- **Every 20 ms** a thread ramps the target rpm (up, hold, change, down),
  then runs the PID: P = error × Kp, I += error × Ki (stops integrating at
  ±32000 or full duty), feed-forward = target × FF % × 10 / 32000, plus the
  start offset. The result is the duty in timer counts (0–1425, i.e. 95 %).
- **Gains** load from rev8's EEPROM block (0x02–0x0D) at boot. If that block
  is invalid, rev8's defaults are used (Kp 0, Ki 0, FF 10 %, offset 100).
- **Tracking error:** as in rev8, a speed error above 100 rpm at any time
  raises a fault that switches the outputs off.
- The PID runs in a thread (priority 2) rather than in the timer interrupt,
  because it uses floating point; the 20 ms timer only wakes it.

### Encoder calibration (encoder_calib.c)

A port of rev8's `RunCalibration()`. The zero offset tells the firmware where
each pole pair's electrical zero sits on the encoder, so the six sectors
switch at the right shaft angles.

1. The AS5047D zero position is set to 0.
2. 30 times (6 electrical positions × 5 pole pairs = one turn): 10 % PWM on
   one or two phases for 50 ms pulls the rotor to that electrical angle; then
   all low MOSFETs on, a 1 s wait, and the SPI angle (average of 5) is read.
3. Each step should move 16384 / 30 = 546 counts. The zero is the first
   angle plus the middle of the smallest and largest step error, plus rev8's
   empirical offset of 1748.

The step errors repeat the same pattern on every pole pair (on board 2: about
−110, +10, +200, −210, +110, −10), because the motor pulls unevenly to the
one-phase and two-phase positions; rev8's (min + max) / 2 averages it out.
Offsets one pole pair apart (3277 counts) give the same sectors.

Differences from rev8: the result is checked (a step more than 400 counts
from 546 means the rotor did not move or went backwards, and marks it failed); the encoder's zero is restored and
TIM2 re-aligned afterwards; nothing is saved until `enc calibrate save`;
wrap-around uses ≥ 16384.

### CAN interface (can_motor.c)

A port of rev8's `FDCAN.c` and `CAN_Motor.c`. Bus: FDCAN1 on PA11/PA12,
kernel clock PCLK1 / 10 = 15 MHz (set in the board `.dts`; without it the
chip would clock FDCAN from the 16 MHz crystal), 500 kbit/s nominal and
1 Mbit/s data, CAN FD with bit-rate switch, 29-bit IDs:
`priority << 24 | function << 16 | destination << 8 | source`.

Our address is rev8's motor ID from the EEPROM (2 on board 2). Received:
motor state (start / resume / emergency stop / ramp-down stop), full-run
setup, diagnostics setup, change target, data request, PID update, CANCHK
response. Sent: ACK, runtime data every 60 ms during a CAN-started run,
an error frame once per new fault (rev8 error bits), diagnosis done, PID
data, PID update result, CANCHK.

Differences from rev8: frames are handled in a thread, and sending never waits for an acknowledgement (Zephyr's blocking send would
wait forever with no other node on the bus).

As in rev8, a start command on the bus runs the motor.

### rev8 features ported in the final audit

| rev8 | Zephyr port |
|---|---|
| Boot check of EEPROM settings (`checkEEPROM_*`); invalid values replaced by defaults (ID 2, offset 9199, Kp 0.023, Ki 0.001, FF 60 %, offset 0) | `rev8_boot_check()` in main.c, raises "bad rev8 EEPROM values" (CAN error bit 9) |
| Encoder setup failure at boot (ERR_MES) | "encoder setup failed" fault (CAN error bit 11) |
| EEPROM write failure (ERR_EWE) | "EEPROM write failed" fault (CAN error bit 8) |
| Fault LED PB9 toggling once a second in the error state | main loop: PB9 toggles at 1 Hz while any fault is latched, D1 off |
| Error frame repeated every second while in error | can_motor.c |
| CAN change target in any phase of a closed-loop run, restarting the hold time | `sixstep_change_speed(..., any_phase = true)` |
| Open-loop duty change (`ChangeDuty`, `Recalculate_RampDuty_RampRates`) | `sixstep_change_duty()`, used by CAN 0x0D in open loop |
| Console menu 2/3/4: CAN ID, encoder offset, direction | `cfg set id`, `cfg set offset`, `cfg set dir` |
| Console menu 5: PID settings to EEPROM | `motor pid <Kp> <Ki> <FF> <offset>` then `motor pid save` |
| Console menu 9: restart | `reboot` |

Tested on board 2: clean boot (EEPROM settings valid, nothing written);
`cfg set` rejects out-of-range values; `motor pid save` and `cfg set offset`
write and read back; an over-voltage trip blocks `motor speed` and switches
the LED loop to the fault branch; after `fault clear` a 300 rpm run works;
`reboot` restarts. Not yet tested: the invalid-EEPROM path (board 1), the
1 Hz fault blink checked by eye, and the CAN paths (no second node).

Not ported, on purpose: rev8's numbered menu itself (the shell replaces it), the
DAC debug output, and the unused TIM6/DAC3 setup.

---

## Still to verify

- **CAN on a real bus:** every received command and the runtime, error and
  PID frames need a second node (the motherboard, or a USB-CAN adapter at
  500 kbit/s / 1 Mbit/s CAN FD with bit-rate switch, 29-bit IDs, address 2).
- **Over-current trip** and the **thermistor open/short checks:** need real
  load current and an unplugged sensor.
- **Vbus and Ibus scaling** against a multimeter and a known load.
- **Dead time** (600 ns): needs a scope or logic analyzer.
- **Board 1:** its rev8 settings were overwritten. At its next boot the
  start-up check writes rev8's defaults (ID 2, offset 9199) and raises
  "bad rev8 EEPROM values"; then run `enc calibrate` and `enc calibrate save`.
- **The 1 Hz fault blink,** checked by eye.
- RT1 values (R25 10 kΩ, B25/85 3434 K ±1%) come from the LCSC listing for
  C13564, not Murata's datasheet. The motor sensor type on J12 is unknown.
- The J-Link and OpenOCD runners: not tested (STM32CubeProgrammer is used).

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `west` is not recognized | Step 1 was not run in this PowerShell window |
| `Invalid BOARD` | Typo in the board name, or not in the repository folder |
| Devicetree error about a label | Misspelled pinctrl label (e.g. `usart3_tx_pb10`) |
| `No ST-LINK detected` | USB cable, or another program (CubeProgrammer GUI) holds the probe |
| Garbled text on COM4 | Wrong baud rate in the terminal, or wrong clock settings |
| Shell doesn't react to Enter | Terminal sends only LF: set it to send CR (or CR+LF) on Enter |
| Nothing on COM4 | Wrong COM port, or USART3 not connected to the ST-LINK VCP |
| `Access is denied` on COM4 | Another terminal already has COM4 open |

---

