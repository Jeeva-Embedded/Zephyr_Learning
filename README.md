# Zephyr_Learning

Zephyr RTOS board bring-up for the **Gen4 inverter REV3** motor board
(STM32G431CBT6, LQFP48): a custom out-of-tree board definition and a
`blinky` bring-up application.

| | |
|---|---|
| Zephyr | v4.5.0 |
| Zephyr SDK | 1.0.1 (`arm-zephyr-eabi` gcc 14.3.0) |
| Board name | `gen4_inverter_rev3` (vendor folder `gen4`, hardware model v2) |
| MCU | STM32G431CBT6: Cortex-M4F, 170 MHz, 128 KB flash, 32 KB RAM |
| Probe | STLINK-V3MINIE over SWD |

---

## Status

| Item | State |
|---|---|
| Clocks: 16 MHz HSE → PLL → 170 MHz | ✅ Verified on hardware (clean UART at 115200) |
| Flashing over SWD (hardware reset via NRST) | ✅ Verified |
| Console on USART3 (PB10/PB11) | ✅ Verified (appears on the ST-LINK virtual COM port) |
| Heartbeat LED (PB9) and LED D1 (PC13) | ✅ Verified, blinking in anti-phase |
| AS5047D encoder on SPI1 | ✅ SPI link verified. ⏳ Angle not yet verified: tested without the motor magnet |
| I2C1 (M24C02 EEPROM) | Declared in devicetree, `disabled` |
| FDCAN1 (isolated CAN transceiver) | Declared in devicetree, `disabled` |
| TIM1 / ADC (motor control) | Not configured: planned with STM32 LL drivers |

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
| SPI1: AS5047D encoder | SCK PB3, MISO PB4, MOSI PB5, CS PB6 | SPI mode 1, 5.31 MHz, CS is a GPIO |
| I2C1: M24C02 EEPROM | SCL PA15, SDA PB7 | 400 kHz (disabled) |
| FDCAN1 | RX PA11, TX PA12 | (disabled) |
| Test points | PC14, PC15 | No LED fitted |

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
└── blinky/                              bring-up application
    ├── CMakeLists.txt                   build script, adds BOARD_ROOT
    ├── prj.conf                         app Kconfig options (GPIO, UART, SPI, small RAM)
    └── src/
        ├── main.c                       LEDs, console messages, encoder readout
        ├── as5047d.c                    AS5047D SPI read (2-frame protocol, parity check)
        └── as5047d.h                    AS5047D registers and function declaration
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
FLASH:  20092 B / 128 KB  (15.33%)
RAM:     3648 B /  32 KB  (11.13%)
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

### 5. Watch the console

The ST-LINK virtual COM port (here `COM4`) carries USART3.
Settings: **115200 baud, 8 data bits, no parity, 1 stop bit**.

```powershell
python -m serial.tools.miniterm COM4 115200
```

Exit with **Ctrl+]**. Only one program can open a COM port at a time.

---

## Expected behaviour

**LEDs:** the heartbeat LED (PB9) and D1 (PC13) blink in anti-phase,
switching every **5 s** (`k_msleep(5000)` in `blinky/src/main.c`).

**Console:** after a reset:

```
*** Booting Zephyr OS build v4.5.0 ***
AS5047D: DIAAGC 0x.... LF=. COF=. MAGH=. MAGL=. AGC=...
Gen4 inverter REV3 alive, tick 1
AS5047D: angle raw  7450 = 163.69 deg
Gen4 inverter REV3 alive, tick 2
...
```

A tick line prints every second LED toggle, so every 10 s with the
current delay.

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
| Blink delay | `k_msleep(...)` in `blinky/src/main.c` (milliseconds) |
| Console message | `printk(...)` in `blinky/src/main.c` |
| LED pins or polarity | `leds` node in `gen4_inverter_rev3.dts` |
| Console UART or baud rate | `chosen` and `&usart3` in `gen4_inverter_rev3.dts` |
| Enable I2C1 / FDCAN1 | Set `status = "okay"` in `gen4_inverter_rev3.dts`, add `CONFIG_I2C=y` / `CONFIG_CAN=y` to `prj.conf` |
| Add a new `.c` file | List it in `target_sources(...)` in `blinky/CMakeLists.txt` |
| Browse Kconfig options | `west build -t menuconfig` |
| RAM / flash usage details | `west build -t ram_report` / `west build -t rom_report` |

Check the final result of a build in:
- `build/zephyr/zephyr.dts`: merged devicetree (pins, clocks)
- `build/zephyr/.config`: final Kconfig options

---

## Design notes

- **Clock tree:** 16 MHz HSE / M 4 = 4 MHz → × N 85 = 340 MHz VCO → / R 2 =
  **170 MHz** SYSCLK. AHB, APB1 and APB2 also run at 170 MHz. Zephyr's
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

---

## Still to verify

- The AS5047D angle with the board mounted on the motor (magnet present).
- FDCAN1 clock source when CAN is enabled: the reset default is HSE, and the
  devicetree does not select one yet.
- The J-Link device name `STM32G431CB` and the OpenOCD config with a probe:
  not tested yet (STM32CubeProgrammer is the runner in use).

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `west` is not recognized | Step 1 was not run in this PowerShell window |
| `Invalid BOARD` | Typo in the board name, or not in the repository folder |
| Devicetree error about a label | Misspelled pinctrl label (e.g. `usart3_tx_pb10`) |
| `No ST-LINK detected` | USB cable, or another program (CubeProgrammer GUI) holds the probe |
| Garbled text on COM4 | Wrong baud rate in the terminal, or wrong clock settings |
| Nothing on COM4 | Wrong COM port, or USART3 not connected to the ST-LINK VCP |
| `Access is denied` on COM4 | Another terminal already has COM4 open |

---

## Learning resources

- Zephyr documentation: Getting Started, Devicetree Guide, Kconfig,
  **Board Porting Guide** (docs.zephyrproject.org)
- Nordic DevAcademy: *nRF Connect SDK Fundamentals* (free, Zephyr-based)
- ST: STM32G431CB datasheet and reference manual **RM0440**; STM32CubeMX
  for exploring the clock tree and pin functions
- Zephyr samples in `C:\Users\Jeeva\zephyrproject\zephyr\samples`
