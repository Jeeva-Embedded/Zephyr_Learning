# Zephyr RTOS from start to end: a beginner's guide

Built around the real **Gen4 inverter REV3** project in this repository
(STM32G431CBT6, Zephyr v4.5.0). Every path, file name and number below was
checked on this PC and in this build, not taken from memory.

**How to read it:** parts 1–3 explain the ideas (firmware, RTOS, Zephyr).
Parts 4–6 are the installation and the workspace. Parts 7–12 explain how a
board, an application, the build and the linker fit together. Parts 13–15
are the step-by-step bring-up procedure, how to extend the project, and
troubleshooting. A glossary is at the end.

---

## Contents

1. [What firmware is, and the bare-metal way](#1-what-firmware-is-and-the-bare-metal-way)
2. [What an RTOS is](#2-what-an-rtos-is)
3. [What Zephyr is](#3-what-zephyr-is)
4. [What gets installed, and where](#4-what-gets-installed-and-where)
5. [Installation, step by step](#5-installation-step-by-step)
6. [A tour of the workspace](#6-a-tour-of-the-workspace)
7. [Devicetree: describing the hardware](#7-devicetree-describing-the-hardware)
8. [Kconfig: choosing the software](#8-kconfig-choosing-the-software)
9. [How a driver gets connected to the hardware](#9-how-a-driver-gets-connected-to-the-hardware)
10. [Creating a custom board](#10-creating-a-custom-board)
11. [The application](#11-the-application)
12. [What happens during a build, and the linker](#12-what-happens-during-a-build-and-the-linker)
13. [Flashing and the boot sequence](#13-flashing-and-the-boot-sequence)
14. [The bring-up procedure used for this board](#14-the-bring-up-procedure-used-for-this-board)
15. [Extending the project](#15-extending-the-project)
16. [Troubleshooting](#16-troubleshooting)
17. [Glossary](#17-glossary)

---

## 1. What firmware is, and the bare-metal way

**Firmware** is the program stored in the microcontroller's flash memory.
At power-up the CPU starts running it, and it runs until power is removed.
Unlike a PC there is usually no operating system underneath: the firmware
*is* the only software on the chip.

The simplest structure is called **bare-metal**: one endless loop plus
interrupts. MotorCode_rev8 (STM32CubeIDE + HAL) is built this way:

```c
int main(void)
{
    HAL_Init();               /* set up the chip            */
    SystemClock_Config();     /* clocks                     */
    MX_TIM1_Init();           /* peripherals, one by one    */
    ...
    while (1) {               /* the "superloop"            */
        if (flag_a) { ... }   /* check every job in turn    */
        if (flag_b) { ... }
    }
}

void TIM1_UP_IRQHandler(void) /* hardware interrupt: urgent */
{
    ...                       /* do the urgent part, set a flag */
}
```

- **Interrupts** handle urgent events (a timer expired, a byte arrived)
  within microseconds.
- **The main loop** does everything else, one job after another.

This works well for small programs. It gets harder as the program grows:
every job shares the one loop, so a slow job (a long EEPROM write, printing
a long text) delays all the others, and you have to hand-write every state
machine, timeout and buffer yourself.

---

## 2. What an RTOS is

An **RTOS** (Real-Time Operating System) is a small piece of software, the
**kernel**, that lets you split the firmware into several independent
**threads** (also called tasks) and decides which one runs at each moment.

### 2.1 Threads

A thread is a function that runs in its own loop, with its own stack:

```c
void can_thread(void)          /* waits for CAN frames */
{
    while (1) {
        wait_for_a_frame();    /* sleeps here: uses no CPU */
        handle_it();
    }
}

void shell_thread(void)        /* waits for keyboard input */
{
    while (1) {
        wait_for_a_key();
        handle_it();
    }
}
```

Each thread is written as if it were the only program. The kernel makes
them share the CPU. In this project's firmware, for example:

| Thread | Priority | What it does |
|---|---|---|
| Speed control (`speed_ctrl` in `sixstep.c`) | 2 (high) | Rev8's PI speed loop, woken every 20 ms |
| CAN (`can_motor_tid` in `can_motor.c`) | 5 | Receives and answers CAN frames |
| Shell | lower | Waits for what you type on the UART |
| Monitor stream (`monitor.c`) | lower | Prints `mon` lines every N ms |
| `main` | 0 (but it sleeps almost all the time) | Blinks the LEDs |
| Idle | lowest | Runs only when nothing else has work |

### 2.2 The scheduler, priorities and preemption

The **scheduler** is the part of the kernel that picks which thread runs:
**always the highest-priority thread that is ready**.

- In Zephyr a **lower number means higher priority**. Priority 2 beats 5.
- **Preemption:** if a higher-priority thread becomes ready (for example,
  the 20 ms timer wakes the speed loop), the kernel stops the running
  lower-priority thread *immediately*, runs the urgent one, then goes back.
  That's why a busy shell can never delay the speed loop.
- Negative priorities are **cooperative** threads: they are never
  preempted by other threads and must give up the CPU themselves.

### 2.3 Sleeping and waiting: why an RTOS saves CPU time

A thread that calls `k_msleep(500)` or waits on a semaphore is **blocked**:
the scheduler skips it until the time has passed or the event happened.
No CPU time is wasted checking flags in a loop. When every thread is
blocked, the **idle thread** runs (and can put the CPU to sleep).

### 2.4 Interrupts still come first

Hardware interrupts run *above* all threads. In this project the most
time-critical work never waits for any thread:

| Layer | Runs in | Response time |
|---|---|---|
| Over-/under-voltage, over-current shut-off | ADC watchdog interrupt | microseconds |
| Six-step commutation | TIM1 interrupt, 20 kHz | every 50 µs |
| Speed PI loop | Thread, priority 2 | within the 20 ms period |
| CAN, shell, monitor | Threads, lower priority | milliseconds |

Rule of thumb: **do the urgent minimum in the interrupt, hand the rest to
a thread.**

### 2.5 Tools the kernel gives you to coordinate threads

| Tool | Zephyr API | What it is for | Used in this project |
|---|---|---|---|
| Sleep | `k_msleep()` | Wait a fixed time | LED blink loop in `main.c` |
| Semaphore | `k_sem_give()` / `k_sem_take()` | "Wake up, there is work" signal | The ramp timer wakes the speed thread (`ctrl_sem`) |
| Mutex | `k_mutex_lock()` / `k_mutex_unlock()` | Only one thread at a time may use something | The encoder's two SPI frames must not be mixed by two threads |
| Message queue | `k_msgq_put()` / `k_msgq_get()` | Pass data between an interrupt and a thread | CAN frames from the receive interrupt to the CAN thread |
| Kernel timer | `k_timer_start()` | Call a function periodically | 20 ms ramp, 10 ms temperature checks |
| Atomic variables | `atomic_inc()`, `atomic_or()` | Change a value safely from several threads | Fault bits, LED toggle count |

> A `k_timer` callback runs in **interrupt context** (inside the system
> clock interrupt). It must be short and must never sleep.

### 2.6 What "real-time" really means

Real-time does **not** mean "fast". It means **predictable**: the system
can guarantee an upper limit on how long it takes to react. A
priority-based, preemptive scheduler gives that guarantee for the
high-priority work, however much low-priority work is going on.

---

## 3. What Zephyr is

**Zephyr** is an open-source RTOS hosted by the Linux Foundation (Apache
2.0 licence). It is much more than a kernel:

| Part | What it gives you | Used here |
|---|---|---|
| Kernel | Threads, scheduler, semaphores, mutexes, queues, timers | ✅ |
| Device drivers | GPIO, UART, SPI, I2C, CAN, ADC, … with one API for many chip makers | ✅ GPIO, UART, SPI, I2C, CAN, EEPROM |
| Subsystems | Shell, logging, settings, file systems, USB, Bluetooth, networking | ✅ Shell |
| Board support | Hundreds of boards ready to use; custom boards in your own folder | ✅ custom board |
| Configuration | **Devicetree** (hardware) and **Kconfig** (software) | ✅ |
| Build and tools | CMake + Ninja, driven by the **west** command-line tool | ✅ |
| Modules | Vendor code pulled in as needed, e.g. ST's STM32Cube HAL/LL | ✅ `hal_stm32`, CMSIS |

### 3.1 The two big ideas that make Zephyr different

1. **Hardware is described, not coded.** Pins, clocks and peripherals are
   written in a **devicetree** file. The build turns that into C
   definitions, and the drivers configure the chip from them. In CubeIDE,
   the `.ioc` file generates C code (`MX_USART3_UART_Init()`); in Zephyr,
   the `.dts` file is read by the drivers.
2. **Software is selected, not edited.** Features are switched on with
   **Kconfig** options (`CONFIG_SHELL=y`). Only what you enable gets
   compiled, which keeps the firmware small.

### 3.2 Bare-metal HAL versus Zephyr

| | STM32CubeIDE + HAL | Zephyr |
|---|---|---|
| Structure | Superloop + interrupts | Threads + interrupts |
| Hardware setup | CubeMX GUI → generated code | Devicetree + Kconfig text files |
| Drivers | ST-only HAL/LL | Portable Zephyr APIs (LL still usable for special timers) |
| Ready-made extras | Few | Shell, CAN stack, EEPROM, logging, … |
| Flash use (this project) | Smaller | 105 KB of 128 KB (80 %) |
| Learning curve | Gentle (GUI) | Steeper (text files, build system) |
| Portability to other chips | Low | High |

Neither is "best" in general. Zephyr pays off when the firmware does many
things at once or must move between chips; bare-metal HAL is simpler and
smaller for a single fixed job.

---

## 4. What gets installed, and where

| Component | What it is | Location on this PC | Version |
|---|---|---|---|
| Python | Runs `west` and Zephyr's build scripts | System install | 3.13.5 |
| Git | Downloads the Zephyr source and modules | System install | — |
| Python virtual environment | A private Python with Zephyr's packages, so they don't clash with other Python projects | `C:\Users\Jeeva\zephyrproject\.venv` | — |
| west | Zephyr's command-line tool (`west build`, `west flash`, …) | Inside the venv | 1.5.0 |
| CMake, Ninja | Build system (installed as pip packages in the venv) | Inside the venv | CMake 4.5.1, Ninja 1.13.2 |
| Zephyr source | Kernel, drivers, boards, build system | `C:\Users\Jeeva\zephyrproject\zephyr` | v4.5.0 |
| Modules | Vendor HAL and CMSIS | `C:\Users\Jeeva\zephyrproject\modules\hal\...` | pinned by Zephyr's `west.yml` |
| Zephyr SDK | The cross-compiler (`arm-zephyr-eabi-gcc`) and host tools | `C:\Users\Jeeva\zephyr-sdk-1.0.1` | 1.0.1 |
| STM32CubeProgrammer | Flashing tool used by `west flash`; installs the **ST-LINK USB driver** too | `C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer` | — |
| This repository | Your board + application | `C:\Users\Jeeva\Desktop\Zephyr` | — |

**Two kinds of "drivers" — don't mix them up:**

- **PC drivers:** the **ST-LINK USB driver** on Windows, so the PC can talk
  to the STLINK-V3MINIE probe (flashing and the COM4 virtual serial port).
  It comes with STM32CubeProgrammer (or ST's separate ST-LINK driver
  package).
- **Zephyr device drivers:** C code *inside the firmware* that runs the
  chip's peripherals (`uart_stm32.c`, `spi_stm32.c`, …). They are part of
  the Zephyr source; nothing is "installed" — the build compiles the ones
  your devicetree and Kconfig enable (see part 9).

---

## 5. Installation, step by step

Done once per PC. Commands are for PowerShell.

### Step 1: Prerequisites

Install **Python 3** (tick "Add python.exe to PATH") and **Git for
Windows**. Check:

```powershell
python --version
```

```powershell
git --version
```

### Step 2: A virtual environment with west

```powershell
python -m venv C:\Users\Jeeva\zephyrproject\.venv
```

```powershell
C:\Users\Jeeva\zephyrproject\.venv\Scripts\Activate.ps1
```

```powershell
pip install west
```

*Why a venv:* Zephyr needs specific versions of many Python packages. A
venv keeps them separate from any other Python work on the PC.

### Step 3: Download Zephyr (a fixed release)

```powershell
west init -m https://github.com/zephyrproject-rtos/zephyr --mr v4.5.0 C:\Users\Jeeva\zephyrproject
```

```powershell
cd C:\Users\Jeeva\zephyrproject
```

- `west init` clones the Zephyr repository into `zephyrproject\zephyr`
  and writes `zephyrproject\.west\config`.
- `--mr v4.5.0` picks the release tag, so every build uses the same code.

### Step 4: Fetch only the modules this chip needs

Zephyr's manifest (`zephyr\west.yml`) lists modules for every chip
vendor — several GB. A **project filter** limits it to what an STM32 needs:

```powershell
west config manifest.project-filter -- "-.*,+cmsis,+cmsis_6,+hal_stm32"
```

```powershell
west update
```

This PC's `.west\config` now contains exactly that filter, and `west list`
shows:

```
manifest   zephyr
cmsis      modules/hal/cmsis
cmsis_6    modules/hal/cmsis_6
hal_stm32  modules/hal/stm32
```

### Step 5: Python packages for the build

```powershell
pip install -r C:\Users\Jeeva\zephyrproject\zephyr\scripts\requirements.txt
```

(Zephyr 4.x also offers `west packages pip --install` for the same job.)
This brings in CMake, Ninja, `pyelftools`, `pykwalify`, `PyYAML`,
`intelhex`, `pyserial` and others.

### Step 6: The Zephyr SDK (compiler)

```powershell
west sdk install -b C:\Users\Jeeva -t arm-zephyr-eabi
```

- `-b` is the folder where `zephyr-sdk-<version>` is created.
- `-t arm-zephyr-eabi` installs only the ARM compiler instead of every
  architecture.
- The SDK registers itself with CMake (Windows registry key
  `HKCU\Software\Kitware\CMake\Packages\Zephyr-sdk`), so the build finds
  the compiler automatically.

### Step 7: STM32CubeProgrammer

Install it from ST's website. It provides the flashing command-line tool
and the ST-LINK USB driver. Plug in the probe: Device Manager should show
the ST-LINK and a COM port ("STMicroelectronics STLink Virtual COM Port",
COM4 on this PC).

### Step 8: Every new PowerShell window

```powershell
$env:Path = "C:\Users\Jeeva\zephyrproject\.venv\Scripts;$env:Path"
$env:ZEPHYR_BASE = "C:\Users\Jeeva\zephyrproject\zephyr"
$env:ZEPHYR_SDK_INSTALL_DIR = "C:\Users\Jeeva\zephyr-sdk-1.0.1"
cd C:\Users\Jeeva\Desktop\Zephyr
```

| Line | Why |
|---|---|
| `Path` | Finds `west`, `cmake`, `ninja` in the venv |
| `ZEPHYR_BASE` | Tells the build where Zephyr is (used by `find_package(Zephyr ... HINTS $ENV{ZEPHYR_BASE})` in `blinky\CMakeLists.txt`) |
| `ZEPHYR_SDK_INSTALL_DIR` | Tells the build which SDK to use |

### Step 9: Check the whole chain

```powershell
west --version
```

```powershell
west build -b gen4_inverter_rev3 blinky -p
```

A good build ends with a memory summary like:

```
FLASH:      105052 B       128 KB     80.15%
  RAM:       15424 B        32 KB     47.07%
```

---

## 6. A tour of the workspace

### 6.1 The Zephyr workspace (`C:\Users\Jeeva\zephyrproject`)

```
zephyrproject\
├── .venv\                     Python + west + cmake + ninja
├── .west\config               which manifest, the project filter
├── zephyr\                    THE ZEPHYR SOURCE (v4.5.0)
│   ├── arch\arm\              Cortex-M support: start-up, interrupts, context switch
│   ├── kernel\                Scheduler, threads, semaphores, timers, …
│   ├── drivers\               Device drivers (gpio, serial, spi, i2c, can, eeprom, …)
│   ├── dts\arm\st\g4\         Devicetree files for the STM32G4 chips
│   ├── dts\bindings\          YAML "bindings": the rules for each devicetree node type
│   ├── soc\st\stm32\          SoC support: Kconfig, start-up code per STM32 family
│   ├── boards\                Ready-made boards (Nucleo etc.) + common runner scripts
│   ├── include\zephyr\        Public header files (#include <zephyr/...>)
│   ├── subsys\                Shell, logging, settings, USB, networking, …
│   ├── lib\                   C library support, utilities
│   ├── samples\               Example applications (good to learn from)
│   ├── cmake\                 The build system itself
│   ├── scripts\               Python tools (devicetree, Kconfig, west commands)
│   └── west.yml               The manifest: which module, which version
└── modules\hal\
    ├── stm32\                 ST: pinctrl .dtsi files + STM32Cube HAL/LL
    ├── cmsis\                 Arm CMSIS (core headers)
    └── cmsis_6\               Arm CMSIS v6
```

### 6.2 This repository (`C:\Users\Jeeva\Desktop\Zephyr`)

```
Zephyr\
├── boards\gen4\gen4_inverter_rev3\   THE CUSTOM BOARD (part 10)
├── blinky\                           THE APPLICATION (part 11)
├── build\                            Build output (generated, can be deleted)
├── docs\                             This guide, TIM1_GUIDE.md
└── README.md
```

Keeping the board in **your** repository (an "out-of-tree" board) means
you never edit the Zephyr source. You can update Zephyr without losing
your work.

---

## 7. Devicetree: describing the hardware

### 7.1 The idea

A **devicetree** is a text description of the hardware, organised as a tree
of **nodes**. Each node is one thing: the CPU, a UART, a pin, an LED, an
EEPROM on an I2C bus.

### 7.2 Syntax, using this board's file

```dts
/dts-v1/;                                    /* devicetree format version      */
#include <st/g4/stm32g431Xb.dtsi>            /* the CHIP: reused from Zephyr   */
#include <st/g4/stm32g431c(6-8-b)tx-pinctrl.dtsi> /* pin options for this package */

/ {                                          /* "/" = the root node            */
	model = "Gen4 inverter REV3 (STM32G431CBT6)";

	chosen {                                 /* which device plays which role  */
		zephyr,console = &usart3;
		zephyr,shell-uart = &usart3;
		zephyr,canbus = &fdcan1;
		zephyr,sram = &sram0;                /* RAM used by the linker         */
		zephyr,flash = &flash0;              /* flash used by the linker       */
	};

	leds: leds {                             /* "leds:" is a LABEL             */
		compatible = "gpio-leds";            /* which binding / driver applies */
		heartbeat_led: led_0 {
			gpios = <&gpiob 9 GPIO_ACTIVE_HIGH>;  /* port B, pin 9, lit when high */
			label = "heartbeat";
		};
	};

	aliases {                                /* short names apps can use       */
		led0 = &heartbeat_led;
	};
};

&usart3 {                                    /* "&label" = MODIFY an existing node */
	pinctrl-0 = <&usart3_tx_pb10 &usart3_rx_pb11>;
	pinctrl-names = "default";
	current-speed = <115200>;
	status = "okay";                         /* enable it (chip default: "disabled") */
};
```

| Term | Meaning |
|---|---|
| Node | One piece of hardware, `name@address { ... }` |
| Property | `name = value;` inside a node |
| Label | `heartbeat_led:` — a handle to refer to the node from elsewhere |
| `&label` | A reference (called a **phandle**) to that node |
| `compatible` | Says *what kind* of device it is; selects the binding and the driver |
| `status` | `"okay"` = use it, `"disabled"` = ignore it (no driver code built) |
| `chosen` | Tells Zephyr which device to use for a system role |
| `aliases` | Generic names (`led0`) so sample code works on any board |
| `.dtsi` | An include file (the chip); `.dts` = the board; `.overlay` = per-application changes |

### 7.3 Three layers, merged into one

```
stm32g4.dtsi  →  stm32g431.dtsi  →  stm32g431Xb.dtsi     (the chip, from Zephyr)
                                        +
          stm32g431c(6-8-b)tx-pinctrl.dtsi                (pin options, from hal_stm32)
                                        +
          gen4_inverter_rev3.dts                          (YOUR board)
                                        +
          blinky\boards\gen4_inverter_rev3.overlay         (YOUR app's additions)
                                        ↓
          build\zephyr\zephyr.dts                         (the final merged result)
```

**Always check `build\zephyr\zephyr.dts`** to see what the build really
used — it is the single source of truth after merging.

### 7.4 Bindings: the rules for each node type

Every `compatible` has a **binding** file in YAML that lists which
properties are allowed or required, and their types. Examples:

| compatible | Binding file |
|---|---|
| `st,stm32-usart` | `zephyr\dts\bindings\serial\st,stm32-usart.yaml` |
| `atmel,at24` (the M24C02 EEPROM) | `zephyr\dts\bindings\mtd\atmel,at24.yaml` (+ shared `atmel,at2x-base.yaml`) |
| `ams,as5047d` (our encoder) | **Our own**: `boards\gen4\gen4_inverter_rev3\dts\bindings\ams,as5047d.yaml` |

If you misspell a property or forget a required one, the build stops with
a devicetree error — this is a safety net, not an annoyance.

### 7.5 Pin names: where `usart3_tx_pb10` comes from

The pinctrl labels are not invented. They are defined in
`C:\Users\Jeeva\zephyrproject\modules\hal\stm32\dts\st\g4\stm32g431c(6-8-b)tx-pinctrl.dtsi`.
Find the right one with a search:

```powershell
Select-String -Path "C:\Users\Jeeva\zephyrproject\modules\hal\stm32\dts\st\g4\stm32g431c(6-8-b)tx-pinctrl.dtsi" -Pattern "usart3_tx"
```

If a label is not in that file, that pin cannot do that function on this
package. (That is how we found that PB6 has no SPI1 NSS function, so the
encoder CS is a GPIO.)

---

## 8. Kconfig: choosing the software

### 8.1 The idea

**Kconfig** options switch features and drivers on or off at build time.
Each option is a `CONFIG_...` symbol:

```
CONFIG_GPIO=y               # compile the GPIO drivers
CONFIG_SHELL=y              # compile the shell
CONFIG_SHELL_PROMPT_UART="motor:~$ "   # a text option
```

### 8.2 Where options come from (later wins)

1. Defaults from Zephyr's `Kconfig` files (chip, drivers, subsystems).
2. The SoC's defaults: `zephyr\soc\st\stm32\stm32g4x\Kconfig.defconfig`.
3. **The board's defaults:** `gen4_inverter_rev3_defconfig` (GPIO, serial,
   console, MPU, stack protection).
4. **The application's choices:** `blinky\prj.conf` (shell, CAN, FPU,
   EEPROM, reboot, …).

The merged result is `build\zephyr\.config`, and the C header
`build\zephyr\include\generated\zephyr\autoconf.h` makes every option
usable in code as `#ifdef CONFIG_SHELL` or `IS_ENABLED(CONFIG_FPU)`.

### 8.3 Devicetree enables, Kconfig compiles

Many driver options turn on automatically: when a devicetree node with
`compatible = "st,stm32-spi"` has `status = "okay"`, the matching driver
Kconfig option defaults to `y`. You still need the subsystem switch
(`CONFIG_SPI=y`, `CONFIG_CAN=y`) in `prj.conf`.

### 8.4 Browsing options

```powershell
west build -t menuconfig
```

A text menu of every option, with help text. Search with `/`. Changes made
here are lost at the next pristine build — copy what you want to keep into
`prj.conf`.

---

## 9. How a driver gets connected to the hardware

This is the "magic" that confuses most beginners. Follow the console UART
from file to running code:

```
1. gen4_inverter_rev3.dts:   &usart3 { status = "okay"; current-speed = <115200>; ... }
                                │
2. stm32g4.dtsi (chip):       usart3: serial@40004800 { compatible = "st,stm32-usart", "st,stm32-uart"; ... }
                                │
3. Binding check:             st,stm32-usart.yaml — properties valid? 
                                │
4. Generated header:          devicetree_generated.h — DT_... macros for every property
                                │
5. Driver source:             zephyr\drivers\serial\uart_stm32.c
                              #define DT_DRV_COMPAT st_stm32_uart  (matches "st,stm32-uart": "," and "-" become "_")
                              DT_INST_FOREACH_STATUS_OKAY(...)  → one device per "okay" node
                              DEVICE_DT_INST_DEFINE(...)        → a "struct device" in flash
                                │
6. Linker:                    all devices collected in the "device_area" section
                                │
7. Boot:                      kernel calls each device's init function (part 13)
                                │
8. Your code:                 const struct device *uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
```

For the application, using a device is then short:

```c
/* main.c: the heartbeat LED, found through the alias "led0" */
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

gpio_pin_configure_dt(&led0, GPIO_OUTPUT_ACTIVE);   /* pin, polarity from the DTS */
gpio_pin_toggle_dt(&led0);
```

The C code never mentions "port B, pin 9" or "active high" — that comes
from the devicetree. Move the LED to another pin and only the `.dts`
changes.

### 9.1 Zephyr drivers this build actually compiles

From `build\compile_commands.json`:

| Function | Zephyr driver source (`zephyr\drivers\...`) |
|---|---|
| Clocks (PLL, HSE, bus prescalers) | `clock_control\clock_stm32_ll_common.c`, `clock_control\clock_stm32g4.c` |
| Pin functions | `pinctrl\pinctrl_stm32.c` |
| GPIO, EXTI | `gpio\gpio_stm32.c`, `interrupt_controller\intc_gpio_stm32.c`, `intc_exti_stm32.c` |
| UART console | `serial\uart_stm32.c`, `console\uart_console.c` |
| SPI (encoder) | `spi\spi_stm32.c` |
| I2C (EEPROM bus) | `i2c\i2c_stm32.c`, `i2c_stm32_common.c`, `i2c_stm32_v2.c` |
| EEPROM | `eeprom\eeprom_at2x.c`, `eeprom\eeprom_shell.c` |
| CAN FD | `can\can_stm32_fdcan.c`, `can\can_mcan.c`, `can\can_common.c` |
| Peripheral reset | `reset\reset_stm32.c` |
| System tick | `timer\cortex_m_systick.c` |

Plus four ST files from `modules\hal\stm32\stm32cube\stm32g4xx\drivers\src`
(`stm32g4xx_hal.c`, `_hal_rcc.c`, `_hal_rcc_ex.c`, `_ll_utils.c`) that the
Zephyr drivers use internally.

### 9.2 When there is no suitable Zephyr driver

Zephyr has no generic API for motor-control timers (center-aligned PWM
with dead time) or encoder mode, so `motor_pwm.c`, `encoder_tim2.c` and
`analog.c` program TIM1, TIM2 and the ADCs directly with **ST's LL
library** (`stm32g4xx_ll_tim.h`, `stm32g4xx_ll_adc.h`). Mixing Zephyr
drivers with LL code is normal for motor control. The rule: a peripheral
used by LL must be left `status = "disabled"` in the devicetree (as
`adc1`, `adc2` are), so a Zephyr driver doesn't fight over it.

### 9.3 Writing your own binding (as done for the encoder)

`ams,as5047d.yaml` is tiny: a description, the `compatible`, and
`include: spi-device.yaml` (which brings the standard SPI properties:
`reg`, `spi-max-frequency`, `spi-cpha`, …). The application then reads the
node with `SPI_DT_SPEC_GET()` and does the transfers itself in
`as5047d.c`.

---

## 10. Creating a custom board

Zephyr v4.x uses **hardware model v2**. A board is a folder with a fixed
set of files. This is the full folder for this board:

```
boards\gen4\gen4_inverter_rev3\
├── board.yml                      name, vendor, SoC
├── Kconfig.gen4_inverter_rev3     which SoC the board selects
├── gen4_inverter_rev3.dts         the hardware
├── gen4_inverter_rev3_defconfig   default Kconfig options
├── board.cmake                    how to flash / debug
├── support\openocd.cfg            OpenOCD settings for the probe
└── dts\bindings\ams,as5047d.yaml  custom binding for a chip Zephyr doesn't know
```

`boards\<vendor>\<board>` is the convention: `gen4` is the vendor folder.

### Step 1: Gather the facts (before writing anything)

| Fact | Where it came from | Value |
|---|---|---|
| Exact part number and package | Schematic / BOM | STM32G431**CBT6** = 128 KB flash, LQFP48 |
| Crystal | Schematic + BOM (Y1) | 16 MHz HSE on PF0/PF1 |
| Every pin and its function | Schematic | LEDs PB9/PC13, USART3 PB10/PB11, SPI1, I2C1, FDCAN1, … |
| LED polarity | Schematic | PB9 active high, PC13 active low |
| Debug connection | Schematic | SWD PA13/PA14, NRST |

### Step 2: Find the reused Zephyr files (never guess names)

| You need | How to find it | Found |
|---|---|---|
| SoC devicetree | `dir C:\Users\Jeeva\zephyrproject\zephyr\dts\arm\st\g4\stm32g431*` | `stm32g431Xb.dtsi` (X = any package, b = 128 KB) |
| Pinctrl file for the package | `dir C:\Users\Jeeva\zephyrproject\modules\hal\stm32\dts\st\g4\stm32g431c*` | `stm32g431c(6-8-b)tx-pinctrl.dtsi` (C = 48 pins, T = LQFP, x = any temp) |
| SoC name for `board.yml` | `zephyr\soc\st\stm32\soc.yml` | `stm32g431xx` |
| SoC Kconfig symbol | `zephyr\soc\st\stm32\stm32g4x\Kconfig.soc` | `SOC_STM32G431XX` |
| A similar board to copy ideas from | `zephyr\boards\st\nucleo_g431rb\` | clock and runner examples |

### Step 3: `board.yml`

```yaml
board:
  name: gen4_inverter_rev3        # what you type after "west build -b"
  full_name: Gen4 Inverter REV3
  vendor: gen4
  socs:
    - name: stm32g431xx           # must match a SoC in soc.yml
```

### Step 4: `Kconfig.gen4_inverter_rev3`

```
config BOARD_GEN4_INVERTER_REV3
	select SOC_STM32G431XX
```

The symbol name is `BOARD_` + the board name in capitals. `select` pulls
in all of Zephyr's support for that chip.

### Step 5: `gen4_inverter_rev3.dts`

Build it up in this order:

1. `#include` the SoC `.dtsi` and the pinctrl `.dtsi`.
2. Root node: `model`, `chosen` (console, flash, sram), `aliases`.
3. **Clocks:** `&clk_hse` (16 MHz), `&pll` (M 4, N 75, R 2), `&rcc`
   (`clock-frequency = <DT_FREQ_M(150)>` and the bus prescalers). The clock
   driver sets flash wait states and boost mode from these values.
4. **Console UART first** (so you get messages), then LEDs.
5. Other peripherals, each with `pinctrl-0`, its settings and
   `status = "okay"` — or `"disabled"` until you are ready to test it.

PLL check for this board: 16 MHz ÷ 4 = 4 MHz → × 75 = 300 MHz (VCO) → ÷ 2 =
**150 MHz**.

### Step 6: `gen4_inverter_rev3_defconfig`

Only options every application on this board needs:

```
CONFIG_GPIO=y
CONFIG_SERIAL=y
CONFIG_CONSOLE=y
CONFIG_UART_CONSOLE=y
CONFIG_ARM_MPU=y
CONFIG_HW_STACK_PROTECTION=y
```

### Step 7: `board.cmake` (flashing)

```cmake
board_runner_args(stm32cubeprogrammer "--port=swd" "--reset-mode=hw")
board_runner_args(jlink "--device=STM32G431CB" "--speed=4000")

include(${ZEPHYR_BASE}/boards/common/stm32cubeprogrammer.board.cmake)   # 1st = default
include(${ZEPHYR_BASE}/boards/common/openocd-stm32.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
```

The `include` files are **reused from Zephyr**
(`zephyr\boards\common\`). The first one becomes the default for
`west flash`. `support\openocd.cfg` is read by the OpenOCD runner.

### Step 8: Tell the build where the board is

In `blinky\CMakeLists.txt`, **before** `find_package(Zephyr ...)`:

```cmake
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)
```

`BOARD_ROOT` is a list of folders that contain a `boards\` folder. Zephyr
searches them for `gen4_inverter_rev3`.

### Step 9: Build and check

```powershell
west build -b gen4_inverter_rev3 blinky -p
```

Then open `build\zephyr\zephyr.dts` and confirm the clock frequency, the
pins and the `status` of each node.

### 10.1 Everything reused from Zephyr and its modules

| What | File(s) | Used for |
|---|---|---|
| Chip description | `zephyr\dts\arm\st\g4\stm32g431Xb.dtsi` → `stm32g431.dtsi` → `stm32g4.dtsi` → `arm\armv7-m.dtsi` | Every peripheral, its address, interrupts, clocks; flash and SRAM sizes |
| Pin options | `modules\hal\stm32\dts\st\g4\stm32g431c(6-8-b)tx-pinctrl.dtsi` | Labels like `usart3_tx_pb10` |
| Clock and pin constants | `zephyr\include\zephyr\dt-bindings\clock\stm32g4_clock.h`, `gpio\gpio.h`, … | `STM32_CLOCK(APB1, 25)`, `GPIO_ACTIVE_LOW`, … |
| SoC support | `zephyr\soc\st\stm32\stm32g4x\` (`soc.c`, `soc.h`, `Kconfig*`, `CMakeLists.txt`) | Early chip set-up, chip Kconfig defaults |
| Linker script template | `zephyr\include\zephyr\arch\arm\cortex_m\scripts\linker.ld` (named in the SoC's `CMakeLists.txt` as `SOC_LINKER_SCRIPT`) | Where code and data go (part 12.3) |
| Start-up code | `zephyr\arch\arm\core\cortex_m\` | Reset handler, vector table, context switch |
| Kernel | `zephyr\kernel\` | Threads, scheduler, … |
| Device drivers | `zephyr\drivers\...` (table in part 9.1) | Peripherals |
| Shell | `zephyr\subsys\shell\` | The `motor:~$` prompt and commands |
| Flash runner scripts | `zephyr\boards\common\*.board.cmake` | `west flash` |
| ST LL/HAL | `modules\hal\stm32\stm32cube\stm32g4xx\drivers\` | Register-level access (TIM1, TIM2, ADC) |
| Chip register definitions | `modules\hal\stm32\stm32cube\stm32g4xx\soc\stm32g431xx.h` | `TIM1->CCR1`, bit names |
| CMSIS core | `modules\hal\cmsis*` | Cortex-M core registers, `__disable_irq()`, NVIC |

---

## 11. The application

```
blinky\
├── CMakeLists.txt                    build script: BOARD_ROOT, find Zephyr, list .c files
├── prj.conf                          Kconfig choices for this app
├── boards\gen4_inverter_rev3.overlay devicetree additions for this app only
└── src\                              the C code
```

### 11.1 `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.20.0)
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)   # where our board is
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})  # load Zephyr's build system
project(blinky)
target_sources(app PRIVATE src/main.c src/analog.c ...) # every .c file
```

**Every new `.c` file must be added to `target_sources`**, or it is not
compiled.

### 11.2 `prj.conf`

The application's Kconfig choices: shell, CAN FD, SPI, I2C, EEPROM, FPU,
reboot, prompt text, stack sizes. See part 8.

### 11.3 The overlay

`blinky\boards\gen4_inverter_rev3.overlay` is found automatically because
its name matches the board. It adds the encoder index pin to the special
`zephyr,user` node, which exists for application-only settings:

```dts
/ {
	zephyr,user {
		enc-index-gpios = <&gpioa 2 GPIO_ACTIVE_HIGH>;
	};
};
```

### 11.4 The source files

| File | Role | Built on |
|---|---|---|
| `main.c` | Start-up order of all modules, LED loop, fault blink | Zephyr GPIO |
| `shell_cmds.c` | Every shell command | Zephyr shell |
| `motor_pwm.c` | TIM1 3-phase PWM, dead time, safe off-state | ST LL |
| `sixstep.c` | Commutation (TIM1 interrupt), ramps, speed PI thread | ST LL + Zephyr kernel |
| `encoder.c`, `as5047d.c` | AS5047D over SPI, ABI set-up | Zephyr SPI |
| `encoder_tim2.c` | TIM2 encoder mode, index pin | ST LL + Zephyr GPIO |
| `encoder_calib.c` | Rev8 zero-offset calibration | — |
| `analog.c` | ADCs, watchdogs, temperature checks, faults | ST LL |
| `monitor.c` | `mon` formatting, stream thread | Zephyr kernel |
| `app_config.c` | EEPROM settings (own block + rev8 block) | Zephyr EEPROM |
| `can_motor.c` | CAN FD, rev8 protocol | Zephyr CAN |

---

## 12. What happens during a build, and the linker

### 12.1 The build, step by step

`west build -b gen4_inverter_rev3 blinky -p`:

| # | Step | Input | Output (in `build\`) |
|---|---|---|---|
| 1 | `-p` (pristine) deletes the old build | — | empty `build\` |
| 2 | CMake starts, reads `blinky\CMakeLists.txt` | `BOARD_ROOT`, `ZEPHYR_BASE` | — |
| 3 | Board lookup | `board.yml` in each `BOARD_ROOT` | board + SoC chosen |
| 4 | Devicetree: preprocess the `.dts` (expand `#include`), merge overlays | `.dts`, `.dtsi`, `.overlay` | `zephyr\zephyr.dts.pre` → `zephyr\zephyr.dts` |
| 5 | Devicetree: check against bindings, generate C macros | `zephyr\zephyr.dts`, `*.yaml` | `zephyr\include\generated\zephyr\devicetree_generated.h` |
| 6 | Kconfig: merge defaults, board defconfig, `prj.conf` | `Kconfig*`, `_defconfig`, `prj.conf` | `zephyr\.config`, `autoconf.h` |
| 7 | Generate the build rules | everything above | `build.ninja` |
| 8 | Ninja compiles every enabled source file | `.c` files | `.obj` files, libraries (`.a`) |
| 9 | Link, first pass (`zephyr_pre0.elf`), to measure and build tables (interrupt table, device list) | objects + `linker_zephyr_pre0.cmd` | `zephyr_pre0.elf`, `zephyr_pre0.map` |
| 10 | Link, final pass | objects + tables + `linker.cmd` | `zephyr\zephyr.elf` |
| 11 | Convert | `zephyr.elf` | `zephyr.hex`, `zephyr.bin`, `zephyr.map`, memory summary |

Only step 8 onwards repeats on a plain `west build` after editing `.c`
files. A change to `.dts`, `prj.conf` or `board.yml` re-runs the earlier
steps automatically; use `-p` if something looks stuck.

### 12.2 The useful generated files

| File | What it tells you |
|---|---|
| `build\zephyr\zephyr.dts` | The final devicetree: pins, clocks, status of every node |
| `build\zephyr\.config` | The final value of every Kconfig option |
| `build\zephyr\include\generated\zephyr\devicetree_generated.h` | The C macros made from the devicetree |
| `build\zephyr\include\generated\zephyr\autoconf.h` | The C `#define` for every enabled option |
| `build\zephyr\linker.cmd` | The final linker script |
| `build\zephyr\zephyr.map` | Where every function and variable ended up, and its size |
| `build\zephyr\zephyr.elf` | The program with debug information (for debuggers) |
| `build\zephyr\zephyr.hex` / `zephyr.bin` | What is written into flash |
| `build\compile_commands.json` | Every compiled file and its exact compiler command |

### 12.3 The linker: where code and data go

The **linker** joins all compiled pieces into one program and decides the
memory address of every function and variable.

**Where the memory sizes come from:** the `chosen` node — `zephyr,flash =
&flash0` and `zephyr,sram = &sram0` — points at nodes in the SoC
devicetree that hold the sizes. Zephyr's linker template
`zephyr\include\zephyr\arch\arm\cortex_m\scripts\linker.ld` is run
through the C preprocessor with those values, giving `build\zephyr\linker.cmd`:

```
MEMORY
    {
    FLASH (rx) : ORIGIN = (0x8000000 + 0x0), LENGTH = (128 * 1024 - 0x0 - 0x0)
    RAM (wx)   : ORIGIN = (536870912), LENGTH = (32768)
    ...
    }
```

- **FLASH** starts at `0x0800 0000`, 128 KB.
- **RAM** starts at 536870912 = `0x2000 0000`, 32 KB.

You don't write a linker script for a normal Zephyr board. You only change
the devicetree (for example, to reserve flash for a bootloader).

**The main sections, in `linker.cmd` order:**

| Section | Memory | Contents |
|---|---|---|
| `rom_start` | FLASH | The interrupt vector table (first entry: start-up stack, second: reset handler) |
| `text` | FLASH | Program code |
| `initlevel` | FLASH | List of init functions, by boot level |
| `device_area` | FLASH | One `struct device` for every enabled devicetree node |
| `sw_isr_table` | FLASH | Which C function handles each interrupt |
| `rodata` | FLASH | Constants, strings, `const` tables |
| `datas` | RAM (initial values copied from FLASH at boot) | Global variables with a starting value |
| `bss` | RAM (zeroed at boot) | Global variables without a starting value, thread stacks |
| `noinit` | RAM (left as is) | Data that must survive a reset |

**Reading the memory use:**

```powershell
west build -t rom_report
```

```powershell
west build -t ram_report
```

They show a tree of which file and function takes how many bytes. In this
project the kernel, the shell and the CAN driver are the big users of
flash; thread stacks are the big users of RAM. `kernel thread stacks` (a
shell command) shows how full each stack is at run time.

---

## 13. Flashing and the boot sequence

### 13.1 Flashing

```powershell
west flash
```

1. `west` reads `build\zephyr\runners.yaml` (made from `board.cmake`).
2. The default runner, **stm32cubeprogrammer**, calls
   `STM32_Programmer_CLI` with `--port=swd`.
3. It connects through the ST-LINK over SWD (PA13/PA14), erases, writes
   `zephyr.hex`, verifies, and resets the chip through NRST
   (`--reset-mode=hw`).

Other runners: `west flash -r openocd` (uses `support\openocd.cfg`),
`west flash -r jlink`.

### 13.2 What the chip does after reset

| # | Stage | Code | Notes |
|---|---|---|---|
| 1 | Reset | CPU reads the stack pointer and reset address from the vector table at `0x0800 0000` | BOOT0 (PB8) pulled low → boot from flash |
| 2 | Early start-up | `arch\arm\core\cortex_m\` reset code | Interrupts off, stack ready |
| 3 | C runtime | `arch\arm\core\cortex_m\prep_c.c` | Zeroes `bss`, copies `datas` from flash to RAM |
| 4 | `PRE_KERNEL_1` drivers | Clock control (HSE → PLL → 150 MHz), … | No kernel services yet |
| 5 | `PRE_KERNEL_2` | System timer (SysTick) | — |
| 6 | Kernel starts | Scheduler, idle thread | — |
| 7 | `POST_KERNEL` drivers | UART, SPI, I2C, CAN, EEPROM, … | — |
| 8 | `APPLICATION` level | Boot banner (`lib\os\boot_banner.c`) | `*** Booting Zephyr OS build v4.5.0 ***` |
| 9 | Threads start | `main()` runs in the main thread; other threads (`K_THREAD_DEFINE`) start | Your code |

This is why `main.c` starts with `motor_pwm_init()`: until that line the
gate-driver pins are not yet in their safe state, so it must be the very
first thing the application does.

---

## 14. The bring-up procedure used for this board

The order matters: each step only depends on steps that are already
proven. Never enable the next peripheral before the previous one works.

| # | Step | How it was verified |
|---|---|---|
| 1 | Install tools, choose a Zephyr release | `west --version`, a sample build |
| 2 | Collect hardware facts from schematic and BOM | Crystal 16 MHz, pins, LED polarity |
| 3 | Minimal board: clocks + console UART + LEDs only; everything else `disabled` | Build, then `zephyr.dts` shows the clock and pins |
| 4 | Flash | `west flash` succeeds, LEDs blink |
| 5 | Console | `Gen4 inverter REV3 ...` text on COM4 proves clocks + UART |
| 6 | SPI1 + encoder | Valid angle frames, magnet diagnostics |
| 7 | ADC monitoring | Plausible Vbus, temperatures, VDDA |
| 8 | UART shell | Commands work, Tab and history |
| 9 | I2C1 + EEPROM | Save, read back, load after reset |
| 10 | Clock to 150 MHz (match rev8) | Baud rate still correct |
| 11 | TIM1 PWM, **motor disconnected** | Pin levels, duty, 0 overlaps (`pwm check`) |
| 12 | TIM2 encoder | SPI and TIM2 agree in both directions |
| 13 | ADC protection | Over-/under-voltage trips switch the outputs off |
| 14 | Six-step open loop | Steady speed both ways, expected commutation rate |
| 15 | Closed-loop speed | Holds the target within a few rpm |
| 16 | Encoder calibration | Repeatable result, motor runs at least as well |
| 17 | CAN FD | Bit timing read back = rev8, loopback self-test |
| 18 | Audit against rev8 | Every remaining rev8 feature ported and tested |

Lessons from this project:

- **Look names up; don't guess them.** The PB15 alternate function (AF4,
  not AF6) was a real bug found by comparing with the CubeMX project.
- **Check `zephyr.dts` after every devicetree change.**
- **Test with the power stage disconnected first**, then with a
  current-limited supply.
- **Compare against a known-good reference** (rev8) whenever behaviour
  differs.

---

## 15. Extending the project

### 15.1 Enable another peripheral (example: a spare UART)

1. Find the pin labels in the pinctrl `.dtsi` (part 7.5).
2. Add `&usartN { pinctrl-0 = <...>; pinctrl-names = "default";
   current-speed = <...>; status = "okay"; };` to the board `.dts` (or the
   app overlay, if only this app needs it).
3. Make sure `CONFIG_SERIAL=y` (already in the board defconfig).
4. In code: `DEVICE_DT_GET(DT_NODELABEL(usartN))`, then the UART API.
5. `west build -p`, check `zephyr.dts`, test.

### 15.2 Add a shell command

```c
static int cmd_hello(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "Hello, %s", argc > 1 ? argv[1] : "world");
	return 0;
}
/* name, sub-commands, help text, handler, mandatory args, optional args */
SHELL_CMD_ARG_REGISTER(hello, NULL, "Say hello", cmd_hello, 1, 1);
```

### 15.3 Add a thread

```c
static void my_thread(void *a, void *b, void *c)
{
	while (1) {
		/* work */
		k_msleep(100);
	}
}
/* name, stack size, entry, 3 args, priority, options, start delay */
K_THREAD_DEFINE(my_tid, 1024, my_thread, NULL, NULL, NULL, 7, 0, 0);
```

Pick the priority from part 2.2, then check the stack with
`kernel thread stacks` and enlarge it if it is close to full.

### 15.4 Add a source file

Create `blinky\src\new.c` and `new.h`, add `src/new.c` to
`target_sources` in `blinky\CMakeLists.txt`, rebuild.

---

## 16. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `west` is not recognized | Step 8 of part 5 not run in this window | Run the four set-up lines |
| `Invalid BOARD` / board not found | Typo, or `BOARD_ROOT` line after `find_package` | Check the name in `board.yml`; move the `BOARD_ROOT` line up |
| Devicetree error: undefined label | Pin label misspelled or not available on this package | Search the pinctrl `.dtsi` (part 7.5) |
| Devicetree error: property not allowed / missing | Doesn't match the binding | Read the binding `.yaml` |
| Kconfig warning: symbol has no effect / unmet dependencies | Option needs another option, or a device node is disabled | `west build -t menuconfig`, read the help |
| Linker: region `FLASH` overflowed | Program too big | `rom_report`, disable unused features (shell commands, logging) |
| Builds but nothing on COM4 | Wrong COM port, wrong baud rate, clock wrong | Check `zephyr.dts` clock; terminal at 115200 |
| `west flash`: no target found, 0.00 V | Board not powered / probe not connected | Power, cable, NRST wiring |
| Device not ready at run time (`device_is_ready()` false) | Node `disabled`, or driver init failed | Check `zephyr.dts` status; look for errors in the boot log |
| Crash: `FATAL ERROR` / `stack overflow` in the log | A thread's stack too small | `kernel thread stacks`, raise the size |
| Odd behaviour after many edits | Stale build | `west build -p` |

---

## 17. Glossary

| Term | Meaning |
|---|---|
| **Bare-metal** | Firmware without an operating system: superloop + interrupts |
| **RTOS** | Real-time operating system: a kernel that schedules threads predictably |
| **Kernel** | The core of the RTOS: scheduler, threads, synchronisation |
| **Thread** | An independent function with its own stack, scheduled by the kernel |
| **ISR** | Interrupt Service Routine: code run by a hardware interrupt |
| **Preemption** | The kernel stopping a lower-priority thread to run a higher one |
| **Semaphore / mutex / message queue** | Kernel tools to signal, protect and pass data between threads |
| **Devicetree** | Text description of the hardware (`.dts`, `.dtsi`, `.overlay`) |
| **Binding** | YAML file with the rules for a devicetree `compatible` |
| **compatible** | Devicetree property that names the device type and selects its driver |
| **chosen** | Devicetree node assigning system roles (console, flash, RAM) |
| **Kconfig** | Build-time switches (`CONFIG_...`) for features and drivers |
| **defconfig** | A board's default Kconfig values |
| **prj.conf** | An application's Kconfig values |
| **west** | Zephyr's command-line tool (init, update, build, flash) |
| **Manifest (`west.yml`)** | List of repositories and versions west downloads |
| **Module** | External code pulled into Zephyr (e.g. `hal_stm32`) |
| **SDK** | Zephyr's compiler and host tools |
| **BOARD_ROOT** | Folders searched for out-of-tree boards |
| **Out-of-tree board** | A board kept in your repository instead of the Zephyr source |
| **Pinctrl** | Selecting which function a pin performs (alternate function) |
| **HAL / LL** | ST's Hardware Abstraction Layer / Low-Layer register library |
| **Runner** | The flashing back-end `west flash` uses (CubeProgrammer, OpenOCD, J-Link) |
| **Linker script** | Rules for where code and data go in flash and RAM |
| **.map file** | The linker's report of every symbol's address and size |
| **SWD** | Serial Wire Debug: the 2-wire programming/debug interface (PA13/PA14) |
