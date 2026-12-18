# MISRA C:2012 check of MotorCode_rev8

Checked on 18 Dec 2026 with cppcheck 2.23.0 and its MISRA add-on (`misra.py`), on
rev8's own code only: `Core/Src/main.c`, `Init_TypeDefs.c`, `stm32g4xx_it.c`,
`retarget.c` and everything under `Drivers/` except ST's HAL and CMSIS. That is
18 `.c` files and the headers they include, about 6,600 lines.

The full list, one line per finding, is in
[rev8_misra_findings.txt](rev8_misra_findings.txt) as `[file:line] [rule]`.

## Result

**1,188 findings against 26 rules.** Rev8 is not MISRA-compliant, which is normal
for code that was never written or checked against MISRA. Most findings are
mechanical and quick to fix; a few are worth fixing anyway.

| File | Findings |
|---|---|
| Drivers/Console/Console.c | 414 |
| Core/Src/main.c | 253 |
| Drivers/AS5x47PS/AS5x47P.c | 99 |
| Drivers/sixSector/sixSector.c | 77 |
| Drivers/FDCAN/Motor/CAN_Motor.c | 63 |
| All other files | 282 |

## Findings by rule

"Required" rules need a fix or a written deviation; "advisory" rules are
recommendations. The example is the first place each rule was found.

| Rule | Count | Type | What it means | Example in rev8 | Usual fix |
|---|---|---|---|---|---|
| 10.4 | 353 | Required | Both sides of an operator must be the same kind of type (signed vs unsigned) | `AS5x47P.c:17` `(data & 0x4000)>>15` | Add `U` to constants: `0x4000U`, `15U` |
| 17.7 | 233 | Required | A function's return value must be used | `AS5x47P.c:44` `HAL_SPI_TransmitReceive(...)` | Check the `HAL_StatusTypeDef`, or cast to `(void)` on purpose |
| 21.6 | 167 | Required | No standard I/O (`printf`, `scanf`) | `Console.c:71` `scanf("%d", &a)` | Keep the console in a debug build only, with a deviation |
| 11.4 | 87 | Advisory | No casts between pointers and integers | `main.c` `hi2c1.Instance = I2C1;` | Comes from ST's register macros; normally a project-wide deviation |
| 8.4 | 78 | Required | A global must be declared in a header before it is defined | `AS5x47P.c:168` `uint16_t readRegister16(...)` | Make it `static`, or declare it in the `.h` |
| 19.2 | 50 | Advisory | Avoid `union` | `AS5x47P.h:39` register unions | Keep, with a deviation (register bit-field access) |
| 15.5 | 34 | Advisory | One `return` per function | `AS5x47P.c:31` | Use a result variable |
| 10.1 | 28 | Required | Operand of the wrong type for the operator (e.g. shifting a signed value) | `AS5x47P.c:17` | Unsigned constants and operands |
| 14.4 | 26 | Required | `if` and loop conditions must be true booleans | `AS5x47P.c:25` `if (data & (b << i))` | `if ((data & (b << i)) != 0U)` |
| 15.6 | 19 | Required | Bodies of `if`, `while`, `for` need braces | `AS5x47P.c:45` `while(...);` | `while (...) { }` |
| 13.4 | 18 | Advisory | Don't use the result of an assignment | `Console.c:71` `while ((rc = scanf(...)) == 0)` | Assign first, then test |
| 15.7 | 15 | Required | `if ... else if` chains must end with `else` | `Console.c:129` | Add a final `else { }` |
| 12.3 | 15 | Advisory | No comma operator | `AS5x47P.c:263` `uint16_t zposH16,zposL16;` | One declaration per line |
| 12.1 | 14 | Advisory | Make operator precedence explicit | `AS5x47P.c:30` `count%2==0` | `(count % 2U) == 0U` |
| 8.2 | 13 | Required | Prototypes must list parameters | `AS5x47P.h:186` `uint16_t angleReading();` | `uint16_t angleReading(void);` |
| 10.3 | 11 | Required | No assignment to a narrower or different type | `AS5x47P.c:342` `angleData = longAngleData/count;` | Explicit cast after checking the range |
| 12.2 | 7 | Required | Shift amount must be less than the operand's width | `FDCAN.c:51` | See "Worth fixing" below |
| 7.3 | 5 | Required | No lowercase `l` suffix | ST's `GPIO_NOPULL` macro | ST's code; deviation |
| 2.7 | 5 | Advisory | Unused function parameters | `RampDuty.c:171` | Remove, or `(void)param;` |
| 21.1 | 2 | Required | No `#define` of reserved names (leading `__`) | `main.h:23` `#define __MAIN_H` | `#define MAIN_H` |
| 11.3 | 2 | Required | No casts between different pointer types | `main.c:554` `(uint32_t*)ADC1_buff` | HAL's DMA API needs it; deviation |
| 10.8 | 2 | Required | Don't cast a composite expression to a wider type | | Cast the operands, not the result |
| 3.1 | 1 | Required | No `/*` or `//` inside a comment | `main.c:288` | Delete the commented-out code |
| 21.5 | 1 | Required | Don't use `<signal.h>` | `retarget.c:14` | Remove the include |
| 16.3 | 1 | Required | Every `switch` case ends with `break` | `CAN_Motor.c:147` | See "Worth fixing" below |
| 10.6 | 1 | Required | Composite expression assigned to a wider type | `FDCAN.c:51` | See "Worth fixing" below |

## Worth fixing anyway

These two are not just style:

1. **`FDCAN.c:51` (rules 12.2, 10.6, 10.4):**
   ```c
   temp_identifier=(priority<<24)|(functionID<<16)|(destination<<8)|(source);
   ```
   `priority` is a `uint8_t` and `functionID` a `uint16_t`. C promotes them to
   signed `int` before shifting, so a `priority` of 0x80 or more, or a
   `functionID` of 0x8000 or more, overflows a signed `int`: undefined
   behaviour. With today's small values it works, but the fix is one line:
   ```c
   temp_identifier = ((uint32_t)priority << 24) | ((uint32_t)functionID << 16)
                   | ((uint32_t)destination << 8) | (uint32_t)source;
   ```
2. **`CAN_Motor.c:147` (rule 16.3):** `case PID_UPDATE_FUNCTIONID:` has no
   `break`, so it falls through into `default:`. It is harmless today because
   `default` only breaks, but any code later added to `default` would also run
   after every PID update. Add `break;` at the end of the case.

## Limits of this check

- **cppcheck is a free checker and covers part of MISRA C:2012**, not all of it.
  Commercial tools (Polyspace, Helix QAC, PC-lint) check more rules and are what
  a certification needs.
- **Without the official rule texts** the report shows rule numbers only. The
  rule texts come with the MISRA document from misra.org.uk; pass them with
  `--rule-texts=<file>` to get one-line descriptions in the output.
- **Some findings come from ST's macros** expanded inside rev8's lines
  (11.4, 7.3, part of 10.x and 11.3). Projects normally cover those with a
  documented project-wide deviation rather than changing ST's code.
- `main.c` includes the CubeMX-generated `MX_*_Init` functions, which account for
  part of its count.

## How to run it again

The MSI installer does not include the add-on scripts, so they were downloaded
from the cppcheck 2.23.0 repository (`addons/misra.py`, `misra_9.py`,
`cppcheckdata.py`) into a folder `<addons>`. From the rev8 project folder:

```powershell
# 1. Create .dump files (add an -I for every include folder)
& "C:\Program Files\Cppcheck\cppcheck.exe" --dump -q -DSTM32G431xx -DUSE_HAL_DRIVER `
  -ICore/Inc -IDrivers/STM32G4xx_HAL_Driver/Inc -IDrivers/CMSIS/Include `
  -IDrivers/CMSIS/Device/ST/STM32G4xx/Include -IDrivers/AS5x47PS ... `
  --platform=unix32 --std=c11 Core/Src/main.c Drivers/PID/PID.c ...

# 2. Run the MISRA add-on on the dumps
$env:PYTHONPATH = "<addons>"
python <addons>\misra.py Core/Src/main.c.dump Drivers/PID/PID.c.dump ...
```
