# Tire Temperature Sensor v3.0

Firmware for a board that measures tire temperature without contact, using the **MLX90621** thermal camera (16×4 pixels),
and sends the temperatures of 8 zones across the tire width on **CAN** every second.
The car has four boards, one per wheel (FL, FR, RL, RR); each transmits on its own CAN ID (see [Wheel position](#wheel-position)).

| | |
|---|---|
| **MCU** | STM32G0C1KCT (Cortex-M0+, 16 MHz from the internal HSI, see [Clock](#clock-why-hse-is-not-used)) |
| **Sensor** | MLX90621, I2C2 (SCL PA7, SDA PA12), addresses 0x50 (EEPROM) and 0x60 (RAM) |
| **CAN** | FDCAN1, isolated ADM3057E transceiver, 1 Mbit/s (required by the CAN library documentation) |
| **Diagnostics** | USART5 (PB0/PB1) through the ST-Link virtual COM port |

## Quick start

### 1. Get the project

```bash
git clone --recurse-submodules <repository-url>
```

### 2. Python environment

The CAN library generates code from DBC files with the `cantools` package, so the build fails without it.

**Windows (PowerShell)**

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

**Linux**

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### 3. Build

The commands are the same on both systems. Run them in the VS Code terminal with the STM32Cube extension,
with the Python environment active:

```bash
cube-cmake --preset Debug         # configure, on the first build
cube-cmake --build build/Debug    # compile
```

Output: `build/Debug/tire_temp_vs-code.elf`. Release build: `--preset Release` and `build/Release`.

Without the extension, install `arm-none-eabi-gcc`, CMake and Ninja, add them to `PATH`
and use `cmake` instead of `cube-cmake`.

> The CAN generator writes files into the sources of the `PUTM_EV_CAN_LIBRARY` submodule.
> Git may therefore show changes there after a build even though no code was edited.

### 4. Flashing

First end any debug session in VS Code, because it holds the ST-Link.

```bash
cube programmer -c port=SWD mode=UR -w build/Debug/tire_temp_vs-code.elf -v -rst
```

Without the extension, use `STM32_Programmer_CLI` from STM32CubeProgrammer with the same arguments.

## How the program works

Every 1000 ms:

1. Read a frame from the sensor: 64 pixels, the package temperature (PTAT) and the compensation pixel.
2. Convert to temperatures following the datasheet. Calibration coefficients from the sensor EEPROM are computed once at startup.
3. Split the 16 columns into **8 zones** (2 columns × 4 rows). In each zone the median is computed,
   pixels more than 10 °C colder than it are rejected (background, tire edge), and the median is computed again.
4. Send the CAN frame of this board's wheel (`PUTM_CAN_M.dbc`, sender `TIRE_TEMPERATURE_SENSOR`):

| Wheel | ID | Name in DBC | Signals |
|---|---|---|---|
| front left | `0x028` | `TireTemp_FL` | `tireTemp_FL_1` … `tireTemp_FL_8` |
| front right | `0x029` | `TireTemp_FR` | `tireTemp_FR_1` … `tireTemp_FR_8` |
| rear left | `0x02A` | `TireTemp_RL` | `tireTemp_RL_1` … `tireTemp_RL_8` |
| rear right | `0x02B` | `TireTemp_RR` | `tireTemp_RR_1` … `tireTemp_RR_8` |

All four frames have the same layout: 8 bytes, byte *n* = zone *n+1* in °C (0…254), **255 = error or no measurement**.

> The wheel is chosen at build time, see [Wheel position](#wheel-position). Without the option the build is **RR** (`0x02B`).

**Fault tolerance**

- Every I2C transfer has a timeout, and the I2C peripheral is reset after an error.
- After 3 failed measurements in a row the sensor is initialized again.
- A sensor brown-out is detected by the cleared POR flag in its configuration.
- **Watchdog (IWDG, ~4 s):** if the program hangs anywhere (main loop, boot, `Error_Handler`, HardFault),
  the MCU resets itself. The next boot shows `Reset : IWDG` and `[WARN] poprzedni reset wykonal watchdog`.
  See [Watchdog](#watchdog).

## Code structure

| File | Contents |
|---|---|
| `Core/Src/main.cpp` | main loop: measurement → zones → CAN |
| `Core/Src/tts_zones.c`, `Core/Inc/tts_zones.h` | pixels → 8 zones → CAN bytes |
| `Core/Src/tts_can.cpp`, `Core/Inc/tts_can.h` | transceiver (STBY), frame transmission, bus-off recovery |
| `Core/Src/mlx90621.c`, `Core/Inc/mlx90621.h` | sensor driver (I2C, calibration, calculations) |
| `Core/Src/diag.c` | UART diagnostics, new commands go into the `commands` table |
| `Core/Src/mcu_monitor.c`, `Core/Inc/mcu_monitor.h` | MCU VDD and temperature measurement via the ADC |
| `Core/Inc/main.h` | shared `tts` state and function declarations |
| `Core/Src/usart.c` | `SWAP` bit in USART5 (see [Connection](#connection)) |
| `Core/Src/tts_led.c`, `Core/Inc/tts_led.h` | status LEDs |
| `Core/Src/tts_wdg.c`, `Core/Inc/tts_wdg.h` | watchdog (IWDG) |
| `tools/tts_check.py` | PC test tool |

Our own code lives in `USER CODE` blocks, so regenerating from CubeMX does not delete it.

## Wheel position

Each board is built for one wheel. The firmware is the same for all four apart from the wheel setting
and the small per-wheel adjustments described below.

### Selecting the wheel

The wheel is a CMake option, `TTS_WHEEL` = `FL`, `FR`, `RL` or `RR` (default `RR`).
Build each wheel in its own directory, so the builds do not overwrite each other:

```bash
cube-cmake --preset Debug -B build/Debug-FR -DTTS_WHEEL=FR   # configure, once per wheel
cube-cmake --build build/Debug-FR
cube programmer -c port=SWD mode=UR -w build/Debug-FR/tire_temp_vs-code.elf -v -rst
```

`build/Debug` (plain `--preset Debug`) stays the RR build. CMake prints `Wheel: XX` when configuring.
The option defines `TTS_WHEEL_XX`, and `Core/Src/tts_can.cpp` picks from it the CAN ID
(`PUTM_CAN_M_TIRE_TEMP_XX_FRAME_ID`) and the message type `PUTM_CAN_M_tire_temp_xx_t`.
The types and IDs come from the CAN library generated from the DBC (`Core/Inc/PUTM_EV_CAN_LIBRARY`),
so the library must be at a version that contains all four `TIRE_TEMP_*` messages.

The board prints its wheel in the boot banner (`Kolo   : FR`) and in the `d` report (`CAN    : ID 0x029 (FR)`).

### Per-wheel checklist

1. Build for the wheel (`-DTTS_WHEEL=XX`, see above) and make the wheel-specific changes.
2. Build and flash (see [Quick start](#quick-start)).
3. Check on the UART: the `d` report shows `CAN    : ID 0x02?` with the ID of the right wheel.
4. Check on the bus (TSMaster / cangaroo) that the frame arrives with that ID and is decoded as `TireTemp_YY`.
5. **Zone orientation:** warm one edge of the tire (or hold a hand at one edge of the sensor's view)
   and note whether zone 1 is the inner or the outer edge. Left and right wheels are mirror images,
   so the same mounting gives opposite order on the two sides of the car.
6. Run `tools/tts_check.py check --wheel XX` (also checks the CAN ID) and record the board in the table below.
7. Label the board (and its connector) with the wheel.

### Boards in the car

Fill in when a board is assigned to a wheel. The UID is printed in the boot banner (`UID    :`) and by the `i` command.

| Wheel | ID | Board UID | Zone 1 = inner / outer edge | Firmware (commit) | Notes |
|---|---|---|---|---|---|
| FL | `0x028` | `20383945-30315018-002B005B` | not checked yet | `3702178` (2026-12-14) | `tts_check --wheel FL`: PASS 22/22 on the desk; this board had low VDD and sensor POR resets on 2026-12-10, fine now (VDD 3.24 V) |
| FR | `0x029` | `20383945-30315018-002A002A` | not checked yet | `d7060f0` + uncommitted wheel option (2026-12-14) | `tts_check --wheel FR`: PASS 22/22 on the desk |
| RL | `0x02A` | `20383945-30315018-0008001A` | not checked yet | `fe5097e` (2026-12-14) | `tts_check --wheel RL`: 21/22 PASS on the desk, **FAIL: VDD 3.03 V** (IC1 TAR5S33 outputs 3.0 V; earlier brown-out resets, now stable). Fix IC1 before use in the car |
| RR | `0x02B` | `20383945-30315018-001E004B` | not checked yet | `ed7badd` (2026-12-14) | `tts_check --wheel RR`: PASS 22/22 on the desk. The first board tested; until 2026-12-14 it ran `671f7c4`, which sends the same CAN frame |

### Wheel-specific changes

List every change that differs between wheels here, so the four builds can be reproduced later:

| Wheel | Change | File |
|---|---|---|
| all | CAN ID and message type, CMake option `TTS_WHEEL` (see above) | `CMakeLists.txt`, `Core/Src/tts_can.cpp` |
| | | |

## Status LEDs

The board has four LEDs in a column. The table lists them in the order they sit on the board, **top to bottom**.
LED colours depend on what was fitted on a given board, so the functions are given by position and designator only.

| Position | LED | Pin | Meaning |
|---|---|---|---|
| 1 (top) | D6 | PB8 | **blinks** (1 s on, 1 s off): the program is running and the sensor gives valid readings |
| 2 | D4 | PB7 | **on**: the last CAN frame was acknowledged by another node (CAN OK) |
| 3 | D2 | PB6 | **on**: CAN problem (no ACK, protocol error or bus-off) |
| 4 (bottom) | D5 | PD3 | **on**: sensor error (I2C, brown-out/POR, out-of-range readings); the CAN frame then carries 255 |

**After reset** the LEDs light one by one from the top (D6, D4, D2, D5), then all together for a moment, then go off.
This takes about 1.5 s and shows that every LED is fitted correctly. The UART command `l` repeats the test.

**Typical states**

| What you see | Meaning |
|---|---|
| D6 blinks, D2 on, D4 and D5 off | normal on the desk: no second CAN node acknowledges the frames |
| D6 blinks, D4 on, D2 and D5 off | normal in the car: sensor and CAN work |
| D5 on, D6 does not blink | sensor not working: check its 2.6 V supply and soldering |
| D5 and D2 on, the others off and nothing changes | firmware stopped (`Error_Handler` or HardFault); the cause is printed on the UART, a reset restarts the board |
| no LED lights, not even the test after reset | no 3.3 V supply or the program did not start |

**Hardware notes**

- Every LED has its anode on +3V3 through 1k5, so it lights when its pin is LOW (sheet `LEDs.kicad_sch`).
- The functions do not follow the net names on the schematic (`LED_OK`, `LED_ERR`, `ADRESS_INDICATOR_1/2`). They are assigned by position on the board.
- PD3 is not in the CubeMX project (`.ioc`); `TtsLed_Init()` configures it.
- The assignment is the `leds[]` table in `Core/Src/tts_led.c`.

## Watchdog

The independent watchdog (IWDG) runs from its own LSI oscillator (~32 kHz), so it works even if the main clock stops.

- It is started at the very beginning of `USER CODE 2`, before the LED test and the sensor init, so a hang during boot is covered too.
- The firmware refreshes it once per measurement cycle (start of the main loop), between boot steps,
  and before and after every UART command (`t`, `r` and `l` block for up to ~1.5 s).
- Timeout: `TTS_WDG_TIMEOUT_MS` = 4000 ms nominal. LSI tolerance (29.5…34 kHz) gives about 3.8…4.3 s.
  The longest normal gap between refreshes is about 2.6 s (sensor re-init ~1.1 s + rest of the cycle + wait for the next 1 s slot).
- After `Error_Handler` or HardFault the LEDs show the fault for ~4 s, then the board resets and starts again.
  The cause stays on the UART; the next banner shows `Reset : IWDG`.
- It is frozen while the debugger halts the core, so breakpoints do not reset the board.
- It is set up with registers in `tts_wdg.c`, not in CubeMX. **Do not enable IWDG in the `.ioc` as well.**
  Once started, it cannot be stopped until the next reset.

**Testing it:** the UART command `!` hangs the firmware without refreshing the watchdog and prints the elapsed time every 0.5 s.
After ~4 s the board must reset by itself and print the banner with `Reset : IWDG`. `tools/tts_check.py wdg` does this
and checks the result. Do not use `!` in the car: no CAN frames are sent for ~5 s.

What the watchdog does **not** cover: it resets the MCU only when the firmware stops running.
CAN problems while the program runs (no ACK, BUS-OFF) are handled by the CAN code itself (bus-off recovery),
and a board without power cannot reset itself.

## UART diagnostics

### Connection

The UART goes through the ST-Link (connector J3, STDC14), so no separate USB-UART adapter is needed.
Port settings: **115200, 8N1**, no flow control.

| | Port | Terminal |
|---|---|---|
| **Windows** | `COMx` (number in Device Manager) | PuTTY |
| **Linux** | `/dev/ttyACM0` | `picocom -b 115200 /dev/ttyACM0` |

> On PCB v3.0 the TX and RX lines are swapped at connector J3. The firmware swaps them back with the `SWAP` bit in USART5 (`usart.c`).
> On a board with a corrected PCB this part has to be removed.

### What the board sends on its own

The firmware messages are in Polish; the tables below explain them.

**After reset:** banner (MCU, UID, clocks, reset cause), I2C scan, sensor self-test and loop start.

**Every second:** heartbeat.

```
#12 t=13315 sens=OK Ta=27.4 bad=0 zones=20.6,21.5,22.3,22.6,22.6,23.1,22.7,22.5 CAN=ok(ok 13 fail 0) cyc=44ms
```

| Field | Meaning |
|---|---|
| `#12` | cycle number |
| `t` | time since start [ms] |
| `sens` | sensor state (`OK`, `I2C`, `TIMEOUT`, `POR`, `RANGE`…) |
| `Ta` | sensor temperature |
| `bad` | number of bad pixels |
| `zones` | 8 zones in °C |
| `CAN` | result of `Send()` |
| `cyc` | computation time in the cycle |

**Every 10 s:** the `STAN PLYTKI` (board status) report.

- supply voltage and MCU temperature
- sensor registers and POR flag
- pixel statistics and I2C error counters
- zones and CAN bytes
- CAN controller state (ERROR-ACTIVE/PASSIVE/BUS-OFF, TEC/REC counters, last error)

### Commands

Send a **single character**, without Enter. Commands work while the board is running.

| Key | Action |
|---|---|
| `h` | list of commands |
| `p` | ping, replies `pong` |
| `i` | banner: MCU, UID, clocks, reset cause |
| `s` | I2C bus scan |
| `d` | board status report now |
| `a` | auto-report every 10 s: off/on |
| `f` | 4×16 table of pixel temperatures and zones |
| `c` | sensor configuration and trim registers |
| `t` | sensor self-test ⚠️ |
| `r` | re-initialize the sensor in the next cycle ⚠️ |
| `q` / `n` | heartbeat: off / on |
| `v` / `w` | frame stream (`TA,` `TO,` `ZONES,` every second): on / off |
| `x` | machine-readable dump of one frame for `tts_check.py` |
| `l` | LED test: each LED in turn, then all together (~1.5 s) |
| `!` | watchdog test: the board hangs on purpose and must reset itself after ~4 s ⚠️ |

⚠️ `t` and `r` re-initialize the sensor, which takes about 1 s, so one CAN frame is not sent.
Better not to use them while driving. The other commands only affect what the board prints.

- **What cannot be changed over UART:** the CAN frame ID, the measurement period, the emissivity or the wheel position. These need a code change (see [Wheel position](#wheel-position)).
- **Settings are not saved.** After reset the defaults return: heartbeat and auto-report on, stream off.

> **Linux:** if you read the port with `cat`, first run `stty -F /dev/ttyACM0 115200 raw -echo`.
> Without it the system echoes the board's own messages back, and the board executes the letters in them as commands.

## Test tool

`tools/tts_check.py` talks to the board over the same UART, sends the commands from the table above and checks the replies.
It sends nothing on CAN. Close the terminal before running it, because only one program can have the port open.

The port is given with the `-p` option, before the command name. The default port in the script is a specific ST-Link on Linux,
so on Windows or with a different ST-Link the option is required.

```bash
python -m serial.tools.list_ports        # list available ports

python tools/tts_check.py -p COM5 check          # Windows
python tools/tts_check.py -p /dev/ttyACM0 check  # Linux
```

| Command | Action |
|---|---|
| `check` | full test (default) |
| `check --warm` | also tests the reaction to the warmth of a hand |
| `check --can` | board in the car: no ACK on CAN is a FAIL |
| `check --wheel FR` | also checks that the board transmits as that wheel (CAN ID) |
| `check --samples 20` | longer stability test |
| `wdg` | watchdog test: the board hangs on purpose (`!`) and must reset itself after ~4 s |
| `monitor` | live colored 4×16 view (Ctrl+C to quit) |
| `dump -o ee.bin` | save the sensor EEPROM to a file |

### What `check` verifies

| Stage | Check |
|---|---|
| Communication | ping/pong, correct MCU (DEVID 0x467) |
| I2C | sensor answers at 0x50 and 0x60 |
| Self-test | result of the test run by the firmware |
| Board state | VDD 3.3 V ±5%, MCU temperature, POR flag, CAN controller state |
| **Calculations** | the script computes the temperatures from scratch in Python using the datasheet formulas and compares them with the board's result (Ta, 64 pixels, zones, CAN bytes) |
| Stability | loop period 1000 ms ±20 ms, sensor OK in every cycle, computation time, zone noise |
| `--warm` | temperature rises by more than 3 °C when a hand is held in front of the sensor |

Each item gets **PASS**, **FAIL** or **WARN** (suspicious, but may be normal).
At the end the script prints `WYNIK: PASS/FAIL` (result) and exits with code 1 on failure.

- **WARN for CAN on the desk is normal.** Without a second node nobody acknowledges the frames and the controller goes ERROR-PASSIVE. In the car run the test with `--can`.
- **The script parses text from `diag.c`.** After changing firmware messages, the parsing in the script has to be updated too.

## Sensor supply (2.6 V) and I2C levels

The sensor runs from **2.6 V**, while the MCU and the I2C pull-ups run from **3.3 V**. This is correct and needs no level shifter.
Checked against the Melexis MLX90621 datasheet (rev. 3.0, 15 September 2016):

| Item on the board (PCB v3.0) | Datasheet |
|---|---|
| IC2 = MLX90621**ESF-BAB**, the "B" variant is calibrated for 2.6 V | "B = 2.6V" supply option; VDD 2.5…3.3 V, best performance at 2.6 V. Above 2.7 V an extra VDD compensation would be needed, so at 2.6 V the firmware does not need it |
| U2 MIC5306-2.6 LDO (from +3V3) → F4 → FB3 ferrite → sensor VDD; C48 22 µF at the LDO, C17 100 nF at the sensor | 100 nF ceramic close to VDD/VSS recommended (section 12) |
| R5/R6 4.7 kΩ pull-ups on SDA/SCL to **+3V3** | Section 11.1: the sensor may be supplied from 2.6 V (or even be unpowered) "with the I2C connection running at supply voltage of the MCU", MCU VDD = 2.5…5 V |
| 3.3 V logic high at the sensor | VIH ≥ 0.7·VDD = 1.82 V at 2.6 V |
| Sensor pulling SDA low | VOL ≤ 0.6 V at 6 mA. Here the pull-up current is only ~0.7 mA, so the low level stays well below the STM32 VIL (0.3·3.3 V ≈ 1 V) |

## Clock: why HSE is not used

The firmware runs from the internal **HSI (16 MHz)** even though the board has an external oscillator.
This is a deliberate decision, based on a test on real hardware.

**What is on the board.** Y1 is an **ABRACON ATX-11-F-32.000MHz**, a 32 MHz TCXO (not a plain crystal).
Its output (pad 3) goes straight to **PC14** (pin 2, `RCC_OSC_IN` in the LQFP-32 package, which has no PF0/PF1).
The same net also has C30 (6 pF to GND) and test point TP3. PC15 (`OSC OUT`) is not connected.
A ready-made oscillator like this can only be used with the HSE in **bypass** mode (external clock input).

**Why it does not work on PCB v3.0:**

- The ATX-11 output is a **clipped sine of only 0.8 Vpp (minimum)**, and the
  [datasheet](https://abracon.com/datasheets/ATX-11.pdf) states *"External DC-Cut Capacitor Required (1000 pF)"*.
  On the PCB the output is DC-coupled straight into PC14, without that capacitor.
- The STM32G0 HSE bypass input expects digital levels: below 0.3·VDD and above 0.7·VDD, i.e. about 1.3 Vpp at 3.3 V.
  A 0.8 Vpp clipped sine is outside this specification.

**Hardware test (2026-12-03).** A firmware build that tried HSE bypass (32 MHz → PLL /4 ×16 /8 = 16 MHz, with a fallback to HSI)
was flashed on the board. Result:

- the HSE never became ready (the `HSERDY` flag stayed at 0, also when enabled manually over SWD);
- PC14 configured as a digital input read `0` in 30 of 30 samples, so the MCU sees no clock edges at all.

The firmware therefore stays on HSI. It has not yet been checked with an oscilloscope (on TP3) whether the TCXO
oscillates at all or only its signal level is too low.

**Consequence for CAN.** With the current bit timing (1 Mbit/s, 16 tq per bit, Seg2 = 4, SJW = 4) the allowed clock
deviation of one node is about **0.98%**, while the HSI accuracy is about ±1% over temperature. This is at the limit:
on the desk it works, but in the car (temperature near the tire, more nodes) it may cause FORM/BIT errors.

**What the next PCB revision needs** (any one of these):

- an oscillator with a **CMOS output** (full 0…3.3 V swing) on PC14,
- a **crystal** between PC14 and PC15 with load capacitors (HSE in normal, non-bypass mode),
- a DC-cut capacitor plus a buffer/squarer in front of PC14.

**Notes for enabling the HSE in firmware later:**

- `HSE_VALUE` must be set on the `stm32cubemx` INTERFACE target in CMake
  (`target_compile_definitions(stm32cubemx INTERFACE HSE_VALUE=32000000UL)`).
  The HAL is built as a separate object library (`STM32_Drivers`), so a PRIVATE define on the main target
  does not reach `stm32g0xx_hal_rcc.c`, and the HAL would calculate every clock from 8 MHz.
- Keeping SYSCLK at 16 MHz (32 MHz /4 ×16 /8 from the PLL) leaves the CAN, I2C and UART timings unchanged.
- With the Clock Security System (CSS) enabled, a TCXO failure switches SYSCLK to HSI (also 16 MHz) and raises an NMI.
  `NMI_Handler` must then clear the CSS flag (`HAL_RCC_NMI_IRQHandler()`) and return,
  instead of ending up in the current `while (1)`.

## Troubleshooting

| Symptom | What to check |
|---|---|
| Silence on the UART | board power, ribbon cable to J3, `SWAP` in `usart.c`, port settings |
| `Nie moge otworzyc <port>` (cannot open port) | port number, another open terminal (e.g. PuTTY) |
| `tts_check.py` fails despite `pyserial` | conflict with the `serial` package: `pip uninstall serial` |
| `ST-LINK error (DEV_CONNECT_ERR)` when flashing | active debug session in VS Code, power (the programmer reports the voltage) |
| I2C scan: no devices | 2.6 V sensor supply, MLX90621 soldering, pull-ups R5/R6 |
| `sens=POR` | voltage drop on the sensor; the firmware re-initializes it by itself |
| `sens=RANGE` | unrealistic readings, e.g. a damaged sensor EEPROM |
| Frame arrives with the wrong ID / wrong wheel in TSMaster | board built for another wheel: check the `d` report and [Wheel position](#wheel-position) |
| Zone = 255 on CAN | the sensor does not work or the zone has no valid pixels |
| CAN: rising TEC, ERROR-PASSIVE | no second node or termination; in the car FORM/BIT errors may mean a clock problem (HSI, see [Clock](#clock-why-hse-is-not-used)) |
| `Reset : IWDG`, `[WARN] poprzedni reset wykonal watchdog` | the program hung for > ~4 s and the watchdog reset it; read the UART output before the reset (`!!!` lines from `Error_Handler`/HardFault) |
| `[WARN] CAN BUS-OFF` | BIT0/BIT1 errors: power and the isolated side of the transceiver, STBY level (PD0), wiring. The firmware restarts the controller by itself every 1…8 s |

## Known limitations

- The clock comes from the internal HSI (±1%), because the 32 MHz TCXO (Y1) cannot drive PC14 on PCB v3.0. See [Clock](#clock-why-hse-is-not-used).
