# atmegavm — ATmega32 / ATmega328PB Virtual Workbench

[![Version](https://img.shields.io/badge/Version-0.2.0-0ea5e9.svg)](CMakeLists.txt)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](CMakeLists.txt)
[![Platforms](https://img.shields.io/badge/Platforms-Windows%20x64%20%7C%20Linux%20x64-22c55e.svg)](.github/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Tests-1991%20passing-22c55e.svg)](tests/test_atmegavm.cpp)

A fast, standalone **Dual-MCU AVR microcontroller emulator (ATmega32 & ATmega328PB) & dynamic virtual breadboard** written in modern C++17 — with zero heavy external dependencies and no VM or browser runtime required.

It combines a cycle-accurate **AVR interpreter & interrupt controller**, a custom zero-dependency **x86-64 optimizing Basic-Block JIT compiler** (~1.3–1.6 BIPS / ~2.0–2.5 GHz effective AVR clock), direct **`.elf` / `.hex` / `.bin` loading** with automatic MCU detection, a full **SPiCboard v3** and **Arduino Uno I²C** peripheral suite (Timer0–4, `SPI0` + `74HC595`, `TWI0` + `128×64 SSD1306` OLED, `PCF8574` LCD, `BME280`/`BMP280`, `BH1750`, `DS3231` RTC, `AT24C32`–`AT24C512` & internal 1 KiB EEPROM, `USART0`, PWM LED brightness, ADC noise, `.vcd` logic-analyzer export), an opt-in **STK500v1 / Optiboot upload & serial bridge**, a local **MCP server** (Streamable HTTP JSON-RPC 2.0) with a persistent **Settings** panel, a declarative **JSON `.board` wiring system**, an **always-live 32-pin GPIO inspector**, a native cross-platform GUI (**Win32** on Windows, **GTK3** on Linux), and a clean open-source **C99 AVR firmware SDK** plus an Arduino Uno I²C example.

> *Originally created as a university project in WS 2019/20 and later modernized, bug-fixed, extended with ATmega328PB support and an x86-64 JIT compiler, and rebuilt around a clean MIT-licensed signal bus, GUI, and firmware SDK.*

![atmegavm SPiCboard v3 Workbench](assets/screenshot_spicboard_v3.png)

---

## Screenshots

| SPiCboard Classic (ATmega32) | x86-64 JIT Benchmark (`CLK: MAX` Mode) |
|---|---|
| ![SPiCboard Classic](assets/screenshot_spicboard.png) | ![JIT Benchmark](assets/screenshot_jit_bench.png) |

| Breadboard XL (16 LEDs, 4× CC 7-Seg, PU/PD Switches) | Ampel (Traffic-Light Skin, ATmega328PB) |
|---|---|
| ![Breadboard XL](assets/screenshot_breadboard_xl.png) | ![Ampel Skin](assets/screenshot_ampel.png) |

| Arduino I²C Lab (LCD, OLED, BME280, BH1750, DS3231, AT24C32) | Barista Pro I²C (Arduino Uno Example, OLED + 20×4 LCD) |
|---|---|
| ![Arduino I2C Lab](assets/screenshot_arduino_i2c_lab.png) | ![Barista Pro I2C](assets/screenshot_barista_i2c.png) |

<details>
<summary><b>More screenshots: Settings & Local Services, GPIO Auto (Bare-Chip Mode)</b></summary>

| Settings & Local Services (MCP + Arduino TCP) | GPIO Auto (Bare-Chip Mode) |
|---|---|
| ![Settings Panel](assets/screenshot_settings_panel.png) | ![GPIO Auto Mode](assets/screenshot_gpio_auto.png) |

</details>

---

## Key Features

- **Dual-MCU AVR Core (ATmega32 @ 1 MHz & ATmega328PB @ 16 MHz)** (`src/vcpu.*`, `src/atmega32.*`, `src/vbus.*`, `src/vflash.*`, `src/vsram.*`)
  - 32 KB Flash (16K × 16-bit words), 2 KiB SRAM (`0x0060..0x085F` on ATmega32; extended I/O `0x0060..0x00FF` + SRAM `0x0100..0x08FF` on ATmega328PB), big-endian hardware stack, and exact `SREG` (`I T H S V N Z C`) semantics — including sticky-`Z` (`SBC`/`SBCI`/`CPC`), direct `S`-bit branching, and 2-word instruction skips (`CPSE`/`SBIC`/`SBIS`/`SBRS`/`SBRC`).
  - Covers the standard `avr-gcc` instruction set including all 16 `BRBS`/`BRBC` conditional branches, `SWAP`, `BSET`/`BCLR`, `BST`/`BLD`, `MUL`/`MULS`/`MULSU`/`FMUL`/`FMULS`/`FMULSU`, `IJMP`/`ICALL`/`RETI`, `SLEEP`, `LPM`, and indirect `X`/`Y`/`Z` addressing with displacement and pre/post-inc.
  - **Direct Firmware Loading** (`src/firmware_loader.*`): Loads **AVR ELF32** (`.elf`, respecting `PT_LOAD` LMA for `.data` and auto-detecting `atmega328pb` vs `atmega32` via `.note.gnu.avr.deviceinfo` or `.data` VMA), **Intel HEX** (`.hex`/`.ihex` with checksum validation), and raw `.bin`.
  - **Interrupts, Timers & `SLEEP`:** Lowest-vector-wins interrupt dispatch, exact 1-instruction `SEI`/`RETI` delay (so `sei; sleep` enters sleep before handling a pending IRQ), `SMCR.SE` idle fast-forward, **Timer0** (ATmega32 & ATmega328PB), **Timer1/2/3/4** (ATmega328PB, 8-bit & 16-bit Normal/CTC/PWM, atomic `TEMP` latch, W1C `TIFR`), **`INT0`/`INT1`** (all 4 edge/level modes), and **`PCINT0..3`**.
  - **Peripherals:** Bidirectional GPIO (`PORTA`–`PORTD` on ATmega32; `PORTB`–`PORTE` + `PINx` write-to-toggle on ATmega328PB), 1 KiB internal **`EEPROM`** (`EECR`/`EEDR`/`EEARL`/`EEARH`, preserves data across reset), 10-bit `ADC` (`ADLAR`, `ADIF`, optional configurable ±LSB noise), `USART` / `USART0` (TX + 256-byte RX queue, deferred `TXC0` completion so Arduino `HardwareSerial::flush()` works cleanly), **`SPI0` + `74HC595`** shift register (for multiplexed 2× 7-segment displays), **`TWI` / `TWI0` (I²C master with Repeated START + `--i2c-trace`)** with **`SSD1306` 128×64 OLED** (`0x3C`/`0x3D`), **`PCF8574` HD44780 LCD** (`16×2`/`20×4`), **`BME280`/`BMP280`**, **`BH1750`**, **`DS3231` RTC**, and **`AT24C32`–`AT24C512` EEPROM**, plus **`.vcd` waveform export** (`src/vcd_writer.*`) for GTKWave / PulseView.

- **Custom x86-64 Basic-Block JIT Compiler** (`src/vjit.*`)
  - Self-contained x86-64 machine-code emitter supporting both **Windows x64 (Win64 ABI)** and **Linux x86-64 (SysV AMD64 ABI)** — no LLVM, no asmjit, no external libraries.
  - **Host Register Caching:** Keeps the 5 hottest disjoint AVR 8-bit registers or 16-bit pairs (`r25:r24`, `X`, `Y`, `Z`) in host GPRs (`R13`, `R14`, `R15`, `RBP`, `R9`), with full slow-path coherence when `LDD`/`STD` aliases `0x00..0x1F`.
  - **ALU/CMP + `BRcc` Macro-Fusion & Tight Self-Loops:** Branches directly on host `EFLAGS` without writing `SREG`, hoists loop step budgets into host registers, and uses a speculative SRAM entry guard to eliminate per-iteration bounds checks while remaining 100% bit-exact even if `Y`/`Z` aliases `SREG` (`0x5F`).
  - **Backwards Dead-Flag Elimination & Carry Pass-Through:** Drops unused flag materializations and passes host `CF` directly across `ADD`→`ADC` and `SUB`→`ROR`.
  - **Direct Block Chaining** (`jmp rel32` backpatching), seamless C-fallback for I/O and rare opcodes, and automatic interpreter fallback on non-x64 hosts or strict W^X systems.

- **Dynamic Virtual Board GUI & Live GPIO Auto-Panel** (`src/gui/*`, `src/board_config.*`, `boards/*.board`)
  - Crisp `1120×700` software 2D renderer wrapped in native **Win32** (`user32`/`gdi32`/`comdlg32`) or **GTK3/Cairo**.
  - **Declarative `.board` JSON Layouts & 8 Built-In Presets:** Switch presets on the fly (`SPiCboard`, `Breadboard XL`, `GPIO Auto`, `SPiCboard v3`, `Ampel (v3)`, `Coffee (v3)`, `Arduino Uno`, `Arduino I2C Lab`), load any `.board` JSON file, or place `<firmware>.board` next to `<firmware>.elf`/`.bin` for automatic discovery. Loading an ATmega328PB `.elf` automatically switches to `SPiCboard v3` + JIT (or `Arduino Uno` for `atmega328p`).
  - **Flexible Components & Smooth PWM:** Cycle-weighted PWM LED brightness (with perceptual gamma and proper Hi-Z / weak pull-up handling so unconfigured active-low LEDs stay dark), `led_bar`s, momentary push buttons & latching toggle switches with external **Pull-Up / Pull-Down / Hi-Z**, freely wireable **Common-Anode & Common-Cathode 7-Segment displays** (plus `74HC595` multiplexed 2× 7-seg), `PA0..PA7` / `PC0..PC5` analog potentiometers/sensors, and an optional **2×-scaled `128×64` SSD1306 OLED** with a live **180° rotate button** (`ROT:0`/`ROT:180`, hotkey `O`, or `"oled_rotate_180": true` in `.board`).
  - **Toolbar Tools:** Toggle **`NOISE: ON/OFF`** (±2 LSB ADC noise), **`VCD: REC/OFF`** (records `atmegavm_trace.vcd` for GTKWave), **`JIT: ON/OFF`**, **`CLK: 1 MHz` / `16 MHz` / `MAX`**, and **`SETTINGS`** (`,`) for local MCP / Arduino TCP bridges and saved defaults.
  - **Always-Live 32-Pin GPIO Auto-Panel:** Displays `DDRx`/`PORTx`/`PINx`/`ADCSRA` live for every pin (`PA0..PD7` on ATmega32, `PB0..PE7` on ATmega328PB). Outputs glow green, pull-up inputs act as clickable GND buttons, and Hi-Z inputs cycle `Floating → HIGH → LOW` on click.
  - **4 Built-In Demos:** Launch straight into `SPiCboard`, `Breadboard XL`, `Hallo VM` (USART), or `JIT Bench` — no external firmware required.

- **Virtual Electrical Signal Bus** (`src/signal_bus.*`)
  - Multi-driver net resolution (`PinLevel` + `SignalNet`) with strong/weak/Hi-Z drive strengths, 0–5000 mV analog values, contention detection, and external-only listeners for bidirectional MCU pins.

- **Open-Source AVR Firmware SDK & Arduino Example** (`firmware/libboard/`, `firmware/examples/`)
  - Clean C99 drivers for LEDs, buttons, ADC, multiplexed 7-segment displays, and USART, ready-to-compile ATmega32 examples, plus the standalone **Barista Pro I²C** Arduino Uno sketch (`firmware/examples/coffee_barista/coffee_barista.ino`, zero external libraries).

---

## Performance

Measured on a 13.9M-instruction AVR compute kernel (nested 24-bit loop + SRAM `LDD`/`STD` + 16-bit `ADD`/`ADC` checksum + `SBIW`/`BRNE`) with bit-for-bit verification of `PC`, `SP`, `SREG`, `R0..R31`, and all 2 KiB SRAM against the interpreter (`atmegavm_tests`):

| Mode / Platform | Interpreter | x86-64 JIT | Effective AVR Clock* | Speedup |
|---|---:|---:|---:|---:|
| **Windows x64** (MSVC 2022, `/O2`, benchmark) | ~16–32 MIPS | **~1,250–1,505 MIPS** | **~2.0–2.4 GHz** | **~45–117×** |
| **Linux x64** (WSL2 Ubuntu, GCC `-O2`, benchmark) | ~21–40 MIPS | **~1,325–1,615 MIPS** | **~2.1–2.5 GHz** | **~37–64×** |
| **Windows x64 GUI** (`JIT: ON` + `CLK: MAX`, live render) | — | **~1,130–1,475 MIPS** | **~1.8–2.3 GHz** | — |

*\* Real ATmega32 hardware executes ~1.57 clock cycles per instruction on this mix (a physical 16 MHz ATmega32 delivers ≈ 10 MIPS). Actual numbers depend on host CPU clock, thermal headroom, and whether `--headless` or GUI mode is used.*

**How to get maximum speed:**
- **In the GUI:** Select **Demo 4: JIT Bench** (or your own `.bin`), enable **`JIT: ON`** (`J`), and enable **`CLK: MAX`** (`T`). The event loop spins continuously with ~30 Hz throttled redraws so >90% of CPU time goes straight into JIT execution.
- **Peak bare-metal speed (CLI):** Run headless to skip all GUI rendering and event-loop overhead:
  ```bash
  ./atmegavm --headless --jit --stats --max-steps 1000000000 firmware.bin
  ```

---

## Building

### Windows (CMake + MSVC, native Win32 GUI)

Requires Visual Studio 2022 (or Build Tools for VS 2022) with CMake and Ninja — zero external libraries needed:

```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Headless-only build (no GUI):

```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DATMEGAVM_GUI_BACKEND=none
```

### Linux (Makefile or CMake, native GTK3 GUI)

Install `g++`, `make`, and optionally `libgtk-3-dev` + `pkg-config` for the GUI:

```bash
# Option A: Standalone Makefile (works without CMake)
make -f Makefile.linux -j4
make -f Makefile.linux test

# Headless-only Linux build:
make -f Makefile.linux GUI=0 -j4

# Option B: CMake
cmake -B build-linux -DCMAKE_BUILD_TYPE=Release
cmake --build build-linux -j
ctest --test-dir build-linux --output-on-failure
```

### Optional: Building AVR Firmware Examples

Requires `avr-gcc`, `avr-libc`, and `binutils-avr` (`avr-objcopy`):

```bash
make -C firmware
```

---

## Usage

### Interactive GUI Mode

Launch directly (starts with built-in Demo 1 — no `.bin` file required):

```bash
./build/atmegavm                                          # Windows: .\build\atmegavm.exe
./build/atmegavm program.elf                              # Auto-detects ATmega328PB -> SPiCboard v3 + JIT
./build/atmegavm --board ampel program.elf                # Presets: spicboard, v3, ampel, coffee, breadboard, gpio, uno, uno_i2c
./build/atmegavm --demo 2                                 # Breadboard XL (16 LEDs, 4x CC 7-Seg, PU/PD)
./build/atmegavm --board boards/custom_starter.board fw.bin
./build/atmegavm --board boards/arduino_coffee_barista.board --mcp-port 7742 --jit coffee_barista.ino.hex
./build/atmegavm --demo 4 --jit --turbo                   # Jump straight into JIT MAX benchmark
```

**Shortcuts:** `Space` Run/Pause · `S` Single-Step · `R` Reset · `J` Toggle JIT · `T` Toggle 1/16 MHz / MAX · `B` Cycle Board Preset · `W` Toggle Auto-Reload · `O` Rotate OLED 180° · `,` Settings · `1`..`4` Board Buttons / Switches · `Esc` Close Settings / Quit

### Headless CLI Mode

```bash
./build/atmegavm --headless --jit --stats --max-steps 20000000 firmware.elf
./build/atmegavm --headless --mcu atmega328pb --adc-noise 2 --vcd trace.vcd --max-steps 5000000 firmware.hex
```

### Custom `.board` JSON Layouts

Place `<firmware>.board` next to `<firmware>.bin` (or pass `--board myboard.board`). Supports `//` and `/* */` comments, trailing commas, `led`, `led_bar`, `button`, `switch`, `seg7`, `poti`, and I²C components (`oled`/`ssd1306`, `lcd1602`/`lcd2004`/`lcd_i2c`, `bme280`/`bmp280`, `bh1750`, `ds3231`, `at24c`/`eeprom_i2c`) — see [`boards/custom_starter.board`](boards/custom_starter.board), [`boards/spicboard.board`](boards/spicboard.board), [`boards/breadboard_xl.board`](boards/breadboard_xl.board), [`boards/arduino_uno.board`](boards/arduino_uno.board), [`boards/arduino_uno_i2c.board`](boards/arduino_uno_i2c.board), and [`boards/arduino_coffee_barista.board`](boards/arduino_coffee_barista.board).

```json
{
  "name": "My Board",
  "components": [
    { "type": "led", "label": "RUN", "pin": "PA7", "active": "high", "color": "#22c55e" },
    { "type": "button", "label": "BTN", "pin": "PD2", "pull": "up", "mode": "momentary", "key": "1" },
    { "type": "switch", "label": "MODE", "pin": "PD4", "pull": "down", "mode": "toggle", "key": "2" },
    { "type": "poti", "label": "ADC0", "pin": "PA0", "initial": 50 }
  ]
}
```

### Arduino Uno & Arduino IDE Integration

`atmegavm` includes a built-in **Arduino Uno** preset (`--board uno` or [`boards/arduino_uno.board`](boards/arduino_uno.board), ATmega328P-compatible @ 16 MHz with onboard `L` on `D13`/`PB5`, all 6 hardware PWM pins `D3~/D5~/D6~/D9~/D10~/D11~` via `COMnA/B` for `analogWrite()`, buttons on `D2`/`D4`, and analog inputs `A0`/`A1`) and an **Arduino I2C Lab** preset (`--board uno_i2c` / [`boards/arduino_uno_i2c.board`](boards/arduino_uno_i2c.board)) with a `16×2` `PCF8574` LCD (`0x27`), `SSD1306` OLED (`0x3C`), `BME280` (`0x76`, live `TEMP`/`HUM` sliders), `BH1750` (`0x23`, live `LUX` slider), `DS3231` RTC (`0x68`, host wall-clock time), and `AT24C32` EEPROM (`0x50`) — plus internal 1 KiB AVR `EEPROM` (`EEPROM.h` / `<avr/eeprom.h>`). Pass `--i2c-trace` to inspect decoded `Wire.h` transactions.

1. **Zero-driver auto-reload (Arduino IDE):** Load the exported `.hex`/`.elf` once (or pass it on the CLI). Every time you press `Ctrl+Alt+S` (*Sketch → Export Compiled Binary*), `atmegavm` automatically reloads and resets (toggle with `W` or disable with `--no-watch`).
2. **Direct upload via `avrdude` + Serial Monitor (opt-in STK500v1 / Optiboot):**
   - **Loopback TCP (Windows & Linux, no drivers, bound strictly to `127.0.0.1`):**
     ```bash
     ./atmegavm --board uno --arduino-tcp 4000
     avrdude -c arduino -p atmega328p -P net:127.0.0.1:4000 -D -U flash:w:sketch.ino.hex:i
     ```
   - **Linux PTY (no root/drivers):**
     ```bash
     ./atmegavm --board uno --arduino-pty /tmp/ttyAtmegavm
     avrdude -c arduino -p atmega328p -P /tmp/ttyAtmegavm -b 115200 -D -U flash:w:sketch.ino.hex:i
     ```
   - **Windows virtual COM port (e.g. `com0com` pair `COM10 <-> COM11`):**
     ```powershell
     .\build\atmegavm.exe --board uno --arduino-serial COM10
     # Then select Arduino Uno + COM11 in the Arduino IDE (Upload & Serial Monitor work on the same port).
     ```
   All three bridges are strictly opt-in; when omitted, `atmegavm` opens no sockets, PTYs, or serial ports.

#### Example: Barista Pro I²C Coffee Machine Simulator

[`firmware/examples/coffee_barista/coffee_barista.ino`](firmware/examples/coffee_barista/coffee_barista.ino) paired with [`boards/arduino_coffee_barista.board`](boards/arduino_coffee_barista.board) is a self-contained Arduino Uno (`ATmega328P @ 16 MHz`) demo using only `Wire.h` (400 kHz) and `avr/pgmspace.h` — no third-party libraries required. It drives four I²C devices on `A4`/`A5` (`20×4` blue LCD at `0x27`, `128×64` SSD1306 OLED at `0x3C`, `AT24C32` EEPROM at `0x50` storing the persistent `BAR1` cup counter/tank/favorite drink with XOR checksum, and `DS3231` RTC at `0x68`), six status/PWM LEDs (`PWR`, `HEAT`, `READY`, `BREW`, `STEAM`, `WATER`), and four controls: `[1] DRINK` (`D2`), `[2] STR` (`D4`, 1–3 beans or refill when low), `[3] BREW` (`D7`), and `[4] STEAM` toggle switch (`D12`).

```bash
# Compile with arduino-cli (or open directly in the Arduino IDE as Arduino Uno)
arduino-cli compile --fqbn arduino:avr:uno --output-dir build/coffee firmware/examples/coffee_barista

# Launch in atmegavm (with optional MCP server for live agent control)
./build/atmegavm --board boards/arduino_coffee_barista.board --mcp-port 7742 --jit build/coffee/coffee_barista.ino.hex
```

It also accepts newline-terminated commands over `Serial` (`115200 8N1`): `STATUS`, `DRINK`, `STR`, `BREW`, `REFILL`, and `HELP`.

![Barista Pro I2C Brewing Cappuccino](assets/screenshot_barista_brewing.png)

### Local MCP Server & Settings Panel (AI Agent Live Testing)

`atmegavm` ships with an opt-in, zero-dependency **MCP server** (Streamable HTTP JSON-RPC 2.0, `protocolVersion` `2025-03-26`, `POST /mcp` + `GET /health`, `Mcp-Session-Id` session header) bound strictly to **`127.0.0.1`** with `Host` and `Origin` DNS-rebinding checks (`403 Forbidden` for non-loopback headers). All tool schemas follow strict JSON Schema (every `array` declares `items`, every `object` declares `properties`, including `write_memory.bytes` and `screenshot.rect.{x,y,w,h}`) and work cleanly with Gemini, Claude, and Codex MCP clients.

```bash
# Live GUI (watch the agent interact in real time) — or enable via the SETTINGS button (hotkey ','):
./atmegavm --board uno_i2c --mcp-port 7742 --arduino-tcp 4000

# Headless (full board presets, I2C peripherals & PNG screenshots, no window):
./atmegavm --headless --board uno_i2c --mcp-port 7742
```

Example MCP client configuration:

```json
{
  "mcpServers": {
    "atmegavm": {
      "url": "http://127.0.0.1:7742/mcp"
    }
  }
}
```

> **Note:** `step` and `set_button` with `pulse_cycles` pause free-run to execute deterministically; call `control` with `{"action": "run"}` afterward to resume live real-time ticking in the GUI. `set_button` with `pressed`/`toggle` (without `pulse_cycles`) and `usart_send` keep free-run running.

<details>
<summary><b>MCP Reference: 24 Tools & 6 Resources</b></summary>

| Category | Tools |
|---|---|
| **Execution & State** | `get_state`, `step` (`count` / `cycles` / `ms`, optional `jit` & `include_state`), `control` (`run`, `pause`, `reset`, `set_jit`, `set_turbo`, `set_mcu`, `set_adc_noise`, `set_oled_rotate`, `set_i2c_trace`, `set_auto_reload`) |
| **Registers & Memory** | `get_registers`, `set_register`, `read_memory`, `write_memory` (`sram`, `flash` read-only, `eeprom`, `at24c`, `io`; accepts `hex` string or `bytes` integer array `0..255`) |
| **Boards & Firmware** | `list_boards`, `set_board` (`spec`, `preset` `0..7`, or inline `json`), `load_firmware` (`path`, `ihex`, `base64`, or `demo` `1..4`, optional `pause`) |
| **Outputs & Displays** | `get_leds`, `get_seg7`, `get_lcd`, `get_oled` (optional `ascii: true` in `braille` 64×16 or `ascii` 64×32 mode) |
| **Inputs, I²C & USART** | `set_button` (`index`/`label`, `pressed`, `toggle`, or `pulse_cycles`), `set_analog`, `set_sensor` (`bme280`, `bh1750`, `ds3231`), `set_gpio`, `usart_read`, `usart_send`, `get_i2c_state`, `i2c_transfer` |
| **Capture & Trace** | `screenshot` (`region`: `full`, `pcb`, `leds`, `seg7`, `lcd`, `oled`, `i2c`, `gpio`, `console`, `cpu`, `settings`, or custom `rect: {x, y, w, h}`, optional `scale`), `vcd_control` (`status`, `start`, `stop`) |

**Resources (`resources/read`):** `atmegavm://state`, `atmegavm://registers`, `atmegavm://seg7`, `atmegavm://leds`, `atmegavm://lcd` (`application/json`), and `atmegavm://usart` (`text/plain`).

</details>

Open **SETTINGS** (toolbar or `,`, default ports: MCP `7742`, Arduino TCP `4000`) to toggle the MCP server and Arduino TCP bridge, edit their loopback ports, adjust MCU/JIT/clock/ADC noise/auto-reload/I²C trace/OLED rotation, and save defaults (`mcp_enabled`, `mcp_port`, `arduino_tcp_enabled`, `arduino_tcp_port`, `adc_noise_lsb`, `auto_reload`, `i2c_trace`, `oled_rotate_180`) to `%APPDATA%\atmegavm\settings.cfg` on Windows or `$XDG_CONFIG_HOME/atmegavm/settings.cfg` (`~/.config/atmegavm/settings.cfg`) on Linux.

---

## Releases & Verification

Tagged releases (`v*`) are built automatically on GitHub Actions by [`.github/workflows/release.yml`](.github/workflows/release.yml) only after verifying that both the annotated Git tag and the tagged commit carry a valid **FIDO2/SSH hardware signature** from a trusted key in [`.github/allowed_signers`](.github/allowed_signers) (primary and backup YubiKey).

Every release includes `SHA256SUMS.txt` and signed **GitHub Artifact Attestations** (Sigstore / SLSA build provenance) proving each archive was built directly from this repository and commit:

```bash
# 1. Verify GitHub build provenance (requires GitHub CLI)
gh attestation verify atmegavm-v0.2.0-windows-x64.zip --owner jokue
gh attestation verify atmegavm-v0.2.0-linux-x64.tar.gz --owner jokue

# 2. Verify SHA-256 checksums
sha256sum -c --ignore-missing SHA256SUMS.txt

# 3. Verify the release tag / commit signature against the repository's allowed_signers
git -c gpg.ssh.allowedSignersFile=.github/allowed_signers tag -v v0.2.0
git -c gpg.ssh.allowedSignersFile=.github/allowed_signers verify-commit HEAD
```

*(Note: Windows binaries are not Authenticode-signed yet, so Windows SmartScreen may show an "unknown publisher" prompt; verify the archive with `gh attestation verify` before running. For optional extra signing of `SHA256SUMS.txt` with your YubiKey, `ssh-keygen -Y verify -f .github/allowed_signers -I 7059927+jokue@users.noreply.github.com -n file -s SHA256SUMS.txt.sig < SHA256SUMS.txt` is also supported.)*

---

## Project Layout

```text
.github/
  allowed_signers         Trusted YubiKey public keys for commit/tag/checksum verification
  workflows/
    ci.yml                Continuous integration (Linux x64, Windows x64, avr-gcc firmware)
    release.yml           Signed-tag release builds with SHA256SUMS & build provenance attestations
assets/                   App screenshots (used in README)
boards/
  spicboard.board               Classic SPiCboard wiring (ATmega32, 8 active-low LEDs, 2x CA 7-Seg)
  spicboard_v3.board            SPiCboard v3 wiring (ATmega328PB @ 16 MHz, 74HC595, 128x64 OLED)
  breadboard_xl.board           16 active-high LEDs, 4x CC 7-Seg, PU/PD buttons & switches, 3x ADC
  custom_starter.board          Mixed active-high/low LEDs + static CC 7-Seg example
  arduino_uno.board             Arduino Uno wiring (ATmega328P-compat @ 16 MHz, D13 LED, 6x PWM)
  arduino_uno_i2c.board         Arduino I2C Lab (LCD 16x2, OLED, BME280, BH1750, DS3231, AT24C32)
  arduino_coffee_barista.board  Barista Pro I2C coffee-machine simulator board (coffee skin)
firmware/
  libboard/                     Clean C99 AVR board SDK (LED, ADC, Button, 7-Seg, USART)
  examples/                     Sample ATmega32 C99 programs + Arduino Uno coffee_barista/ sketch
src/
  atmega32.{h,cpp}              Dual-MCU SoC (CPU, JIT, Flash, SRAM, EEPROM, IRQ & duty integration)
  firmware_loader.{h,cpp}       AVR ELF32 (with auto-MCU detect), Intel HEX & raw .bin loader
  vcpu.{h,cpp}                  AVR decoder, cycle-accurate interpreter, SLEEP & IRQ delay
  vjit.{h,cpp}                  x86-64 Basic-Block JIT (Reg-Caching, Macro-Fusion, Chaining)
  vtimer.{h,cpp}                Generic 8-bit/16-bit AVR Timer0..4 (Normal/CTC/PWM, COMnA/B)
  vextint.{h,cpp}               INT0/INT1, PCINT0..3, SMCR & MCUSR
  vspi.{h,cpp}                  SPI0 master + 74HC595 shift register helper
  vtwi.{h,cpp}                  TWI0 I2C master controller (with Repeated START & trace hooks)
  veeprom.{h,cpp}               Internal 1 KiB AVR EEPROM (EECR/EEDR/EEARL/EEARH)
  i2c_devices.{h,cpp}           PCF8574 LCD, BME280/BMP280, BH1750, DS3231 RTC & AT24C EEPROM
  ssd1306.{h,cpp}               128x64 monochrome SSD1306 OLED display (I2C 0x3C)
  stk500.{h,cpp}                STK500v1 / Optiboot virtual bootloader state machine
  arduino_link.{h,cpp}          Opt-in loopback TCP, Linux PTY & serial bridge for avrdude/UART
  mcp_server.{h,cpp}            Loopback-only Streamable HTTP MCP server (24 tools, 6 resources)
  json_lite.{h,cpp}             Zero-dependency RFC 8259 JSON parser/serializer + base64/hex
  png_encode.{h,cpp}            Compact zero-dependency RGB24 PNG encoder for MCP screenshots
  app_settings.{h,cpp}          Persistent GUI settings.cfg loader/saver (Win/Linux paths)
  vcd_writer.{h,cpp}            IEEE 1364 .vcd logic-analyzer tracer (GTKWave / PulseView)
  signal_bus.{h,cpp}            Virtual electrical net & pin-level resolution library
  board_config.{h,cpp}          Zero-dependency JSON .board parser & 8 built-in presets
  vbus.{h,cpp}                  Memory & I/O bus router (supports extended I/O up to 0xFF)
  vflash.{h,cpp}                32 KB Flash ROM component
  vsram.{h,cpp}                 2 KiB SRAM + register/I/O backing store
  portx.{h,cpp}                 Bidirectional GPIO port (PORTx/DDRx/PINx, pull-ups, PIN toggle)
  vadc.{h,cpp}                  10-bit ADC peripheral (ATmega32 & ATmega328PB, optional noise)
  vusart.{h,cpp}                USART / USART0 peripheral (TX + RX queue, IRQs, deferred TXC0)
  gui/
    spicboard_ui.{h,cpp}        Cross-platform virtual board UI, software 2D renderer, skins & OLED
    platform_win32.cpp          Native Win32 window & file picker backend
    platform_gtk3.cpp           Native Linux GTK3/Cairo window & file picker backend
tests/
  test_atmegavm.cpp             1991 unit, peripheral, regression, MCP & JIT differential fuzz tests
```

## License

Released under the [MIT License](LICENSE).
