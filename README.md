# atmegavm — ATmega32 / ATmega328PB Virtual Workbench

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](CMakeLists.txt)
[![Platforms](https://img.shields.io/badge/Platforms-Windows%20x64%20%7C%20Linux%20x64-22c55e.svg)](.github/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Tests-1127%20passing-22c55e.svg)](tests/test_atmegavm.cpp)

A fast, standalone **Dual-MCU AVR microcontroller emulator (ATmega32 & ATmega328PB) & dynamic virtual breadboard** written in modern C++17 — with zero heavy external dependencies and no VM or browser runtime required.

It combines a cycle-accurate **AVR interpreter & interrupt controller**, a custom zero-dependency **x86-64 optimizing Basic-Block JIT compiler** (~1.3–1.6 BIPS / ~2.0–2.5 GHz effective AVR clock), direct **`.elf` / `.hex` / `.bin` loading** with automatic MCU detection, a full **SPiCboard v3** peripheral suite (Timer0–4, `SPI0` + `74HC595`, `TWI0` + `128×64 SSD1306` OLED, `USART0`, PWM LED brightness, ADC noise, `.vcd` logic-analyzer export), a declarative **JSON `.board` wiring system**, an **always-live 32-pin GPIO inspector**, a native cross-platform GUI (**Win32** on Windows, **GTK3** on Linux), and a clean open-source **C99 AVR firmware SDK**.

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

<details>
<summary><b>More screenshots: GPIO Auto (Bare-Chip Mode)</b></summary>

![GPIO Auto Mode](assets/screenshot_gpio_auto.png)

</details>

---

## Key Features

- **Dual-MCU AVR Core (ATmega32 @ 1 MHz & ATmega328PB @ 16 MHz)** (`src/vcpu.*`, `src/atmega32.*`, `src/vbus.*`, `src/vflash.*`, `src/vsram.*`)
  - 32 KB Flash (16K × 16-bit words), 2 KiB SRAM (`0x0060..0x085F` on ATmega32; extended I/O `0x0060..0x00FF` + SRAM `0x0100..0x08FF` on ATmega328PB), big-endian hardware stack, and exact `SREG` (`I T H S V N Z C`) semantics — including sticky-`Z` (`SBC`/`SBCI`/`CPC`), direct `S`-bit branching, and 2-word instruction skips (`CPSE`/`SBIC`/`SBIS`/`SBRS`/`SBRC`).
  - Covers the standard `avr-gcc` instruction set including all 16 `BRBS`/`BRBC` conditional branches, `SWAP`, `BSET`/`BCLR`, `BST`/`BLD`, `MUL`/`MULS`/`MULSU`/`FMUL`/`FMULS`/`FMULSU`, `IJMP`/`ICALL`/`RETI`, `SLEEP`, `LPM`, and indirect `X`/`Y`/`Z` addressing with displacement and pre/post-inc.
  - **Direct Firmware Loading** (`src/firmware_loader.*`): Loads **AVR ELF32** (`.elf`, respecting `PT_LOAD` LMA for `.data` and auto-detecting `atmega328pb` vs `atmega32` via `.note.gnu.avr.deviceinfo` or `.data` VMA), **Intel HEX** (`.hex`/`.ihex` with checksum validation), and raw `.bin`.
  - **Interrupts, Timers & `SLEEP`:** Lowest-vector-wins interrupt dispatch, exact 1-instruction `SEI`/`RETI` delay (so `sei; sleep` enters sleep before handling a pending IRQ), `SMCR.SE` idle fast-forward, **Timer0** (ATmega32 & ATmega328PB), **Timer1/2/3/4** (ATmega328PB, 8-bit & 16-bit Normal/CTC/PWM, atomic `TEMP` latch, W1C `TIFR`), **`INT0`/`INT1`** (all 4 edge/level modes), and **`PCINT0..3`**.
  - **Peripherals:** Bidirectional GPIO (`PORTA`–`PORTD` on ATmega32; `PORTB`–`PORTE` + `PINx` write-to-toggle on ATmega328PB), 10-bit `ADC` (`ADLAR`, `ADIF`, optional configurable ±LSB noise), `USART` / `USART0` (TX + 256-byte RX queue), **`SPI0` + `74HC595`** shift register (for multiplexed 2× 7-segment displays), **`TWI0` (I²C master) + `SSD1306` 128×64 OLED** (`0x3C`, horizontal/vertical/page addressing, inverse, remap/flip, scroll offset), and **`.vcd` waveform export** (`src/vcd_writer.*`) for GTKWave / PulseView.

- **Custom x86-64 Basic-Block JIT Compiler** (`src/vjit.*`)
  - Self-contained x86-64 machine-code emitter supporting both **Windows x64 (Win64 ABI)** and **Linux x86-64 (SysV AMD64 ABI)** — no LLVM, no asmjit, no external libraries.
  - **Host Register Caching:** Keeps the 5 hottest disjoint AVR 8-bit registers or 16-bit pairs (`r25:r24`, `X`, `Y`, `Z`) in host GPRs (`R13`, `R14`, `R15`, `RBP`, `R9`), with full slow-path coherence when `LDD`/`STD` aliases `0x00..0x1F`.
  - **ALU/CMP + `BRcc` Macro-Fusion & Tight Self-Loops:** Branches directly on host `EFLAGS` without writing `SREG`, hoists loop step budgets into host registers, and uses a speculative SRAM entry guard to eliminate per-iteration bounds checks while remaining 100% bit-exact even if `Y`/`Z` aliases `SREG` (`0x5F`).
  - **Backwards Dead-Flag Elimination & Carry Pass-Through:** Drops unused flag materializations and passes host `CF` directly across `ADD`→`ADC` and `SUB`→`ROR`.
  - **Direct Block Chaining** (`jmp rel32` backpatching), seamless C-fallback for I/O and rare opcodes, and automatic interpreter fallback on non-x64 hosts or strict W^X systems.

- **Dynamic Virtual Board GUI & Live GPIO Auto-Panel** (`src/gui/*`, `src/board_config.*`, `boards/*.board`)
  - Crisp `1120×700` software 2D renderer wrapped in native **Win32** (`user32`/`gdi32`/`comdlg32`) or **GTK3/Cairo**.
  - **Declarative `.board` JSON Layouts & 6 Built-In Presets:** Switch presets on the fly (`SPiCboard`, `Breadboard XL`, `GPIO Auto`, `SPiCboard v3`, `Ampel (v3)`, `Coffee (v3)`), load any `.board` JSON file, or place `<firmware>.board` next to `<firmware>.elf`/`.bin` for automatic discovery. Loading an ATmega328PB `.elf` automatically switches to `SPiCboard v3` + JIT.
  - **Flexible Components & Smooth PWM:** Cycle-weighted PWM LED brightness (with perceptual gamma and proper Hi-Z / weak pull-up handling so unconfigured active-low LEDs stay dark), `led_bar`s, momentary push buttons & latching toggle switches with external **Pull-Up / Pull-Down / Hi-Z**, freely wireable **Common-Anode & Common-Cathode 7-Segment displays** (plus `74HC595` multiplexed 2× 7-seg), `PA0..PA7` / `PC0..PC5` analog potentiometers/sensors, and an optional **2×-scaled `128×64` SSD1306 OLED** with a live **180° rotate button** (`ROT:0`/`ROT:180`, hotkey `O`, or `"oled_rotate_180": true` in `.board`).
  - **Toolbar Tools:** Toggle **`NOISE: ON/OFF`** (±2 LSB ADC noise), **`VCD: REC/OFF`** (records `atmegavm_trace.vcd` for GTKWave), **`JIT: ON/OFF`**, and **`CLK: 1 MHz` / `16 MHz` / `MAX`**.
  - **Always-Live 32-Pin GPIO Auto-Panel:** Displays `DDRx`/`PORTx`/`PINx`/`ADCSRA` live for every pin (`PA0..PD7` on ATmega32, `PB0..PE7` on ATmega328PB). Outputs glow green, pull-up inputs act as clickable GND buttons, and Hi-Z inputs cycle `Floating → HIGH → LOW` on click.
  - **4 Built-In Demos:** Launch straight into `SPiCboard`, `Breadboard XL`, `Hallo VM` (USART), or `JIT Bench` — no external firmware required.

- **Virtual Electrical Signal Bus** (`src/signal_bus.*`)
  - Multi-driver net resolution (`PinLevel` + `SignalNet`) with strong/weak/Hi-Z drive strengths, 0–5000 mV analog values, contention detection, and external-only listeners for bidirectional MCU pins.

- **Open-Source AVR Firmware SDK** (`firmware/libboard/`, `firmware/examples/`)
  - Clean C99 drivers for LEDs, buttons, ADC, multiplexed 7-segment displays, and USART, plus ready-to-compile example programs.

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
./build/atmegavm --board ampel program.elf                # Traffic-light skin (also: coffee, v3, breadboard, gpio)
./build/atmegavm --demo 2                                 # Breadboard XL (16 LEDs, 4x CC 7-Seg, PU/PD)
./build/atmegavm --board boards/custom_starter.board fw.bin
./build/atmegavm --demo 4 --jit --turbo                   # Jump straight into JIT MAX benchmark
```

**Shortcuts:** `Space` Run/Pause · `S` Single-Step · `R` Reset · `J` Toggle JIT · `T` Toggle 1/16 MHz / MAX · `B` Cycle Board Preset · `O` Rotate OLED 180° · `1`..`4` Board Buttons / Switches · `Esc` Quit

### Headless CLI Mode

```bash
./build/atmegavm --headless --jit --stats --max-steps 20000000 firmware.elf
./build/atmegavm --headless --mcu atmega328pb --adc-noise 2 --vcd trace.vcd --max-steps 5000000 firmware.hex
```

### Custom `.board` JSON Layouts

Place `<firmware>.board` next to `<firmware>.bin` (or pass `--board myboard.board`). Supports `//` and `/* */` comments, trailing commas, `led`, `led_bar`, `button`, `switch`, `seg7`, and `poti` components — see [`boards/custom_starter.board`](boards/custom_starter.board), [`boards/spicboard.board`](boards/spicboard.board), and [`boards/breadboard_xl.board`](boards/breadboard_xl.board).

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

---

## Releases & Verification

Tagged releases (`v*`) are built automatically on GitHub Actions by [`.github/workflows/release.yml`](.github/workflows/release.yml) only after verifying that both the annotated Git tag and the tagged commit carry a valid **FIDO2/SSH hardware signature** from a trusted key in [`.github/allowed_signers`](.github/allowed_signers) (primary and backup YubiKey).

Every release includes `SHA256SUMS.txt` and signed **GitHub Artifact Attestations** (Sigstore / SLSA build provenance) proving each archive was built directly from this repository and commit:

```bash
# 1. Verify GitHub build provenance (requires GitHub CLI)
gh attestation verify atmegavm-v0.1.0-windows-x64.zip --owner jokue
gh attestation verify atmegavm-v0.1.0-linux-x64.tar.gz --owner jokue

# 2. Verify SHA-256 checksums
sha256sum -c --ignore-missing SHA256SUMS.txt

# 3. Verify the release tag / commit signature against the repository's allowed_signers
git -c gpg.ssh.allowedSignersFile=.github/allowed_signers tag -v v0.1.0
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
  spicboard.board         Classic SPiCboard wiring (ATmega32, 8 active-low LEDs, 2x CA 7-Seg)
  spicboard_v3.board      SPiCboard v3 wiring (ATmega328PB @ 16 MHz, 74HC595, 128x64 OLED)
  breadboard_xl.board     16 active-high LEDs, 4x CC 7-Seg, PU/PD buttons & switches, 3x ADC
  custom_starter.board    Mixed active-high/low LEDs + static CC 7-Seg example
firmware/
  libboard/               Clean C99 AVR board SDK (LED, ADC, Button, 7-Seg, USART)
  examples/               Sample ATmega32 firmware programs
src/
  atmega32.{h,cpp}        Dual-MCU SoC (CPU, JIT, Flash, SRAM, IRQ dispatch, duty integration)
  firmware_loader.{h,cpp} AVR ELF32 (with auto-MCU detect), Intel HEX & raw .bin loader
  vcpu.{h,cpp}            AVR decoder, cycle-accurate interpreter, SLEEP & IRQ delay
  vjit.{h,cpp}            x86-64 Basic-Block JIT (Reg-Caching, Macro-Fusion, Chaining)
  vtimer.{h,cpp}          Generic 8-bit/16-bit AVR Timer0..4 (Normal/CTC/PWM, TEMP latch)
  vextint.{h,cpp}         INT0/INT1, PCINT0..3, SMCR & MCUSR
  vspi.{h,cpp}            SPI0 master + 74HC595 shift register helper
  vtwi.{h,cpp}            TWI0 I2C master controller
  ssd1306.{h,cpp}         128x64 monochrome SSD1306 OLED display (I2C 0x3C)
  vcd_writer.{h,cpp}      IEEE 1364 .vcd logic-analyzer tracer (GTKWave / PulseView)
  signal_bus.{h,cpp}      Virtual electrical net & pin-level resolution library
  board_config.{h,cpp}    Zero-dependency JSON .board parser & 6 built-in presets
  vbus.{h,cpp}            Memory & I/O bus router (supports extended I/O up to 0xFF)
  vflash.{h,cpp}          32 KB Flash ROM component
  vsram.{h,cpp}           2 KiB SRAM + register/I/O backing store
  portx.{h,cpp}           Bidirectional GPIO port (PORTx/DDRx/PINx, pull-ups, PIN toggle)
  vadc.{h,cpp}            10-bit ADC peripheral (ATmega32 & ATmega328PB, optional noise)
  vusart.{h,cpp}          USART / USART0 peripheral (TX + RX queue + IRQs)
  gui/
    spicboard_ui.{h,cpp}  Cross-platform virtual board UI, software 2D renderer, skins & OLED
    platform_win32.cpp    Native Win32 window & file picker backend
    platform_gtk3.cpp     Native Linux GTK3/Cairo window & file picker backend
tests/
  test_atmegavm.cpp       1127 unit, peripheral, regression & JIT differential fuzz tests
```

## License

Released under the [MIT License](LICENSE).
