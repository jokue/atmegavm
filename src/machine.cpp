#include "machine.h"
#include "app_settings.h"
#include "arduino_link.h"
#include "gui/spicboard_ui.h"
#include "mcp_server.h"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

// SpicboardUi is pure software-rendered and available in both GUI and headless MCP modes.

namespace {

void handle_sigint(int) {
    end.store(true, std::memory_order_relaxed);
}

bool parse_int_arg(const char *s, int min_v, int max_v, int &out) {
    if (!s || *s == '\0') return false;
    errno = 0;
    char *endp = nullptr;
    long long v = std::strtoll(s, &endp, 10);
    if (errno != 0 || !endp || *endp != '\0' || v < min_v || v > max_v) {
        return false;
    }
    out = static_cast<int>(v);
    return true;
}

bool parse_u64_arg(const char *s, uint64_t &out) {
    if (!s || *s == '\0' || *s == '-') return false;
    errno = 0;
    char *endp = nullptr;
    unsigned long long v = std::strtoull(s, &endp, 10);
    if (errno != 0 || !endp || *endp != '\0') {
        return false;
    }
    out = static_cast<uint64_t>(v);
    return true;
}

void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [options] [firmware.elf|.hex|.bin]\n"
            "Options:\n"
            "  --jit               Enable x86-64 Basic-Block JIT compiler\n"
            "  --headless          Run in CLI mode without GUI window\n"
            "  --mcu <model>       Select MCU (atmega32|atmega328p|atmega328pb; auto-detected from .elf)\n"
            "  --board <spec>      Board preset (spicboard|spicboard3|uno|uno_i2c|breadboard|ampel|coffee|gpio) or .board\n"
            "  --demo <1..4>       Start GUI with built-in demo (1=SPiC, 2=Breadboard XL, 3=USART, 4=JIT)\n"
            "  --turbo             Start GUI in uncapped MAX clock mode\n"
            "  --no-watch          Disable automatic reload when the loaded firmware file changes\n"
            "  --arduino-tcp <P>   Opt-in STK500v1 + serial bridge on 127.0.0.1:<P> (avrdude -P net:...)\n"
            "  --arduino-serial D  Opt-in STK500v1 + serial bridge on COM/tty device D (115200 8N1)\n"
            "  --arduino-pty <L>   Opt-in STK500v1 + serial PTY on Linux (symlink L, or 'auto')\n"
            "  --mcp-port <P>      Opt-in local MCP server (HTTP POST /mcp) on 127.0.0.1:<P>\n"
            "  --adc-noise <lsb>   Simulate ADC noise (+/- N LSB, default 0)\n"
            "  --vcd <file.vcd>    Record GPIO/IRQ logic-analyzer trace in VCD format\n"
            "  --i2c-trace         Log decoded I2C/TWI transactions (GUI console or headless stderr)\n"
            "  --max-steps <N>     Stop headless run after N AVR instructions\n"
            "  --stats             Print MIPS and JIT telemetry to stderr (headless mode)\n"
            "  -h, --help          Show this help message\n",
            prog);
}

} // namespace

machine &machine::get_instance() {
    static machine instance;
    return instance;
}

void machine::start(int *argc, char **args) {
    _argc = argc;
    _args = args;

    std::signal(SIGINT, handle_sigint);

    bool use_gui = false;
#ifdef ATMEGAVM_GUI_MODERN
    use_gui = true;
#endif
    bool use_jit = false;
    bool turbo = false;
    bool show_stats = false;
    bool no_watch = false;
    bool i2c_trace = false;
    bool adc_noise_set = false;
    int demo_idx = -1;
    uint64_t max_steps = 0; // 0 = unlimited
    int adc_noise = 0;
    int mcp_port = 0;
    int arduino_tcp_port = 0;
    std::string arduino_serial;
    std::string arduino_pty;
    bool use_arduino_pty = false;
    std::string path_str;
    std::string board_spec;
    std::string mcu_spec;
    std::string vcd_path;

    for (int i = 1; i < *argc; ++i) {
        if (std::strcmp(args[i], "--headless") == 0) {
            use_gui = false;
        } else if (std::strcmp(args[i], "--jit") == 0) {
            use_jit = true;
        } else if (std::strcmp(args[i], "--turbo") == 0) {
            turbo = true;
        } else if (std::strcmp(args[i], "--stats") == 0) {
            show_stats = true;
        } else if (std::strcmp(args[i], "--no-watch") == 0) {
            no_watch = true;
        } else if (std::strcmp(args[i], "--i2c-trace") == 0) {
            i2c_trace = true;
        } else if (std::strcmp(args[i], "--arduino-tcp") == 0 && i + 1 < *argc) {
            if (!parse_int_arg(args[++i], 1, 65535, arduino_tcp_port)) {
                fprintf(stderr, "atmegavm: invalid --arduino-tcp '%s' (expected 1..65535)\n", args[i]);
                return;
            }
        } else if (std::strcmp(args[i], "--mcp-port") == 0 && i + 1 < *argc) {
            if (!parse_int_arg(args[++i], 1, 65535, mcp_port)) {
                fprintf(stderr, "atmegavm: invalid --mcp-port '%s' (expected 1..65535)\n", args[i]);
                return;
            }
        } else if (std::strcmp(args[i], "--arduino-serial") == 0 && i + 1 < *argc) {
            arduino_serial = args[++i];
        } else if (std::strcmp(args[i], "--arduino-pty") == 0 && i + 1 < *argc) {
            use_arduino_pty = true;
            std::string sym = args[++i];
            if (sym != "auto") arduino_pty = sym;
        } else if (std::strcmp(args[i], "--mcu") == 0 && i + 1 < *argc) {
            mcu_spec = args[++i];
        } else if (std::strcmp(args[i], "--board") == 0 && i + 1 < *argc) {
            board_spec = args[++i];
        } else if (std::strcmp(args[i], "--vcd") == 0 && i + 1 < *argc) {
            vcd_path = args[++i];
        } else if (std::strcmp(args[i], "--adc-noise") == 0 && i + 1 < *argc) {
            if (!parse_int_arg(args[++i], 0, 16, adc_noise)) {
                fprintf(stderr, "atmegavm: invalid --adc-noise '%s' (expected 0..16)\n", args[i]);
                return;
            }
            adc_noise_set = true;
        } else if (std::strcmp(args[i], "--demo") == 0 && i + 1 < *argc) {
            int demo_num = 0;
            if (!parse_int_arg(args[++i], 1, 4, demo_num)) {
                fprintf(stderr, "atmegavm: invalid --demo '%s' (expected 1..4)\n", args[i]);
                return;
            }
            demo_idx = demo_num - 1;
        } else if (std::strcmp(args[i], "--max-steps") == 0 && i + 1 < *argc) {
            if (!parse_u64_arg(args[++i], max_steps)) {
                fprintf(stderr, "atmegavm: invalid --max-steps '%s' (expected unsigned integer)\n", args[i]);
                return;
            }
        } else if (std::strcmp(args[i], "-h") == 0 || std::strcmp(args[i], "--help") == 0) {
            print_usage(args[0]);
            return;
        } else if (args[i][0] == '-' && args[i][1] == '-') {
            fprintf(stderr, "atmegavm: unknown option '%s'\n", args[i]);
            print_usage(args[0]);
            return;
        } else {
            path_str = args[i];
        }
    }

    if (use_jit && !vjit::is_supported()) {
        fprintf(stderr, "atmegavm: --jit requested, but x86-64 JIT is not supported on this host; falling back to interpreter.\n");
        use_jit = false;
    }

    atmegavm::ArduinoLink arduino_link;
    const bool want_arduino_link = (arduino_tcp_port > 0) || !arduino_serial.empty() || use_arduino_pty;
    auto open_arduino_link = [&]() -> bool {
        if (!want_arduino_link) return true;
        std::string err;
        bool ok = false;
        if (arduino_tcp_port > 0) ok = arduino_link.open_tcp(static_cast<uint16_t>(arduino_tcp_port), err);
        else if (!arduino_serial.empty()) ok = arduino_link.open_serial(arduino_serial, err);
        else ok = arduino_link.open_pty(arduino_pty, err);
        if (!ok) {
            fprintf(stderr, "atmegavm: %s\n", err.c_str());
            return false;
        }
        int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now().time_since_epoch()).count();
        arduino_link.arm_bootloader(now_ms, 2000, false);
        fprintf(stderr, "atmegavm: Arduino STK500v1 + serial link listening on %s\n",
                arduino_link.endpoint().c_str());
        return true;
    };
    auto parse_mcu = [](const std::string &s, McuModel &out) -> bool {
        if (s == "atmega328pb" || s == "328pb" || s == "atmega328p" || s == "328p") {
            out = McuModel::ATmega328PB;
            return true;
        }
        if (s == "atmega32" || s == "m32") {
            out = McuModel::ATmega32;
            return true;
        }
        return false;
    };

#ifdef ATMEGAVM_GUI_MODERN
    if (use_gui) {
        atmegavm::AppSettings saved{};
        std::string cfg_err;
        (void) atmegavm::load_app_settings(atmegavm::default_settings_path(), saved, cfg_err);

        const bool ext_arduino = !arduino_serial.empty() || use_arduino_pty;
        const bool eff_ard_tcp = (arduino_tcp_port > 0) || (!ext_arduino && saved.arduino_tcp_enabled);
        const uint16_t eff_ard_port = static_cast<uint16_t>((arduino_tcp_port > 0) ? arduino_tcp_port : saved.arduino_tcp_port);
        const bool eff_mcp = (mcp_port > 0) || saved.mcp_enabled;
        const uint16_t eff_mcp_port = static_cast<uint16_t>((mcp_port > 0) ? mcp_port : saved.mcp_port);
        const int eff_noise = adc_noise_set ? adc_noise : static_cast<int>(saved.adc_noise_lsb);
        const bool eff_i2c_trace = i2c_trace || saved.i2c_trace;

        if (ext_arduino && !open_arduino_link()) {
            return;
        }
        SpicboardUi ui;
        UiCallbacks cb{};
        atmegavm::McpServer mcp(&ui);
        SpicboardUi::McpUiStatus mcp_st{};
        mcp_st.port = eff_mcp_port;
        SpicboardUi::ArduinoUiStatus ard_st{};
        ard_st.port = eff_ard_port;
        ard_st.external_transport = ext_arduino;

        ui.set_auto_reload(no_watch ? false : saved.auto_reload);
        if (eff_i2c_trace) {
            ui.set_i2c_trace(true);
        }

        ui.set_open_file_handler([&cb]() -> std::string {
            return cb.request_open_file ? cb.request_open_file() : std::string{};
        });
        ui.set_open_board_handler([&cb]() -> std::string {
            return cb.request_open_board ? cb.request_open_board() : std::string{};
        });
        ui.set_save_vcd_handler([&cb]() -> std::string {
            return cb.request_save_vcd ? cb.request_save_vcd() : std::string{};
        });

        auto apply_mcp = [&](bool enable, uint16_t port) {
            mcp.stop();
            mcp_st.port = port;
            mcp_st.error.clear();
            if (enable) {
                std::string err;
                if (mcp.start(port, err)) {
                    mcp_st.enabled = true;
                    mcp_st.listening = true;
                    mcp_st.port = mcp.bound_port();
                    mcp_st.requests = mcp.request_count();
                    fprintf(stderr, "atmegavm: MCP server listening on %s\n", mcp.endpoint().c_str());
                    ui.append_log("[MCP] Listening on " + mcp.endpoint() + "\n");
                } else {
                    mcp_st.enabled = false;
                    mcp_st.listening = false;
                    mcp_st.error = err;
                    fprintf(stderr, "atmegavm: MCP start failed: %s\n", err.c_str());
                    ui.append_log("[MCP ERR] " + err + "\n");
                }
            } else {
                mcp_st.enabled = false;
                mcp_st.listening = false;
                ui.append_log("[MCP] Stopped\n");
            }
            ui.set_mcp_status(mcp_st);
        };

        auto apply_arduino_tcp = [&](bool enable, uint16_t port) {
            if (ext_arduino) return;
            ui.set_arduino_link(nullptr);
            arduino_link.close();
            ard_st.port = port;
            ard_st.error.clear();
            ard_st.endpoint.clear();
            if (enable) {
                std::string err;
                if (arduino_link.open_tcp(port, err)) {
                    int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                         std::chrono::steady_clock::now().time_since_epoch()).count();
                    arduino_link.arm_bootloader(now_ms, 2000, false);
                    ui.set_arduino_link(&arduino_link);
                    ard_st.enabled = true;
                    ard_st.port = arduino_link.bound_port();
                    ard_st.endpoint = arduino_link.endpoint();
                    fprintf(stderr, "atmegavm: Arduino STK500v1 + serial link listening on %s\n",
                            arduino_link.endpoint().c_str());
                    ui.append_log("[ARDUINO] STK500v1 + serial ready on " + arduino_link.endpoint() + "\n");
                } else {
                    ard_st.enabled = false;
                    ard_st.error = err;
                    fprintf(stderr, "atmegavm: %s\n", err.c_str());
                    ui.append_log("[ARDUINO ERR] " + err + "\n");
                }
            } else {
                ard_st.enabled = false;
                ui.append_log("[ARDUINO] TCP bridge stopped\n");
            }
            ui.set_arduino_status(ard_st);
        };

        ui.set_on_apply_mcp(apply_mcp);
        ui.set_on_apply_arduino_tcp(apply_arduino_tcp);
        ui.set_on_save_settings([&ui](std::string &msg) -> bool {
            std::string err;
            const std::string p = atmegavm::default_settings_path();
            if (atmegavm::save_app_settings(p, ui.export_settings(), err)) {
                msg = "Saved defaults to settings.cfg";
                return true;
            }
            msg = err;
            return false;
        });

        if (!board_spec.empty()) {
            if (!ui.load_board_spec(board_spec)) {
                fprintf(stderr, "atmegavm: failed to load --board '%s'\n", board_spec.c_str());
            }
        } else if ((want_arduino_link || eff_ard_tcp) && path_str.empty() && demo_idx < 0) {
            ui.load_board_spec("uno");
        }

        if (!path_str.empty()) {
            ui.load_binary_file(path_str);
        } else if (demo_idx >= 0 && demo_idx <= 3) {
            ui.load_builtin_demo(demo_idx);
            if (!board_spec.empty()) {
                ui.load_board_spec(board_spec);
            }
        }
        if (saved.oled_rotate_180 && !ui.board_config().oled_rotate_180) {
            ui.set_oled_rotate_180(true);
        }
        if (use_jit) {
            ui.set_use_jit(true);
        }
        if (turbo) {
            ui.set_turbo(true);
        }
        if (eff_noise > 0) {
            ui.set_adc_noise(static_cast<uint8_t>(eff_noise > 16 ? 16 : eff_noise));
        }
        if (!mcu_spec.empty() && ui.mcu()) {
            McuModel requested = McuModel::ATmega32;
            if (parse_mcu(mcu_spec, requested)) {
                ui.set_mcu_model(requested);
            } else {
                fprintf(stderr, "atmegavm: unknown --mcu '%s' (expected atmega32|atmega328p|atmega328pb)\n",
                        mcu_spec.c_str());
                return;
            }
        }
        if (ext_arduino && arduino_link.is_open()) {
            ui.set_arduino_link(&arduino_link);
            ard_st.enabled = true;
            ard_st.endpoint = arduino_link.endpoint();
            ui.set_arduino_status(ard_st);
            ui.append_log("[ARDUINO] STK500v1 + serial ready on " + arduino_link.endpoint() + "\n");
        } else if (eff_ard_tcp) {
            apply_arduino_tcp(true, eff_ard_port);
        } else {
            ui.set_arduino_status(ard_st);
        }
        if (eff_mcp) {
            apply_mcp(true, eff_mcp_port);
        } else {
            ui.set_mcp_status(mcp_st);
        }
        if (!vcd_path.empty() && ui.mcu()) {
            if (!ui.mcu()->start_vcd(vcd_path)) {
                fprintf(stderr, "atmegavm: failed to open VCD output '%s'\n", vcd_path.c_str());
            }
        }

        int64_t last_mcp_poll_ns = 0;
        cb.on_event = [&ui](const UiEvent &ev) { ui.handle_event(ev); };
        cb.on_tick  = [&ui, &mcp, &mcp_st, &last_mcp_poll_ns]() {
            if (mcp.is_listening()) {
                int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch()).count();
                if (!ui.is_turbo_running() || (now_ns - last_mcp_poll_ns) >= 2000000LL) {
                    last_mcp_poll_ns = now_ns;
                    if (mcp.poll(now_ns / 1000000LL)) {
                        mcp_st.requests = mcp.request_count();
                        ui.set_mcp_status(mcp_st);
                    }
                }
            }
            ui.tick_frame();
        };
        cb.get_pixels       = [&ui]() { return ui.pixels(); };
        cb.get_width        = [&ui]() { return ui.width(); };
        cb.get_height       = [&ui]() { return ui.height(); };
        cb.is_turbo_running = [&ui]() { return ui.is_turbo_running(); };
        cb.consume_dirty    = [&ui]() { return ui.consume_dirty(); };
        cb.on_escape        = [&ui]() { return ui.handle_escape(); };

        run_platform_gui("atmegavm - ATmega32 Virtual Workbench", ui.width(), ui.height(), cb);
        mcp.stop();
        ui.set_arduino_link(nullptr);
        arduino_link.close();
        return;
    }
#else
    (void) use_gui;
    (void) adc_noise_set;
#endif

    // Headless workbench MCP server mode (full board presets, I2C peripherals & PNG screenshots, no window)
    if (mcp_port > 0) {
        if (!open_arduino_link()) {
            return;
        }
        SpicboardUi ui;
        if (no_watch) ui.set_auto_reload(false);
        if (i2c_trace) ui.set_i2c_trace(true);
        if (!board_spec.empty()) {
            if (!ui.load_board_spec(board_spec)) {
                fprintf(stderr, "atmegavm: failed to load --board '%s'\n", board_spec.c_str());
            }
        } else if (want_arduino_link && path_str.empty() && demo_idx < 0) {
            ui.load_board_spec("uno");
        }
        if (!path_str.empty()) {
            if (!ui.load_binary_file(path_str)) {
                return;
            }
        } else if (demo_idx >= 0 && demo_idx <= 3) {
            ui.load_builtin_demo(demo_idx);
            if (!board_spec.empty()) ui.load_board_spec(board_spec);
        } else {
            // Stay paused until a client loads firmware or uploads via STK500v1
            ui.set_running(false);
        }
        if (use_jit) ui.set_use_jit(true);
        if (turbo) ui.set_turbo(true);
        if (adc_noise > 0) ui.set_adc_noise(static_cast<uint8_t>(adc_noise > 16 ? 16 : adc_noise));
        if (!mcu_spec.empty() && ui.mcu()) {
            McuModel requested = McuModel::ATmega32;
            if (!parse_mcu(mcu_spec, requested)) {
                fprintf(stderr, "atmegavm: unknown --mcu '%s' (expected atmega32|atmega328p|atmega328pb)\n",
                        mcu_spec.c_str());
                return;
            }
            ui.set_mcu_model(requested);
        }
        if (arduino_link.is_open()) {
            ui.set_arduino_link(&arduino_link);
        }
        if (!vcd_path.empty() && ui.mcu()) {
            (void) ui.mcu()->start_vcd(vcd_path);
        }
        atmegavm::McpServer mcp(&ui);
        std::string merr;
        if (!mcp.start(static_cast<uint16_t>(mcp_port), merr)) {
            fprintf(stderr, "atmegavm: MCP start failed: %s\n", merr.c_str());
            ui.set_arduino_link(nullptr);
            return;
        }
        fprintf(stderr, "atmegavm: MCP server listening on %s (headless)\n", mcp.endpoint().c_str());
        fflush(stderr);
        while (!end.load(std::memory_order_relaxed)) {
            int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch()).count();
            bool handled = mcp.poll(now_ms);
            if (arduino_link.is_open()) arduino_link.poll(now_ms);
            if (ui.is_running() && !(arduino_link.is_open() && arduino_link.is_programming())) {
                ui.tick_frame();
            } else {
                ui.check_auto_reload(now_ms * 1000000LL);
            }
            if (!handled && !ui.is_turbo_running()) {
#ifdef _WIN32
                Sleep(2);
#else
                usleep(2000);
#endif
            }
        }
        mcp.stop();
        ui.set_arduino_link(nullptr);
        arduino_link.close();
        return;
    }

    (void) turbo;
    (void) no_watch;
    (void) demo_idx;
    (void) board_spec;

    if (path_str.empty() && !want_arduino_link) {
        fprintf(stderr, "atmegavm: no firmware (.elf/.hex/.bin) specified for headless mode.\n");
        print_usage(args[0]);
        return;
    }

    McuModel init_model = want_arduino_link ? McuModel::ATmega328PB : McuModel::ATmega32;
    if (!mcu_spec.empty() && !parse_mcu(mcu_spec, init_model)) {
        fprintf(stderr, "atmegavm: unknown --mcu '%s' (expected atmega32|atmega328p|atmega328pb)\n",
                mcu_spec.c_str());
        return;
    }
    if (!open_arduino_link()) {
        return;
    }
    _msoc = std::make_unique<atmega32>(init_model);
    _msoc->init();
    if (adc_noise > 0) {
        _msoc->set_adc_noise_lsb(static_cast<uint8_t>(adc_noise > 16 ? 16 : adc_noise));
    }
    if (i2c_trace) {
        _msoc->set_i2c_trace_callback([](const std::string &line) {
            fprintf(stderr, "[I2C] %s\n", line.c_str());
        });
    }
    bool has_firmware = false;
    if (!path_str.empty()) {
        std::string load_err;
        if (!_msoc->load_firmware(path_str.c_str(), &load_err, /*auto_switch_mcu=*/mcu_spec.empty())) {
            fprintf(stderr, "atmegavm: %s\n", load_err.c_str());
            return;
        }
        has_firmware = true;
    }
    if (arduino_link.is_open()) {
        auto &bl = arduino_link.bootloader();
        if (_msoc->is_328pb()) bl.set_signature(0x1Eu, 0x95u, 0x0Fu);
        else bl.set_signature(0x1Eu, 0x95u, 0x02u);
        bl.set_flash_reader([this](size_t byte_addr) -> uint8_t {
            uint16_t w = _msoc->cpu()->fetch_flash_word(static_cast<uint16_t>((byte_addr >> 1u) & 0x3FFFu));
            return (byte_addr & 1u) ? static_cast<uint8_t>(w >> 8u) : static_cast<uint8_t>(w & 0xFFu);
        });
        bl.set_flash_commit([this, &has_firmware](const std::vector<uint8_t> &img) {
            _msoc->reset();
            _msoc->flash_bytes(img.data(), img.size());
            has_firmware = !img.empty();
            fprintf(stderr, "atmegavm: STK500v1 flashed %zu bytes\n", img.size());
        });
        bl.set_reset_callback([this]() { _msoc->reset(); });
        bl.set_uart_rx([this](uint8_t b) {
            if (_msoc->usart()) _msoc->usart()->push_rx_byte(b);
        });
        _msoc->set_tx_callback([&arduino_link](uint8_t v) {
            arduino_link.send_mcu_tx(v);
            int out_ch = ((v >= 0x20u && v <= 0x7Eu) || v == '\n' || v == '\r' || v == '\t')
                             ? static_cast<int>(v) : '?';
            putchar(out_ch);
            fflush(stdout);
        });
    }
    struct TxCleanupGuard {
        atmega32 *soc;
        ~TxCleanupGuard() {
            if (soc) {
                soc->set_tx_callback(nullptr);
                soc->set_i2c_trace_callback(nullptr);
            }
        }
    } tx_guard{_msoc.get()};
    (void) tx_guard;
    if (!vcd_path.empty() && !_msoc->start_vcd(vcd_path)) {
        fprintf(stderr, "atmegavm: failed to open VCD output '%s'\n", vcd_path.c_str());
    }

    uint64_t op_counter = 0;
    uint64_t total_steps = 0;
    auto run_start = std::chrono::steady_clock::now();
    auto stats_start = run_start;

    uint64_t poll_div = 0;
    while (!end.load(std::memory_order_relaxed)) {
        if (arduino_link.is_open() && (use_jit || !has_firmware || arduino_link.is_programming() || (poll_div++ & 0xFFu) == 0u)) {
            int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch()).count();
            arduino_link.poll(now_ms);
            if (!has_firmware || arduino_link.is_programming()) {
#ifdef _WIN32
                Sleep(1);
#else
                usleep(1000);
#endif
                continue;
            }
        }
        uint64_t steps_this_iter = 0;
        if (use_jit) {
            uint64_t remaining = (max_steps > 0) ? (max_steps - total_steps) : 65536u;
            if (max_steps > 0 && remaining < static_cast<uint64_t>(vjit::kMaxBlockInsns)) {
                _msoc->step();
                steps_this_iter = 1;
            } else {
                int32_t chunk = static_cast<int32_t>(
                    (remaining > 65536u)
                        ? 65536u
                        : (max_steps > 0 ? (remaining - vjit::kMaxBlockInsns + 1u) : 65536u));
                if (chunk < 1) chunk = 1;
                steps_this_iter = _msoc->step_jit(chunk);
                if (steps_this_iter == 0u) {
                    break;
                }
            }
        } else {
            _msoc->step();
            steps_this_iter = 1;
        }

        op_counter += steps_this_iter;
        total_steps += steps_this_iter;

        if (max_steps > 0 && total_steps >= max_steps) {
            break;
        }

        if (use_jit || (total_steps & 0xFFFu) == 0u) {
            auto now = std::chrono::steady_clock::now();
            if (show_stats && (now - stats_start) >= std::chrono::seconds(1)) {
                stats_start = now;
                fprintf(stderr, "%llu IPS\r", static_cast<unsigned long long>(op_counter));
                op_counter = 0;
            }
        }
    }

    fflush(stdout);

    if (show_stats) {
        auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - run_start).count();
        double secs = (elapsed_us > 0) ? (static_cast<double>(elapsed_us) / 1e6) : 1e-6;
        double mips = (static_cast<double>(total_steps) / secs) / 1e6;
        fprintf(stderr, "\n[%s] %llu steps in %.4f s (%.2f MIPS)\n",
                use_jit ? "JIT" : "Interpreter",
                static_cast<unsigned long long>(total_steps), secs, mips);
        if (use_jit && _msoc->jit()) {
            const JitStats &st = _msoc->jit()->stats();
            fprintf(stderr,
                    "[JIT] blocks=%llu, code=%llu B, native=%llu, fallback=%llu, "
                    "dfe=%llu, fused=%llu, reg_cache=%llu, self_loops=%llu, chained=%llu\n",
                    static_cast<unsigned long long>(st.compiled_blocks),
                    static_cast<unsigned long long>(st.code_bytes_used),
                    static_cast<unsigned long long>(st.native_insns_compiled),
                    static_cast<unsigned long long>(st.fallback_insns_compiled),
                    static_cast<unsigned long long>(st.dead_flags_elided),
                    static_cast<unsigned long long>(st.fused_branches),
                    static_cast<unsigned long long>(st.cached_regs_allocated),
                    static_cast<unsigned long long>(st.self_loops_optimized),
                    static_cast<unsigned long long>(st.patched_jumps));
        }
    }

    _msoc.reset();
}
