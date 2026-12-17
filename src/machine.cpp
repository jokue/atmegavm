#include "machine.h"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifdef ATMEGAVM_GUI_MODERN
#include "gui/spicboard_ui.h"
#endif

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
            "  --mcu <model>       Select MCU (atmega32|atmega328pb; auto-detected from .elf)\n"
            "  --board <spec>      Board preset (spicboard|spicboard3|breadboard|ampel|coffee|gpio) or .board\n"
            "  --demo <1..4>       Start GUI with built-in demo (1=SPiC, 2=Breadboard XL, 3=USART, 4=JIT)\n"
            "  --turbo             Start GUI in uncapped MAX clock mode\n"
            "  --adc-noise <lsb>   Simulate ADC noise (+/- N LSB, default 0)\n"
            "  --vcd <file.vcd>    Record GPIO/IRQ logic-analyzer trace in VCD format\n"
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
    int demo_idx = -1;
    uint64_t max_steps = 0; // 0 = unlimited
    int adc_noise = 0;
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

#ifdef ATMEGAVM_GUI_MODERN
    if (use_gui) {
        SpicboardUi ui;
        UiCallbacks cb{};

        ui.set_open_file_handler([&cb]() -> std::string {
            return cb.request_open_file ? cb.request_open_file() : std::string{};
        });
        ui.set_open_board_handler([&cb]() -> std::string {
            return cb.request_open_board ? cb.request_open_board() : std::string{};
        });
        ui.set_save_vcd_handler([&cb]() -> std::string {
            return cb.request_save_vcd ? cb.request_save_vcd() : std::string{};
        });

        if (!board_spec.empty()) {
            if (!ui.load_board_spec(board_spec)) {
                fprintf(stderr, "atmegavm: failed to load --board '%s'\n", board_spec.c_str());
            }
        }

        if (!path_str.empty()) {
            ui.load_binary_file(path_str);
        } else if (demo_idx >= 0 && demo_idx <= 3) {
            ui.load_builtin_demo(demo_idx);
            if (!board_spec.empty()) {
                ui.load_board_spec(board_spec);
            }
        }
        if (use_jit) {
            ui.set_use_jit(true);
        }
        if (turbo) {
            ui.set_turbo(true);
        }
        if (adc_noise > 0) {
            ui.set_adc_noise(static_cast<uint8_t>(adc_noise > 16 ? 16 : adc_noise));
        }
        if (!mcu_spec.empty() && ui.mcu()) {
            if (mcu_spec == "atmega328pb" || mcu_spec == "328pb") {
                ui.set_mcu_model(McuModel::ATmega328PB);
            } else if (mcu_spec == "atmega32" || mcu_spec == "m32") {
                ui.set_mcu_model(McuModel::ATmega32);
            } else {
                fprintf(stderr, "atmegavm: unknown --mcu '%s' (expected atmega32|atmega328pb)\n",
                        mcu_spec.c_str());
                return;
            }
        }
        if (!vcd_path.empty() && ui.mcu()) {
            if (!ui.mcu()->start_vcd(vcd_path)) {
                fprintf(stderr, "atmegavm: failed to open VCD output '%s'\n", vcd_path.c_str());
            }
        }

        cb.on_event         = [&ui](const UiEvent &ev) { ui.handle_event(ev); };
        cb.on_tick          = [&ui]() { ui.tick_frame(); };
        cb.get_pixels       = [&ui]() { return ui.pixels(); };
        cb.get_width        = [&ui]() { return ui.width(); };
        cb.get_height       = [&ui]() { return ui.height(); };
        cb.is_turbo_running = [&ui]() { return ui.is_turbo_running(); };
        cb.consume_dirty    = [&ui]() { return ui.consume_dirty(); };

        run_platform_gui("atmegavm - ATmega32 Virtual Workbench", ui.width(), ui.height(), cb);
        return;
    }
#else
    (void) use_gui;
    (void) turbo;
    (void) demo_idx;
    (void) board_spec;
#endif

    if (path_str.empty()) {
        fprintf(stderr, "atmegavm: no firmware (.elf/.hex/.bin) specified for headless mode.\n");
        print_usage(args[0]);
        return;
    }

    McuModel init_model = McuModel::ATmega32;
    if (!mcu_spec.empty()) {
        if (mcu_spec == "atmega328pb" || mcu_spec == "328pb") {
            init_model = McuModel::ATmega328PB;
        } else if (mcu_spec == "atmega32" || mcu_spec == "m32") {
            init_model = McuModel::ATmega32;
        } else {
            fprintf(stderr, "atmegavm: unknown --mcu '%s' (expected atmega32|atmega328pb)\n",
                    mcu_spec.c_str());
            return;
        }
    }
    _msoc = std::make_unique<atmega32>(init_model);
    _msoc->init();
    if (adc_noise > 0) {
        _msoc->set_adc_noise_lsb(static_cast<uint8_t>(adc_noise > 16 ? 16 : adc_noise));
    }
    std::string load_err;
    if (!_msoc->load_firmware(path_str.c_str(), &load_err, /*auto_switch_mcu=*/mcu_spec.empty())) {
        fprintf(stderr, "atmegavm: %s\n", load_err.c_str());
        return;
    }
    if (!vcd_path.empty() && !_msoc->start_vcd(vcd_path)) {
        fprintf(stderr, "atmegavm: failed to open VCD output '%s'\n", vcd_path.c_str());
    }

    uint64_t op_counter = 0;
    uint64_t total_steps = 0;
    auto run_start = std::chrono::steady_clock::now();
    auto stats_start = run_start;

    while (!end.load(std::memory_order_relaxed)) {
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
