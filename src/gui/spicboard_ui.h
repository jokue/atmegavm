#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "atmega32.h"
#include "board_config.h"
#include "signal_bus.h"

// Platform window abstraction implemented by platform_win32.cpp / platform_gtk3.cpp
struct UiEvent {
    enum class Type {
        None,
        MouseDown,
        MouseUp,
        MouseMove,
        KeyDown,
        KeyUp
    };
    Type type = Type::None;
    int x = 0;
    int y = 0;
    int key = 0; // ASCII uppercase or special codes
};

struct UiCallbacks {
    std::function<void(const UiEvent &)> on_event;
    std::function<void()> on_tick; // Called at ~60 Hz; updates framebuffer
    std::function<const uint32_t *()> get_pixels;
    std::function<int()> get_width;
    std::function<int()> get_height;
    std::function<bool()> is_turbo_running; // True when running in uncapped MAX mode (spin without sleep)
    std::function<bool()> consume_dirty;    // Returns true if framebuffer changed since last present
    std::function<std::string()> request_open_file;  // Provided by platform (.elf / .hex / .bin)
    std::function<std::string()> request_open_board; // Provided by platform (.board / .json)
    std::function<std::string()> request_save_vcd;   // Provided by platform (.vcd)
};

// Runs the native platform window event loop until the user closes the window.
int run_platform_gui(const char *title, int width, int height, UiCallbacks &cb);

// Cross-platform dynamic ATmega32 Virtual Board UI + software 32-bit RGB renderer (0x00RRGGBB)
class SpicboardUi {
public:
    static constexpr int kWidth  = 1120;
    static constexpr int kHeight = 700;

    SpicboardUi();
    ~SpicboardUi();

    SpicboardUi(const SpicboardUi &) = delete;
    SpicboardUi &operator=(const SpicboardUi &) = delete;

    // Firmware loading
    bool load_binary_file(const std::string &path);
    void load_builtin_demo(int demo_index); // 0=SPiCboard, 1=Breadboard XL, 2=USART, 3=JIT Bench

    // Dynamic board configuration / presets
    void apply_board_config(const atmegavm::BoardConfig &cfg, bool mark_explicit = false);
    bool load_board_file(const std::string &path);
    bool load_board_spec(const std::string &spec);
    void select_board_preset(int preset_index); // 0=SPiCboard, 1=Breadboard XL, 2=GPIO Auto, 3=SPiCboard v3, 4=Ampel, 5=Coffee
    void cycle_board_preset();

    void set_use_jit(bool enabled);
    void set_turbo(bool enabled);
    void set_adc_noise(uint8_t lsb);
    void set_mcu_model(McuModel model);
    void set_oled_rotate_180(bool rotated);
    bool oled_rotate_180() const { return oled_rotate_180_; }
    void set_open_file_handler(std::function<std::string()> fn);
    void set_open_board_handler(std::function<std::string()> fn);
    void set_save_vcd_handler(std::function<std::string()> fn);

    void handle_event(const UiEvent &ev);
    void tick_frame(); // Advance emulation slice & redraw framebuffer when due
    void force_render(); // Immediately redraw framebuffer (e.g. after event or for capture)
    bool is_turbo_running() const { return running_ && turbo_mode_; }
    bool consume_dirty() { bool d = fb_dirty_; fb_dirty_ = false; return d; }

    const uint32_t *pixels() const { return fb_.data(); }
    int width() const { return kWidth; }
    int height() const { return kHeight; }

    // Inspection accessors (used by unit tests and telemetry)
    const atmegavm::BoardConfig &board_config() const { return board_cfg_; }
    size_t led_count() const { return leds_.size(); }
    bool led_lit(size_t idx) const { return (idx < leds_.size()) ? leds_[idx].lit() : false; }
    float led_brightness(size_t idx) const { return (idx < leds_.size()) ? leds_[idx].brightness : 0.0f; }
    size_t seg7_count() const { return seg7s_.size(); }
    float seg7_segment_brightness(size_t disp, int seg) const {
        return (disp < seg7s_.size() && seg >= 0 && seg < 8) ? seg7s_[disp].brightness[seg] : 0.0f;
    }
    const std::string &usart_log() const { return usart_log_; }
    uint64_t total_steps() const { return total_steps_; }
    atmega32 *mcu() { return mcu_.get(); }

private:
    struct Rect {
        int x = 0, y = 0, w = 0, h = 0;
        bool contains(int px, int py) const {
            return px >= x && px < x + w && py >= y && py < y + h;
        }
    };

    struct LedRuntime {
        atmegavm::LedSpec spec;
        const void *owner_token = nullptr;
        int state_a = 0;
        int state_c = 0;
        float brightness = 0.0f;
        int cx = 0, cy = 0, radius = 12;
        bool lit() const { return state_c < state_a; }
    };

    struct ButtonRuntime {
        atmegavm::ButtonSpec spec;
        const void *pull_token = nullptr;
        const void *contact_token = nullptr;
        bool pressed = false;
        Rect rc;
    };

    struct Seg7Runtime {
        atmegavm::Seg7Spec spec;
        const void *owner_token = nullptr;
        bool is_shift_v3 = false;
        int shift_digit = 0;
        int state_seg[8]{};
        int state_enable = 0;
        float brightness[8]{};
        uint32_t on_samples[8]{};
        uint32_t total_samples = 0;
        Rect rc;
    };

    struct AnalogRuntime {
        atmegavm::AnalogSpec spec;
        const void *owner_token = nullptr;
        int value_pct = 50; // 0..100
        Rect track_rc;
    };

    enum class GpioInject : uint8_t {
        Floating  = 0,
        ForceLow  = 1,
        ForceHigh = 2
    };

    // Emulation core + virtual electrical nets (SignalNet)
    atmegavm::SignalNet nreset_{"nRESET"};
    atmegavm::SignalNet vcc_{"VCC"};
    atmegavm::SignalNet gnd_{"GND"};
    atmegavm::SignalNet pa_[8];
    atmegavm::SignalNet pb_[8];
    atmegavm::SignalNet pc_[8];
    atmegavm::SignalNet pd_[8];
    atmegavm::SignalNet pe_[8];
    std::unique_ptr<atmega32> mcu_;

    // Active dynamic board components
    atmegavm::BoardConfig board_cfg_;
    int active_preset_ = 0; // 0..5 built-in presets, -1=Custom .board file
    bool board_explicitly_set_ = false;
    std::vector<LedRuntime>    leds_;
    std::vector<ButtonRuntime> buttons_;
    std::vector<Seg7Runtime>   seg7s_;
    std::vector<AnalogRuntime> analogs_;
    Rect                       oled_rc_{};
    std::deque<uint8_t>        board_token_pool_;
    uint8_t                    gpio_inject_tokens_[5][8]{};

    // Live-GPIO Auto-Panel interactive pin injector state (5 ports x 8 bits; 4 rows visible)
    GpioInject gpio_inject_[5][8]{};
    Rect rc_gpio_cell_[4][8]{};
    int held_gpio_port_ = -1;
    int held_gpio_bit_  = -1;

    // Input interaction state
    int dragging_analog_ = -1;
    int held_button_idx_ = -1;
    int hover_x_ = -1;
    int hover_y_ = -1;

    // Runtime state
    bool running_ = true;
    bool use_jit_ = false;
    bool turbo_mode_ = false;
    bool oled_rotate_180_ = false;
    int active_demo_ = 0;
    std::string loaded_label_ = "Demo 1: SPiCboard";
    std::vector<uint8_t> loaded_image_;

    // Telemetry
    uint64_t total_steps_ = 0;
    uint64_t steps_in_window_ = 0;
    double measured_mips_ = 0.0;
    int64_t last_tick_ns_ = 0;
    int64_t last_render_ns_ = 0;
    int64_t stats_window_start_ns_ = 0;
    bool fb_dirty_ = true;

    // USART console & file pickers
    std::string usart_log_;
    std::function<std::string()> open_file_fn_;
    std::function<std::string()> open_board_fn_;
    std::function<std::string()> save_vcd_fn_;

    // Framebuffer (0x00RRGGBB, top-down)
    std::vector<uint32_t> fb_;

    // Toolbar rectangles
    Rect rc_btn_run_{};
    Rect rc_btn_step_{};
    Rect rc_btn_reset_{};
    Rect rc_btn_jit_{};
    Rect rc_btn_speed_{};
    Rect rc_btn_board_{};
    Rect rc_btn_load_board_{};
    Rect rc_btn_load_bin_{};

    Rect rc_btn_demo_[4]{};
    Rect rc_btn_noise_{};
    Rect rc_btn_vcd_{};
    Rect rc_btn_clear_{};
    Rect rc_btn_oled_rot_{};

    // Signal wiring & dynamic board management
    void create_mcu_and_nets();
    atmegavm::SignalNet *resolve_net(const atmegavm::PinRef &ref);
    void detach_board_components();
    void attach_board_components();
    void compute_board_layout();
    void reset_mcu();
    void drive_analog(size_t idx);
    void drive_button(size_t idx, bool pressed);
    void drive_gpio_inject(int port, int bit, GpioInject mode);
    void clear_all_gpio_injects();
    void sample_seg7();
    void finalize_seg7_frame();

    // Unique per-instance pointer-stable owner tokens for SignalNet drivers/listeners
    const void *alloc_board_token();
    const void *gpio_inject_token(int port, int bit) const;

    // Drawing primitives (software 2D renderer)
    void clear(uint32_t col);
    void put_pixel(int x, int y, uint32_t col);
    void blend_pixel(int x, int y, uint32_t col, float alpha);
    void fill_rect(int x, int y, int w, int h, uint32_t col);
    void fill_round_rect(int x, int y, int w, int h, int r, uint32_t col);
    void stroke_rect(int x, int y, int w, int h, uint32_t col);
    void fill_circle(int cx, int cy, int r, uint32_t col);
    void draw_glow_circle(int cx, int cy, int r, int glow_r, uint8_t cr, uint8_t cg, uint8_t cb, float brightness);
    void draw_oled_widget();
    void draw_char(int x, int y, char c, uint32_t col, int scale = 1);
    void draw_text(int x, int y, const std::string &s, uint32_t col, int scale = 1);
    void draw_button(const Rect &rc, const char *label, bool active, bool accent = false);
    void draw_seg7_widget(const Seg7Runtime &seg);
    void draw_analog_widget(size_t idx);
    void draw_board_button_widget(size_t idx);
    void draw_live_gpio_panel();
    void render();
};
