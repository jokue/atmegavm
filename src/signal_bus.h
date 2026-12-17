#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace atmegavm {

// Represents the electrical state of a single board wire / MCU pin.
// Combines voltage in millivolts (0..5000 mV, -1 for indeterminate/floating)
// with drive strength (0 = Hi-Z, 1 = weak pull-up/down, 65535 = strong driver).
struct PinLevel {
    int16_t  millivolts = -1;
    uint16_t strength   = 0;
    bool     undefined  = false;

    static constexpr uint16_t kStrengthHiZ    = 0;
    static constexpr uint16_t kStrengthWeak   = 1;
    static constexpr uint16_t kStrengthStrong = 0xFFFFu;

    static constexpr PinLevel undef() { return PinLevel{0, 0, true}; }
    static constexpr PinLevel hi_z() { return PinLevel{-1, kStrengthHiZ, false}; }
    static constexpr PinLevel strong_low() { return PinLevel{0, kStrengthStrong, false}; }
    static constexpr PinLevel strong_high() { return PinLevel{5000, kStrengthStrong, false}; }
    static constexpr PinLevel weak_low() { return PinLevel{0, kStrengthWeak, false}; }
    static constexpr PinLevel weak_high() { return PinLevel{5000, kStrengthWeak, false}; }
    static constexpr PinLevel contention(uint16_t str = kStrengthStrong) {
        return PinLevel{-1, str, false};
    }

    static PinLevel analog_mv(int16_t mv) {
        int16_t clamped = std::clamp<int16_t>(mv, 0, 5000);
        return PinLevel{clamped, kStrengthStrong, false};
    }

    constexpr bool is_driven() const {
        return !undefined && strength > kStrengthHiZ;
    }

    constexpr bool is_logic_high() const {
        return !undefined && strength > kStrengthHiZ && millivolts >= 1000;
    }

    constexpr bool is_high_voltage() const {
        return !undefined && strength > kStrengthHiZ && millivolts > 2000;
    }

    constexpr bool operator==(const PinLevel &o) const {
        return millivolts == o.millivolts && strength == o.strength && undefined == o.undefined;
    }

    constexpr bool operator!=(const PinLevel &o) const {
        return !(*this == o);
    }
};

// Resolve two simultaneous drivers connected to the same electrical net.
PinLevel resolve_pin_levels(PinLevel a, PinLevel b);

// Named electrical net supporting multiple drivers and listeners.
// Listeners with `external_only = true` observe the resolved voltage of all
// drivers EXCEPT their own `owner`, allowing bidirectional MCU GPIO pins to
// sense external switches/potentiometers without reading back their own output.
class SignalNet {
public:
    using Callback = std::function<void(PinLevel)>;

    explicit SignalNet(std::string name = {});

    const std::string &name() const { return name_; }

    // Register (or update) a driver owned by `owner` and propagate changes.
    void drive(const void *owner, PinLevel level);

    // Attach a listener; immediately delivers the current resolved level.
    void add_listener(const void *owner, Callback cb, bool external_only = false);

    // Remove all drivers and listeners registered under `owner`.
    void disconnect(const void *owner);

    // Current resolved level across all drivers on this net.
    PinLevel level() const;

    // Current resolved level across all drivers EXCEPT `exclude_owner`.
    PinLevel external_level(const void *exclude_owner) const;

private:
    struct Driver {
        const void *owner = nullptr;
        PinLevel level = PinLevel::hi_z();
    };

    struct Listener {
        const void *owner = nullptr;
        bool external_only = false;
        bool has_notified = false;
        PinLevel last_level = PinLevel::undef();
        Callback cb;
    };

    void propagate();
    PinLevel resolve_for(const void *exclude_owner) const;

    std::string name_;
    std::vector<Driver> drivers_;
    std::vector<Listener> listeners_;
};

// Pinout bundle connecting an ATmega32 instance to an external board / testbench.
// Any pointer may be left nullptr for unconnected pins.
struct Atmega32Pins {
    SignalNet *port_a[8]{};
    SignalNet *port_b[8]{};
    SignalNet *port_c[8]{};
    SignalNet *port_d[8]{};
    SignalNet *port_e[8]{};
    SignalNet *nreset = nullptr;
    SignalNet *vcc    = nullptr;
    SignalNet *avcc   = nullptr;
    SignalNet *gnd    = nullptr;
};

} // namespace atmegavm
