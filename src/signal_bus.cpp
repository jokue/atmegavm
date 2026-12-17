#include "signal_bus.h"

#include <utility>

namespace atmegavm {

PinLevel resolve_pin_levels(PinLevel a, PinLevel b) {
    if (a.undefined || b.undefined) {
        return PinLevel::undef();
    }
    if (a.strength < b.strength) {
        return b;
    }
    if (b.strength < a.strength) {
        return a;
    }
    if (a.millivolts == b.millivolts) {
        return a;
    }
    return PinLevel::contention(a.strength);
}

SignalNet::SignalNet(std::string name) : name_(std::move(name)) {}

void SignalNet::drive(const void *owner, PinLevel level) {
    for (auto &d : drivers_) {
        if (d.owner == owner) {
            if (d.level == level) {
                return;
            }
            d.level = level;
            propagate();
            return;
        }
    }
    drivers_.push_back(Driver{owner, level});
    propagate();
}

void SignalNet::add_listener(const void *owner, Callback cb, bool external_only) {
    Listener entry{};
    entry.owner = owner;
    entry.external_only = external_only;
    entry.cb = std::move(cb);
    PinLevel initial = resolve_for(external_only ? owner : nullptr);
    entry.last_level = initial;
    entry.has_notified = true;
    listeners_.push_back(std::move(entry));
    if (Callback cb_copy = listeners_.back().cb) {
        cb_copy(initial);
    }
}

void SignalNet::disconnect(const void *owner) {
    auto prev_drivers = drivers_.size();
    drivers_.erase(
        std::remove_if(drivers_.begin(), drivers_.end(),
                       [owner](const Driver &d) { return d.owner == owner; }),
        drivers_.end());
    listeners_.erase(
        std::remove_if(listeners_.begin(), listeners_.end(),
                       [owner](const Listener &l) { return l.owner == owner; }),
        listeners_.end());
    if (drivers_.size() != prev_drivers) {
        propagate();
    }
}

PinLevel SignalNet::level() const {
    return resolve_for(nullptr);
}

PinLevel SignalNet::external_level(const void *exclude_owner) const {
    return resolve_for(exclude_owner);
}

PinLevel SignalNet::resolve_for(const void *exclude_owner) const {
    PinLevel acc = PinLevel::hi_z();
    for (const auto &d : drivers_) {
        if (exclude_owner != nullptr && d.owner == exclude_owner) {
            continue;
        }
        acc = resolve_pin_levels(acc, d.level);
    }
    return acc;
}

void SignalNet::propagate() {
    for (size_t i = 0; i < listeners_.size(); ++i) {
        const void *exclude = listeners_[i].external_only ? listeners_[i].owner : nullptr;
        PinLevel resolved = resolve_for(exclude);
        if (!listeners_[i].has_notified || listeners_[i].last_level != resolved) {
            listeners_[i].last_level = resolved;
            listeners_[i].has_notified = true;
            if (Callback cb_copy = listeners_[i].cb) {
                cb_copy(resolved);
            }
        }
    }
}

} // namespace atmegavm
