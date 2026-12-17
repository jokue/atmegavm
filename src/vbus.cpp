#include "vbus.h"
#include "comp.h"

vbus::vbus() = default;

void vbus::add_member(comp *mem) {
    this->components.push_back(mem);
}

void vbus::bus_out_info(int port, std::function<void(int, uint16_t)> *out) {
    for (auto &c : components) {
        c->out_info(port, out);
    }
}

void vbus::bus_in_info(int port, std::function<void(int, uint16_t *)> *fun) {
    for (auto &c : components) {
        c->in_info(port, fun);
    }
}

void vbus::bus_load_info(int addr, uint16_t **memp) {
    *memp = nullptr;
    for (auto &c : components) {
        c->load_info(addr, memp);
    }
}

void vbus::bus_store_info(int addr, uint16_t **memp) {
    *memp = nullptr;
    for (auto &c : components) {
        c->store_info(addr, memp);
    }
}

void vbus::bus_out(int port, uint16_t val) {
    for (auto &c : components) {
        c->out(port, val);
    }
}

void vbus::bus_in(int port, uint16_t * val) {
    for (auto &c : components) {
        c->in(port, val);
    }
}

void vbus::bus_load(int addr, uint16_t *val) {
    for (auto &c : components) {
        c->load(addr, val);
    }
}

void vbus::bus_store(int addr, uint16_t val) {
    for (auto &c : components) {
        c->store(addr, val);
    }
}
