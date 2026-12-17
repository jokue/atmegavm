#pragma once

#include <cstddef>
#include <initializer_list>
#include "vbus.h"

class comp  {

public:

    comp(int port,
            vbus *vbus,
            uint16_t addr_begin,
            uint16_t addr_end
         ) {
        this->mPort = port;
        this->addr_begin = addr_begin;
        this->addr_end = addr_end;
        vbus->add_member(this);
    }

    comp(int *ports, vbus *vbus,
         uint16_t addr_begin,
         uint16_t addr_end) {
        this->mPort = ports ? ports[0] : -1;
        this->addr_begin = addr_begin;
        this->addr_end = addr_end;
        vbus->add_member(this);
    }

    virtual ~comp() = default;

    comp(const comp &) = delete;
    comp &operator=(const comp &) = delete;
    comp(comp &&) = delete;
    comp &operator=(comp &&) = delete;

    virtual void out(int port, uint16_t val) = 0;
    virtual void in(int port, uint16_t *val) = 0;

    virtual void load(int addr, uint16_t *val) = 0;
    virtual void store(int addr, uint16_t val) = 0;

    virtual void load_info(int addr, uint16_t **memp) = 0;
    virtual void store_info(int addr, uint16_t **memp) = 0;

    void out_info(int port, std::function<void (int, uint16_t)> *out_fun);
    void in_info(int port, std::function<void (int, uint16_t *)> *in_fun);

protected:
    static constexpr size_t kMaxPorts = 24;

    void register_ports(std::initializer_list<int> ports) {
        size_t idx = 0;
        for (int p : ports) {
            if (idx < kMaxPorts) {
                _ports[idx++] = p;
            }
        }
    }

    std::function<void (int, uint16_t)> out_fun;
    std::function<void (int, uint16_t*)> in_fun;

    int mPort = -1;

    uint16_t addr_begin;
    uint16_t addr_end;

    int _ports[kMaxPorts]{
        -1, -1, -1, -1, -1, -1, -1, -1,
        -1, -1, -1, -1, -1, -1, -1, -1,
        -1, -1, -1, -1, -1, -1, -1, -1
    };


};
