#include "comp.h"

void comp::in_info(int port, std::function<void(int, uint16_t *)> *in_f) {
    if (port < 0 || !this->in_fun) {
        return;
    }
    if (port == mPort) {
        *in_f = this->in_fun;
        return;
    }
    for (size_t i = 0; i < kMaxPorts; ++i) {
        if (_ports[i] == port) {
            *in_f = this->in_fun;
            return;
        }
    }
}

void comp::out_info(int port, std::function<void(int, uint16_t)> *out_f) {
    if (port < 0 || !this->out_fun) {
        return;
    }
    if (port == mPort) {
        *out_f = this->out_fun;
        return;
    }
    for (size_t i = 0; i < kMaxPorts; ++i) {
        if (_ports[i] == port) {
            *out_f = this->out_fun;
            return;
        }
    }
}
