#include <algorithm>
#include <cstdint>
#include <cstring>
#include <iostream>
#include "vsram.h"
#include "vcpu.h"

vsram::vsram(int port, vbus *vbus, uint16_t addrBegin, uint16_t addrEnd) : comp(port, vbus, addrBegin, addrEnd) {
    uint32_t span = (addrEnd >= addrBegin) ? static_cast<uint32_t>(addrEnd - addrBegin + 1u) : DATA_SPACE_SIZE;
    data_size_ = std::min<uint32_t>(span, MAX_DATA_SPACE_SIZE);
    clear();

    #ifdef ATMEGAVM_TRACE
    for (uint32_t i = 0; i < data_size_; ++i) {
        DEBUG_PRINT("%u: %p \n", i, static_cast<void *>(&ram[i]));
    }
    #endif
}

void vsram::clear() {
    std::memset(ram, 0, sizeof(ram));
}

void vsram::in(int port, uint16_t *val) {
    (void) port;
    (void) val;
}

void vsram::out(int port, uint16_t val) {
    (void) port;
    (void) val;
}

void vsram::load(int addr, uint16_t *val) {
    if (addr >= addr_begin && addr <= addr_end) {
        int offset = addr - addr_begin;
        if (offset >= 0 && static_cast<uint32_t>(offset) < data_size_) {
            *val = ram[offset];
        }
    }
}

void vsram::store(int addr, uint16_t val) {
    if (addr >= addr_begin && addr <= addr_end) {
        int offset = addr - addr_begin;
        if (offset >= 0 && static_cast<uint32_t>(offset) < data_size_) {
            ram[offset] = static_cast<uint8_t>(val);
        }
    }
}

void vsram::load_info(int addr, uint16_t **memp) {
    if (addr >= addr_begin && addr <= addr_end) {
        int offset = addr - addr_begin;
        offset = (offset >> PAGE_OFFSET) << PAGE_OFFSET;
        // Only cache full 256-byte pages so out-of-bounds tail accesses cannot bypass bounds checks
        if (offset >= 0 && static_cast<uint32_t>(offset) + (1u << PAGE_OFFSET) <= data_size_) {
            *memp = reinterpret_cast<uint16_t *>(&ram[offset]);
        }
    }
}

void vsram::store_info(int addr, uint16_t **memp) {
    if (addr >= addr_begin && addr <= addr_end) {
        int offset = addr - addr_begin;
        offset = (offset >> PAGE_OFFSET) << PAGE_OFFSET;
        if (offset >= 0 && static_cast<uint32_t>(offset) + (1u << PAGE_OFFSET) <= data_size_) {
            *memp = reinterpret_cast<uint16_t *>(&ram[offset]);
        }
    }
}
