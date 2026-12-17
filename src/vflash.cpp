#include <iostream>
#include "vflash.h"
#include "vcpu.h"

vflash::vflash(int port, vbus *vbus, uint16_t addrBegin, uint16_t addrEnd) : comp(port, vbus, addrBegin, addrEnd) {

    //clear flash
    #ifdef ATMEGAVM_TRACE
    int i = 0;
    #endif
    for(auto &v : rom) {
        v = 0x0000u;
    #ifdef ATMEGAVM_TRACE
        DEBUG_PRINT("%i F: %p \n", i, static_cast<void *>(&v));
        i++;
    #endif
    }

}

void vflash::in(int port, uint16_t *val) {

}

void vflash::out(int port, uint16_t val) {

}

void vflash::load(int addr, uint16_t *val) {
    if (addr >= addr_begin && addr <= addr_end) {
        int offset = addr - addr_begin;
        if (offset >= 0 && static_cast<uint32_t>(offset) < FLASH_SIZE) {
            *val = rom[offset];
        }
    }
}

void vflash::store(int addr, uint16_t val) {
    (void) addr;
    (void) val;
}

void vflash::clear() {
    for (auto &v : rom) {
        v = 0x0000u;
    }
}

void vflash::prog(uint32_t addr, uint16_t datum) {
    if (addr < FLASH_SIZE) {
        rom[addr] = datum;
    }
}

void vflash::load_info(int addr, uint16_t **memp) {
    if (addr >= addr_begin && addr <= addr_end) {
        addr = addr - addr_begin;
        addr = (addr >> PAGE_OFFSET) << PAGE_OFFSET;
        if (addr >= 0 && static_cast<uint32_t>(addr) + (1u << PAGE_OFFSET) <= FLASH_SIZE) {
            *memp = &rom[addr];
        }
    }
}

void vflash::store_info(int addr, uint16_t **memp) {
    // Flash is read-only for normal CPU data writes
    (void) addr;
    (void) memp;
}
