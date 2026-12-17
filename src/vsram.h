#pragma once

#include <array>
#include "comp.h"

#define SRAM_SIZE (2u * 1024u) // [0x000 -- 0x800] - 2 KiB internal SRAM
#define REG_SPACE 0x20u
#define IO_SPACE 0x40u
#define EXT_IO_SPACE_328PB 0xA0u

#define DATA_SPACE_SIZE (SRAM_SIZE + REG_SPACE + IO_SPACE)
#define MAX_DATA_SPACE_SIZE (SRAM_SIZE + REG_SPACE + IO_SPACE + EXT_IO_SPACE_328PB)


class vbus;

class vsram : public comp {

public:
    vsram(int port, vbus *vbus, uint16_t addrBegin, uint16_t addrEnd);

    void clear();
    uint32_t data_size() const { return data_size_; }

    void in(int port, uint16_t *val) override;
    void out(int port, uint16_t val) override;

    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;

    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;


private:
    uint32_t data_size_ = DATA_SPACE_SIZE;
    uint8_t ram[MAX_DATA_SPACE_SIZE]{0};

};
