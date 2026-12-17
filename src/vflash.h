#pragma once

#include <array>
#include "comp.h"

#define FLASH_SIZE (16u * 1024u) //[0x0000 -- 0x3FFF] s:0x4000 - 32Kbytes

class vbus;

class vflash : public comp {

public:

    vflash(int port, vbus *vbus, uint16_t addrBegin, uint16_t addrEnd);

    void clear();
    void prog(uint32_t addr, uint16_t datum);

    void in(int port, uint16_t *val) override;
    void out(int port, uint16_t val) override;

    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;

    void load_info(int addr, uint16_t **memp) override;

    void store_info(int addr, uint16_t **memp) override;


private:
    uint16_t rom[FLASH_SIZE]{0};

};
