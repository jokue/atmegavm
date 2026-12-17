#pragma once

enum class McuModel {
    ATmega32,
    ATmega328PB
};

class soc {

public:
    virtual ~soc() = default;
    virtual void flash(const char *path) = 0;
    virtual void step() = 0;
};
