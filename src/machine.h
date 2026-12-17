#pragma once

#include <memory>
#include "atmega32.h"

extern volatile int end;

class machine {
public:
    static machine &get_instance();
    machine(machine const &) = delete;
    void operator=(machine const &) = delete;

    void start(int *argc, char **args);

private:
    machine() = default;

    int *_argc = nullptr;
    char **_args = nullptr;
    std::unique_ptr<atmega32> _msoc;
};
