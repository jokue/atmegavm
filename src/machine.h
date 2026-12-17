#pragma once

#include <atomic>
#include <memory>
#include "atmega32.h"

static_assert(std::atomic<bool>::is_always_lock_free, "SIGINT flag must be lock-free");
extern std::atomic<bool> end;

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
