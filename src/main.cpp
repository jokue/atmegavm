#include <cstdlib>
#include "machine.h"

std::atomic<bool> end{false};

int main(int argc, char *args[]) {
    machine &m = machine::get_instance();
    m.start(&argc, args);
    return EXIT_SUCCESS;
}
