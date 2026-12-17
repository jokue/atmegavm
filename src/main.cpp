#include <cstdlib>
#include "machine.h"

volatile int end = 0;

int main(int argc, char *args[]) {
    machine &m = machine::get_instance();
    m.start(&argc, args);
    return EXIT_SUCCESS;
}
