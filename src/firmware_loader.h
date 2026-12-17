#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "soc.h"

namespace atmegavm {

struct LoadedFirmware {
    std::vector<uint8_t> flash;
    bool has_detected_mcu = false;
    McuModel detected_mcu = McuModel::ATmega32;
    std::string device_name;
    std::string format; // "elf", "hex", or "bin"
};

// Load raw .bin, Intel .hex, or AVR ELF32 .elf firmware from memory or disk.
// Returns true on success; populates `err` on failure.
bool load_firmware_bytes(const uint8_t *data, size_t size, const std::string &filename_hint,
                         LoadedFirmware &out, std::string &err);
bool load_firmware_file(const std::string &path, LoadedFirmware &out, std::string &err);

} // namespace atmegavm
