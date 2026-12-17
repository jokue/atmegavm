#include "firmware_loader.h"
#include "path_util.h"

#include <algorithm>
#include <cctype>
#include <cstring>

namespace atmegavm {
namespace {

constexpr size_t kMaxFlashBytes = 32u * 1024u;
constexpr size_t kMaxFirmwareFileBytes = 16u * 1024u * 1024u; // 16 MiB (room for ELF debug info)

uint16_t rd16_le(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8u);
}

uint32_t rd32_le(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8u) |
           (static_cast<uint32_t>(p[2]) << 16u) |
           (static_cast<uint32_t>(p[3]) << 24u);
}

std::string to_lower_str(std::string s) {
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool parse_hex_byte(const uint8_t *data, size_t size, size_t pos, uint8_t &out) {
    if (pos + 2u > size) return false;
    int hi = hex_nibble(static_cast<char>(data[pos]));
    int lo = hex_nibble(static_cast<char>(data[pos + 1u]));
    if (hi < 0 || lo < 0) return false;
    out = static_cast<uint8_t>((hi << 4) | lo);
    return true;
}

void classify_device_name(const std::string &name, LoadedFirmware &out) {
    std::string low = to_lower_str(name);
    if (low.find("atmega328") != std::string::npos || low.find("328pb") != std::string::npos) {
        out.has_detected_mcu = true;
        out.detected_mcu = McuModel::ATmega328PB;
        out.device_name = name;
    } else if (low == "atmega32" || low == "atmega32a" ||
               low.find("atmega32") == 0) {
        out.has_detected_mcu = true;
        out.detected_mcu = McuModel::ATmega32;
        out.device_name = name;
    }
}

bool load_elf32(const uint8_t *data, size_t size, LoadedFirmware &out, std::string &err) {
    if (size < 52u) {
        err = "ELF file too small";
        return false;
    }
    if (data[4] != 1u || data[5] != 1u) {
        err = "Only 32-bit little-endian ELF files are supported";
        return false;
    }
    uint16_t e_machine = rd16_le(data + 18u);
    if (e_machine != 83u) { // EM_AVR = 83
        err = "ELF file is not an AVR executable (e_machine=" + std::to_string(e_machine) + ")";
        return false;
    }
    uint32_t e_phoff = rd32_le(data + 28u);
    uint32_t e_shoff = rd32_le(data + 32u);
    uint16_t e_phentsize = rd16_le(data + 42u);
    uint16_t e_phnum = rd16_le(data + 44u);
    uint16_t e_shentsize = rd16_le(data + 46u);
    uint16_t e_shnum = rd16_le(data + 48u);
    uint16_t e_shstrndx = rd16_le(data + 50u);

    std::vector<uint8_t> flash(kMaxFlashBytes, 0xFFu);
    size_t max_end = 0;
    bool saw_data_0100 = false;
    bool saw_data_0060 = false;
    bool loaded_any = false;

    if (e_phnum > 0u && e_phentsize >= 32u) {
        for (uint16_t i = 0; i < e_phnum; ++i) {
            uint64_t off = static_cast<uint64_t>(e_phoff) + static_cast<uint64_t>(i) * e_phentsize;
            if (off + 32u > size) {
                err = "Truncated ELF program header table";
                return false;
            }
            const uint8_t *ph = data + off;
            uint32_t p_type = rd32_le(ph + 0u);
            uint32_t p_offset = rd32_le(ph + 4u);
            uint32_t p_vaddr = rd32_le(ph + 8u);
            uint32_t p_paddr = rd32_le(ph + 12u);
            uint32_t p_filesz = rd32_le(ph + 16u);
            uint32_t p_memsz = rd32_le(ph + 20u);

            if (p_vaddr == 0x00800100u && p_memsz > 0u) saw_data_0100 = true;
            if (p_vaddr == 0x00800060u && p_memsz > 0u) saw_data_0060 = true;

            if (p_type != 1u || p_filesz == 0u) continue; // PT_LOAD only
            if (p_paddr >= 0x00800000u) continue;         // Skip EEPROM / fuse / SRAM-only regions
            if (static_cast<uint64_t>(p_offset) + p_filesz > size) {
                err = "ELF PT_LOAD segment extends past end of file";
                return false;
            }
            if (p_paddr >= kMaxFlashBytes) continue;
            size_t copy_len = std::min<size_t>(p_filesz, kMaxFlashBytes - p_paddr);
            std::memcpy(flash.data() + p_paddr, data + p_offset, copy_len);
            max_end = std::max(max_end, static_cast<size_t>(p_paddr) + copy_len);
            loaded_any = true;
        }
    }

    // Parse section headers to inspect .note.gnu.avr.deviceinfo and fallback-detect MCU
    if (e_shnum > 0u && e_shentsize >= 40u && e_shstrndx < e_shnum) {
        uint64_t str_sh_off = static_cast<uint64_t>(e_shoff) + static_cast<uint64_t>(e_shstrndx) * e_shentsize;
        if (str_sh_off + 40u <= size) {
            uint32_t shstr_off = rd32_le(data + str_sh_off + 16u);
            uint32_t shstr_sz = rd32_le(data + str_sh_off + 20u);
            if (static_cast<uint64_t>(shstr_off) + shstr_sz <= size) {
                for (uint16_t i = 0; i < e_shnum; ++i) {
                    uint64_t off = static_cast<uint64_t>(e_shoff) + static_cast<uint64_t>(i) * e_shentsize;
                    if (off + 40u > size) break;
                    const uint8_t *sh = data + off;
                    uint32_t sh_name = rd32_le(sh + 0u);
                    uint32_t sh_type = rd32_le(sh + 4u);
                    uint32_t sh_addr = rd32_le(sh + 12u);
                    uint32_t sh_offset = rd32_le(sh + 16u);
                    uint32_t sh_size = rd32_le(sh + 20u);
                    if (sh_name >= shstr_sz) continue;
                    constexpr size_t kMaxSectionNameLen = 64u;
                    std::string sname;
                    for (uint32_t k = sh_name;
                         k < shstr_sz && data[shstr_off + k] != 0u && sname.size() < kMaxSectionNameLen;
                         ++k) {
                        sname.push_back(static_cast<char>(data[shstr_off + k]));
                    }
                    if ((sname == ".data" || sname == ".bss") && sh_size > 0u) {
                        if (sh_addr == 0x00800100u) saw_data_0100 = true;
                        if (sh_addr == 0x00800060u) saw_data_0060 = true;
                    }
                    if (sh_type == 7u && sname == ".note.gnu.avr.deviceinfo" &&
                        static_cast<uint64_t>(sh_offset) + sh_size <= size) {
                        // ELF note header: namesz(4), descsz(4), type(4), name(align4), desc...
                        if (sh_size >= 16u) {
                            const uint8_t *note = data + sh_offset;
                            uint32_t namesz = rd32_le(note + 0u);
                            uint32_t descsz = rd32_le(note + 4u);
                            uint64_t name_aligned = (static_cast<uint64_t>(namesz) + 3ull) & ~3ull;
                            uint64_t desc_off = 12ull + name_aligned;
                            // AVR deviceinfo descriptor: 8 x uint32 (32 bytes) followed by NUL-terminated strings
                            if (desc_off <= sh_size && descsz > 32u && descsz <= sh_size - desc_off) {
                                uint64_t desc_end = desc_off + descsz;
                                uint64_t strtab_off = desc_off + 32ull;
                                constexpr size_t kMaxTokenLen = 128u;
                                for (uint64_t k = strtab_off; k < desc_end; ) {
                                    std::string tok;
                                    while (k < desc_end && note[k] != 0u) {
                                        if (tok.size() < kMaxTokenLen) {
                                            tok.push_back(static_cast<char>(note[k]));
                                        }
                                        ++k;
                                    }
                                    if (k < desc_end) ++k;
                                    if (!tok.empty()) {
                                        classify_device_name(tok, out);
                                        if (out.has_detected_mcu) break;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if (!loaded_any) {
        err = "ELF file contains no loadable Flash segments";
        return false;
    }

    if (!out.has_detected_mcu) {
        if (saw_data_0100 && !saw_data_0060) {
            out.has_detected_mcu = true;
            out.detected_mcu = McuModel::ATmega328PB;
            out.device_name = "atmega328pb";
        } else if (saw_data_0060 && !saw_data_0100) {
            out.has_detected_mcu = true;
            out.detected_mcu = McuModel::ATmega32;
            out.device_name = "atmega32";
        }
    }

    if (max_end & 1u) {
        ++max_end;
    }
    flash.resize(std::min(max_end, kMaxFlashBytes));
    out.flash = std::move(flash);
    out.format = "elf";
    return true;
}

bool load_ihex(const uint8_t *data, size_t size, LoadedFirmware &out, std::string &err) {
    std::vector<uint8_t> flash(kMaxFlashBytes, 0xFFu);
    size_t max_end = 0;
    uint32_t base_addr = 0;
    bool saw_eof = false;
    bool saw_data = false;

    size_t pos = 0;
    int line_no = 0;
    while (pos < size) {
        while (pos < size && (data[pos] == '\r' || data[pos] == '\n' || data[pos] == ' ' || data[pos] == '\t')) {
            ++pos;
        }
        if (pos >= size) break;
        ++line_no;
        if (data[pos] != ':') {
            err = "Invalid Intel HEX record at line " + std::to_string(line_no);
            return false;
        }
        ++pos;
        uint8_t count = 0, addr_hi = 0, addr_lo = 0, rtype = 0;
        if (!parse_hex_byte(data, size, pos, count) ||
            !parse_hex_byte(data, size, pos + 2u, addr_hi) ||
            !parse_hex_byte(data, size, pos + 4u, addr_lo) ||
            !parse_hex_byte(data, size, pos + 6u, rtype)) {
            err = "Truncated Intel HEX header at line " + std::to_string(line_no);
            return false;
        }
        pos += 8u;
        uint32_t sum = static_cast<uint32_t>(count) + addr_hi + addr_lo + rtype;
        std::vector<uint8_t> payload(count);
        for (uint8_t i = 0; i < count; ++i) {
            if (!parse_hex_byte(data, size, pos, payload[i])) {
                err = "Truncated Intel HEX payload at line " + std::to_string(line_no);
                return false;
            }
            pos += 2u;
            sum += payload[i];
        }
        uint8_t cksum = 0;
        if (!parse_hex_byte(data, size, pos, cksum)) {
            err = "Missing Intel HEX checksum at line " + std::to_string(line_no);
            return false;
        }
        pos += 2u;
        if (((sum + cksum) & 0xFFu) != 0u) {
            err = "Intel HEX checksum mismatch at line " + std::to_string(line_no);
            return false;
        }

        uint16_t addr = static_cast<uint16_t>((static_cast<uint16_t>(addr_hi) << 8u) | addr_lo);
        if (rtype == 0x00u) {
            for (uint8_t i = 0; i < count; ++i) {
                uint64_t dst = static_cast<uint64_t>(base_addr) + addr + i;
                if (dst < kMaxFlashBytes) {
                    flash[static_cast<size_t>(dst)] = payload[i];
                    max_end = std::max(max_end, static_cast<size_t>(dst) + 1u);
                    saw_data = true;
                }
            }
        } else if (rtype == 0x01u) {
            saw_eof = true;
            break;
        } else if (rtype == 0x02u && count == 2u) {
            base_addr = (static_cast<uint32_t>(payload[0]) << 12u) | (static_cast<uint32_t>(payload[1]) << 4u);
        } else if (rtype == 0x04u && count == 2u) {
            base_addr = (static_cast<uint32_t>(payload[0]) << 24u) | (static_cast<uint32_t>(payload[1]) << 16u);
        }
    }

    if (!saw_eof || !saw_data) {
        err = "Intel HEX file missing EOF or data records";
        return false;
    }
    if (max_end & 1u) {
        ++max_end;
    }
    flash.resize(std::min(max_end, kMaxFlashBytes));
    out.flash = std::move(flash);
    out.format = "hex";
    return true;
}

bool looks_like_ihex(const uint8_t *data, size_t size, const std::string &hint) {
    std::string low = to_lower_str(hint);
    if (low.size() >= 4u && low.compare(low.size() - 4u, 4u, ".hex") == 0) return true;
    if (low.size() >= 5u && low.compare(low.size() - 5u, 5u, ".ihex") == 0) return true;
    size_t pos = 0;
    while (pos < size && (data[pos] == '\r' || data[pos] == '\n' || data[pos] == ' ' || data[pos] == '\t')) {
        ++pos;
    }
    if (pos + 11u > size || data[pos] != ':') return false;
    for (size_t i = 1u; i < 11u; ++i) {
        if (hex_nibble(static_cast<char>(data[pos + i])) < 0) return false;
    }
    return true;
}

} // namespace

bool load_firmware_bytes(const uint8_t *data, size_t size, const std::string &filename_hint,
                         LoadedFirmware &out, std::string &err) {
    out = LoadedFirmware{};
    err.clear();
    if (!data && size > 0u) {
        err = "Null firmware buffer";
        return false;
    }
    if (size >= 4u && data[0] == 0x7Fu && data[1] == 'E' && data[2] == 'L' && data[3] == 'F') {
        return load_elf32(data, size, out, err);
    }
    if (looks_like_ihex(data, size, filename_hint)) {
        return load_ihex(data, size, out, err);
    }
    size_t len = std::min(size, kMaxFlashBytes);
    out.flash.assign(data, data + len);
    out.format = "bin";
    return true;
}

bool load_firmware_file(const std::string &path, LoadedFirmware &out, std::string &err) {
    std::vector<uint8_t> buf;
    if (!read_file_bounded(path, kMaxFirmwareFileBytes, buf, err)) {
        return false;
    }
    return load_firmware_bytes(buf.data(), buf.size(), path, out, err);
}

} // namespace atmegavm
