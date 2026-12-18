#include "png_encode.h"

#include <algorithm>
#include <cstdlib>

namespace atmegavm {
namespace {

uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    static uint32_t table[256];
    static bool init = false;
    if (!init) {
        for (uint32_t i = 0; i < 256u; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1u)) : (c >> 1u);
            }
            table[i] = c;
        }
        init = true;
    }
    for (size_t i = 0; i < len; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8u);
    }
    return crc;
}

uint32_t adler32_calc(const uint8_t *data, size_t len) {
    constexpr uint32_t kMod = 65521u;
    uint32_t a = 1u, b = 0u;
    for (size_t i = 0; i < len; ++i) {
        a += data[i];
        if (a >= kMod) a -= kMod;
        b += a;
        if (b >= kMod) b -= kMod;
    }
    return (b << 16u) | a;
}

void push_be32(std::vector<uint8_t> &out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 16u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
}

void push_chunk(std::vector<uint8_t> &out, const char type[4], const uint8_t *data, size_t len) {
    push_be32(out, static_cast<uint32_t>(len));
    const size_t type_pos = out.size();
    out.insert(out.end(), type, type + 4);
    if (len > 0u) out.insert(out.end(), data, data + len);
    uint32_t crc = crc32_update(0xFFFFFFFFu, out.data() + type_pos, 4u + len) ^ 0xFFFFFFFFu;
    push_be32(out, crc);
}

struct BitWriter {
    std::vector<uint8_t> &out;
    uint32_t buf = 0;
    int bits = 0;

    void put_lsb(uint32_t val, int n) {
        buf |= (val << bits);
        bits += n;
        while (bits >= 8) {
            out.push_back(static_cast<uint8_t>(buf & 0xFFu));
            buf >>= 8u;
            bits -= 8;
        }
    }

    void put_msb(uint32_t val, int n) {
        uint32_t rev = 0;
        for (int i = 0; i < n; ++i) {
            rev = (rev << 1u) | ((val >> i) & 1u);
        }
        put_lsb(rev, n);
    }

    void put_lit(uint32_t sym) {
        if (sym <= 143u) {
            put_msb(0x30u + sym, 8);
        } else if (sym <= 255u) {
            put_msb(0x190u + (sym - 144u), 9);
        } else if (sym <= 279u) {
            put_msb(sym - 256u, 7);
        } else {
            put_msb(0xC0u + (sym - 280u), 8);
        }
    }

    void put_len(int len) {
        // RFC 1951 section 3.2.5 length codes 257..285
        static const uint16_t kBase[29] = {
            3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
            35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
        };
        static const uint8_t kExtra[29] = {
            0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
            3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
        };
        if (len == 258) {
            put_lit(285u);
            return;
        }
        int idx = 0;
        while (idx < 27 && kBase[idx + 1] <= len) ++idx;
        put_lit(static_cast<uint32_t>(257 + idx));
        if (kExtra[idx] > 0) {
            put_lsb(static_cast<uint32_t>(len - kBase[idx]), kExtra[idx]);
        }
    }

    void flush() {
        if (bits > 0) {
            out.push_back(static_cast<uint8_t>(buf & 0xFFu));
            buf = 0;
            bits = 0;
        }
    }
};

void zlib_compress_rle(const uint8_t *raw, size_t len, std::vector<uint8_t> &zout) {
    zout.clear();
    zout.reserve(len / 8u + 64u);
    // Zlib header: CMF=0x78 (deflate, 32K window), FLG=0x01 (FCHECK valid, no dict)
    zout.push_back(0x78u);
    zout.push_back(0x01u);

    BitWriter bw{zout};
    bw.put_lsb(1u, 1); // BFINAL = 1
    bw.put_lsb(1u, 2); // BTYPE = 01 (fixed Huffman)

    size_t i = 0;
    while (i < len) {
        const uint8_t b = raw[i];
        bw.put_lit(b);
        ++i;
        size_t run = 0;
        while (i + run < len && raw[i + run] == b) ++run;
        if (run >= 3u) {
            i += run;
            while (run >= 3u) {
                int chunk = static_cast<int>(std::min<size_t>(run, 258u));
                if (run - static_cast<size_t>(chunk) == 1u || run - static_cast<size_t>(chunk) == 2u) {
                    chunk = static_cast<int>(run - 3u);
                }
                bw.put_len(chunk);
                bw.put_lsb(0u, 5); // Distance code 0 = distance 1
                run -= static_cast<size_t>(chunk);
            }
            while (run-- > 0u) bw.put_lit(b);
        }
    }
    bw.put_lit(256u); // End of block
    bw.flush();
    push_be32(zout, adler32_calc(raw, len));
}

} // namespace

bool encode_png_rgb24(const uint32_t *fb, int fb_w, int fb_h,
                      int rx, int ry, int rw, int rh, int step,
                      std::vector<uint8_t> &out_png) {
    out_png.clear();
    if (!fb || fb_w <= 0 || fb_h <= 0 || rw <= 0 || rh <= 0) return false;
    step = (step >= 2) ? 2 : 1;

    const int x0 = std::clamp(rx, 0, fb_w);
    const int y0 = std::clamp(ry, 0, fb_h);
    const int x1 = std::clamp(rx + rw, x0, fb_w);
    const int y1 = std::clamp(ry + rh, y0, fb_h);
    const int out_w = (x1 - x0 + step - 1) / step;
    const int out_h = (y1 - y0 + step - 1) / step;
    if (out_w <= 0 || out_h <= 0) return false;

    const size_t row_bytes = static_cast<size_t>(out_w) * 3u;
    std::vector<uint8_t> prev_row(row_bytes, 0u);
    std::vector<uint8_t> cur_row(row_bytes, 0u);
    std::vector<uint8_t> sub_row(row_bytes, 0u);
    std::vector<uint8_t> up_row(row_bytes, 0u);
    std::vector<uint8_t> raw;
    raw.reserve((row_bytes + 1u) * static_cast<size_t>(out_h));

    for (int oy = 0; oy < out_h; ++oy) {
        const int sy = std::min(y0 + oy * step, fb_h - 1);
        const uint32_t *src = fb + static_cast<size_t>(sy) * static_cast<size_t>(fb_w);
        size_t p = 0;
        for (int ox = 0; ox < out_w; ++ox) {
            const int sx = std::min(x0 + ox * step, fb_w - 1);
            const uint32_t px = src[sx];
            cur_row[p++] = static_cast<uint8_t>((px >> 16u) & 0xFFu);
            cur_row[p++] = static_cast<uint8_t>((px >> 8u) & 0xFFu);
            cur_row[p++] = static_cast<uint8_t>(px & 0xFFu);
        }
        size_t zeros_sub = 0, zeros_up = 0;
        for (size_t i = 0; i < row_bytes; ++i) {
            const uint8_t left = (i >= 3u) ? cur_row[i - 3u] : 0u;
            const uint8_t ds = static_cast<uint8_t>(cur_row[i] - left);
            const uint8_t du = static_cast<uint8_t>(cur_row[i] - prev_row[i]);
            sub_row[i] = ds;
            up_row[i] = du;
            if (ds == 0u) ++zeros_sub;
            if (du == 0u) ++zeros_up;
        }
        if (zeros_up >= zeros_sub) {
            raw.push_back(2u); // Up filter
            raw.insert(raw.end(), up_row.begin(), up_row.end());
        } else {
            raw.push_back(1u); // Sub filter
            raw.insert(raw.end(), sub_row.begin(), sub_row.end());
        }
        prev_row.swap(cur_row);
    }

    std::vector<uint8_t> zdata;
    zlib_compress_rle(raw.data(), raw.size(), zdata);

    static const uint8_t kSig[8] = {137u, 80u, 78u, 71u, 13u, 10u, 26u, 10u};
    out_png.reserve(8u + 25u + zdata.size() + 24u);
    out_png.insert(out_png.end(), kSig, kSig + 8);

    std::vector<uint8_t> ihdr;
    ihdr.reserve(13u);
    push_be32(ihdr, static_cast<uint32_t>(out_w));
    push_be32(ihdr, static_cast<uint32_t>(out_h));
    ihdr.push_back(8u); // bit depth
    ihdr.push_back(2u); // color type: RGB
    ihdr.push_back(0u); // compression
    ihdr.push_back(0u); // filter
    ihdr.push_back(0u); // interlace
    push_chunk(out_png, "IHDR", ihdr.data(), ihdr.size());
    push_chunk(out_png, "IDAT", zdata.data(), zdata.size());
    push_chunk(out_png, "IEND", nullptr, 0u);
    return true;
}

} // namespace atmegavm
