#pragma once

#include <cstdint>
#include <vector>

namespace atmegavm {

// Encodes a rectangular crop of a top-down 0x00RRGGBB framebuffer as a compact
// RFC 2083 24-bit RGB PNG (zero external dependencies, Sub/Up filtering +
// fixed-Huffman RLE DEFLATE). `step` may be 1 (native) or 2 (2x downsample).
bool encode_png_rgb24(const uint32_t *fb, int fb_w, int fb_h,
                      int rx, int ry, int rw, int rh, int step,
                      std::vector<uint8_t> &out_png);

} // namespace atmegavm
