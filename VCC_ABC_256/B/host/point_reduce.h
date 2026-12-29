#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

// Optional CPU prefilter for the v0 builder. The FPGA still performs its full
// selection. Equal-distance points must retain the first point in input order.
// A hash conflict creates a new output group; the old group stays in the stream.
namespace point_reduce {
constexpr unsigned slots = 2048;
struct Entry {
    uint32_t key_and_score; // bits 31:10 = nonzero cell key, 9:0 = d
    uint32_t index;
};
static_assert(sizeof(Entry) == 8, "Unexpected prefilter entry size");

inline int quantize(uint32_t bits) {
    float p;
    std::memcpy(&p, &bits, sizeof(p));
    const float scaled = p * 16384.0f;
    const int v = static_cast<int>(scaled);
    return v - (scaled < static_cast<float>(v));
}
inline unsigned cost(unsigned q) {
    const int delta = 2 * int((q >> 5) & 15) - 15;
    return unsigned(delta * delta);
}

// Input and output contain XYZ binary32 words plus three transport padding words.
// This function only overwrites earlier triples. An all-culled payload is left
// unchanged, so no invented point or zero-length transaction is needed.
inline void compact(std::vector<uint32_t>& data) {
    std::array<Entry,slots> cache{};
    size_t end = 0;
    for (size_t i = 0; i + 3 < data.size(); i += 3) {
        const uint32_t *p = data.data() + i;
        const auto largest = std::max({p[0]&0x7fffffffu, p[1]&0x7fffffffu, p[2]&0x7fffffffu});
        size_t at = end;
        if (largest >= 0x7f800000u) {
            // Preserve non-finite input for the RTL abort path, even if another
            // axis lies outside the workspace.
            end += 3;
        } else {
            if (largest >= 0x40000000u) continue; // any |axis| >= 2 m
            const int x = quantize(p[0]), y = quantize(p[1]), z = quantize(p[2]);
            // Each square fits in int32 and their sum fits in uint32.
            if (unsigned(x*x) + unsigned(y*y) + unsigned(z*z) >= 380133009u) continue;
            const unsigned a = unsigned(x + 19497), b = unsigned(y + 19497), c = unsigned(z + 19497);
            const unsigned key = 1 + ((a >> 9) | ((b >> 9) << 7) | ((c >> 9) << 14));
            const unsigned d = cost(a) + cost(b) + cost(c);
            auto& e = cache[(key * 2654435761u) >> 21];
            if ((e.key_and_score >> 10) == key) {
                if (d >= (e.key_and_score & 1023u)) continue;
                at = size_t(e.index) * 3;
            } else {
                e.index = uint32_t(end / 3);
                end += 3;
            }
            e.key_and_score = (key << 10) | d;
        }
        if (at != i) std::memcpy(data.data() + at, p, 3*sizeof(uint32_t));
    }
    if (end) {
        data.resize(end + 3);
        std::fill_n(data.data() + end, 3, 0u);
    }
}
} // namespace point_reduce
