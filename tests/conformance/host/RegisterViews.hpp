#pragma once
// The four views of a register of the RP chips on the register mock: plain, XOR, SET, CLR (RP2350 datasheet 2.1.3,
// RP2040 2.1.2).
#include "kvasir_test.hpp"

#include <array>
#include <cstdint>
#include <utility>

namespace Kvasir::Test {
enum class View : std::uint32_t { plain = 0, toggle = 1, set = 2, clear = 3 };
inline constexpr std::array views{View::plain, View::toggle, View::set, View::clear};

constexpr std::uint32_t offset(View v) { return std::to_underlying(v) * 0x1000U; }

// what the register holds after `w` was written through `v`
constexpr std::uint32_t viewed(View          v,
                               std::uint32_t old,
                               std::uint32_t w) {
    switch(v) {
    case View::plain:  return w;
    case View::toggle: return old ^ w;
    case View::set:    return old | w;
    case View::clear:  return old & ~w;
    }
    return w;
}

// The register at `address` behind its four views: `onRead()` is what it reads, `onWrite(value)` gets what it would
// hold after the write.
template<typename Read,
         typename Write>
void modelViews(std::uint32_t address,
                Read          onRead,
                Write         onWrite) {
    for(auto const v : views) {
        auto& m   = recorder.model(address + offset(v));
        m.onRead  = [onRead](unsigned) { return onRead(); };
        m.onWrite = [onRead, onWrite, v](unsigned, unsigned w) {
            onWrite(viewed(v, onRead(), w));
            return w;
        };
    }
}
}   // namespace Kvasir::Test
