#pragma once
// sha256_driver_test.cpp's stand-in for the generated header: the SHA-256 block's reset (RP2350 datasheet 7.5.3, RESET and
// RESET_DONE: bit 17).
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Types.hpp"
#include "kvasir/Register/Utility.hpp"

#include <cstdint>

namespace Kvasir::Peripheral::RESETS {
namespace R = Kvasir::Register;

template<unsigned Instance = 0>
struct Registers {
    struct RESET {
        using Addr = R::Address<0x40020000, 0xE0000000, 0x00000000, std::uint32_t>;
        static constexpr R::
          FieldLocation<Addr, R::maskFromRange(17, 17), R::ReadWriteAccess, std::uint32_t>
            sha256{};
    };

    struct RESET_DONE {
        using Addr = R::Address<0x40020008, 0xFFFFFFFF, 0x00000000, std::uint32_t>;
        static constexpr R::
          FieldLocation<Addr, R::maskFromRange(17, 17), R::ReadOnlyAccess, std::uint32_t>
            sha256{};
    };
};
}   // namespace Kvasir::Peripheral::RESETS
