#pragma once
// sha256_driver_test.cpp's stand-in for the generated header: what BootInfo.hpp's explicitBuy() names.
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Types.hpp"
#include "kvasir/Register/Utility.hpp"

#include <cstdint>

namespace Kvasir::Peripheral::WATCHDOG {
namespace R = Kvasir::Register;

template<unsigned Instance = 0>
struct Registers {
    struct CTRL {
        using Addr = R::Address<0x400D8000, 0xB8FFFFFF, 0x00000000, std::uint32_t>;
        static constexpr R::
          FieldLocation<Addr, R::maskFromRange(30, 30), R::ReadWriteAccess, std::uint32_t>
            enable{};
    };
};
}   // namespace Kvasir::Peripheral::WATCHDOG
