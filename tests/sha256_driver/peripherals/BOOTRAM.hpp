#pragma once
// sha256_driver_test.cpp's stand-in for the generated header: the boot locks (RP2350 datasheet 4.3, Table 448).
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Types.hpp"
#include "kvasir/Register/Utility.hpp"

#include <cstdint>

namespace Kvasir::Peripheral::BOOTRAM {
namespace R = Kvasir::Register;

template<unsigned Instance = 0>
struct Registers {
    static constexpr std::uint32_t baseAddr = 0x400E0000;

    struct BOOTLOCK_STAT {
        using Addr = R::Address<baseAddr + 0x808, 0xFFFFFF00, 0x00000000, std::uint32_t>;
        static constexpr R::
          FieldLocation<Addr, R::maskFromRange(7, 0), R::ReadWriteAccess, std::uint32_t>
            bootlock_stat{};
    };

    // a read claims
    template<unsigned N>
    struct Lock {
        using Addr = R::Address<baseAddr + 0x80C + (4U * N),
                                0x00000000,
                                0x00000000,
                                std::uint32_t,
                                R::Mode<{.readSideEffect = true}, Lock<N>>>;
        static constexpr R::FieldLocation<Addr,
                                          R::maskFromRange(31, 0),
                                          R::Access<R::AccessType::readWrite,
                                                    R::ReadActionType::modify,
                                                    R::ModifiedWriteValueType::normal>,
                                          std::uint32_t>
          word{};
    };

    struct BOOTLOCK0 {
        static constexpr auto bootlock0 = Lock<0>::word;
    };

    struct BOOTLOCK1 {
        static constexpr auto bootlock1 = Lock<1>::word;
    };

    struct BOOTLOCK2 {
        static constexpr auto bootlock2 = Lock<2>::word;
    };

    struct BOOTLOCK7 {
        static constexpr auto bootlock7 = Lock<7>::word;
    };
};
}   // namespace Kvasir::Peripheral::BOOTRAM
