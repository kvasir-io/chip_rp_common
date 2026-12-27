#pragma once
// sha256_driver_test.cpp's stand-in for the generated header: the registers of the SHA-256 block the driver uses, at
// their addresses, shaped like the generated ones (RP2350 datasheet 12.13.5, Tables 1389-1391).
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Types.hpp"
#include "kvasir/Register/Utility.hpp"
#include "kvasir/Register/Views.hpp"

#include <cstdint>

namespace Kvasir::Peripheral::SHA256 {
namespace R = Kvasir::Register;

template<unsigned Instance = 0>
struct Registers {
    static constexpr std::uint32_t baseAddr = 0x400F8000;

    template<unsigned Hi, unsigned Lo, typename Addr, typename Access, typename T = std::uint32_t>
    using Field = R::FieldLocation<Addr, R::maskFromRange(Hi, Lo), Access, T>;

    struct CSR {
        using Addr = R::Address<baseAddr,
                                0xFFFFECFF,
                                0x00000000,
                                std::uint32_t,
                                R::Mode<{.writeBackActs = 0x00000011}>>;
        static constexpr std::uint32_t resetValue = 0x00001206;

        enum class DMA_SIZEVal : std::uint32_t { _8bit = 0, _16bit = 1, _32bit = 2 };

        static constexpr Field<12, 12, Addr, R::ReadWriteAccess>            bswap{};
        static constexpr Field<9, 8, Addr, R::ReadWriteAccess, DMA_SIZEVal> dma_size{};
        static constexpr Field<4,
                               4,
                               Addr,
                               R::Access<R::AccessType::readWrite,
                                         R::ReadActionType::normal,
                                         R::ModifiedWriteValueType::oneToClear>>
                                                              err_wdata_not_rdy{};
        static constexpr Field<2, 2, Addr, R::ReadOnlyAccess> sum_vld{};
        static constexpr Field<1, 1, Addr, R::ReadOnlyAccess> wdata_rdy{};
        static constexpr Field<0,
                               0,
                               Addr,
                               R::Access<R::AccessType::writeOnly,
                                         R::ReadActionType::normal,
                                         R::ModifiedWriteValueType::oneToSet>>
          start{};

        struct DMA_SIZEValC {
            static constexpr R::FieldValue<typename decltype(CSR::dma_size)::type,
                                           DMA_SIZEVal::_32bit>
              _32bit{};
        };

        using fields = R::Fields<decltype(bswap),
                                 decltype(dma_size),
                                 decltype(err_wdata_not_rdy),
                                 decltype(sum_vld),
                                 decltype(wdata_rdy),
                                 decltype(start)>;

        template<typename... Actions>
        static constexpr auto overrideDefaults(Actions const&... actions) {
            return R::overrideDefaults<R::DefaultValues<CSR>>(actions...);
        }
    };

    struct WDATA {
        using Addr = R::Address<baseAddr + 0x04,
                                0x00000000,
                                0x00000000,
                                std::uint32_t,
                                R::Mode<{.writeOnlyRegister = true}, WDATA>>;
        static constexpr Field<31, 0, Addr, R::WriteOnlyAccess> wdata{};
    };

    template<unsigned N>
    struct Sum {
        using Addr = R::Address<baseAddr + 0x08 + (4U * N), 0xFFFFFFFF, 0x00000000, std::uint32_t>;
        static constexpr Field<31, 0, Addr, R::ReadOnlyAccess> word{};
    };

    struct SUM0 {
        static constexpr auto sum0 = Sum<0>::word;
    };

    struct SUM1 {
        static constexpr auto sum1 = Sum<1>::word;
    };

    struct SUM2 {
        static constexpr auto sum2 = Sum<2>::word;
    };

    struct SUM3 {
        static constexpr auto sum3 = Sum<3>::word;
    };

    struct SUM4 {
        static constexpr auto sum4 = Sum<4>::word;
    };

    struct SUM5 {
        static constexpr auto sum5 = Sum<5>::word;
    };

    struct SUM6 {
        static constexpr auto sum6 = Sum<6>::word;
    };

    struct SUM7 {
        static constexpr auto sum7 = Sum<7>::word;
    };
};
}   // namespace Kvasir::Peripheral::SHA256
