#pragma once
// sha256_driver_test.cpp's stand-in for FlashOps.hpp: the names BootInfo.hpp's explicitBuy() uses, which no test here
// calls.
#include <cstdint>

namespace Kvasir::Flash {
struct OpInFlight {
    enum class Kind { buy };
};

namespace BusyBoot {
    struct Guard {
        Guard() {}
    };
}   // namespace BusyBoot

namespace Detail {
    inline std::uint32_t beginOp(OpInFlight::Kind,
                                 std::uint32_t,
                                 std::uint32_t) {
        return 0;
    }

    inline void endOp(std::uint32_t) {}
}   // namespace Detail
}   // namespace Kvasir::Flash
