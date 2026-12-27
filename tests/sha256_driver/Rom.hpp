#pragma once
// sha256_driver_test.cpp's stand-in for the boot ROM (Rom.hpp). The two functions that hash count their calls and run
// `duringHash`: what another core or an interrupt does meanwhile.
#include <cstdint>

namespace Kvasir::RomFunctions {
inline constinit int partitionInfoCalls{};
inline constinit int loadTableCalls{};
inline constinit void (*duringHash)(){};

inline int getPartitionTableInfo(std::uint32_t*,
                                 std::uint32_t,
                                 std::uint32_t) {
    ++partitionInfoCalls;
    if(duringHash != nullptr) { duringHash(); }
    return 8;
}

inline int loadPartitionTable(std::uint8_t*,
                              std::uint32_t,
                              bool) {
    ++loadTableCalls;
    if(duringHash != nullptr) { duringHash(); }
    return 0;
}

inline int explicitBuy(std::uint8_t*,
                       std::uint32_t) {
    return 0;
}

template<char C1,
         char,
         typename F>
F getRomFunctionPointer() {
    if constexpr(C1 == 'L') {
        return &loadPartitionTable;
    } else {
        return &explicitBuy;
    }
}

inline int flashRuntimeToStorageAddr(std::uint32_t) { return 0; }

inline int otpAccess(std::uint8_t*,
                     std::uint32_t,
                     std::uint32_t) {
    return 0;
}

inline int getSysInfo(std::uint32_t*,
                      std::uint32_t,
                      std::uint32_t) {
    return 0;
}
}   // namespace Kvasir::RomFunctions
