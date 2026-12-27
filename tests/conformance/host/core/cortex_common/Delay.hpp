#pragma once
// Host stand-in for cortex_common/Delay.hpp (host_tests.cmake): the mock's registers have no time to wait for.
#include <cstdint>

namespace Kvasir::Core {
inline void spinCycles(std::uint32_t) {}

template<std::uint32_t>
inline void spinCycles() {}
}   // namespace Kvasir::Core
