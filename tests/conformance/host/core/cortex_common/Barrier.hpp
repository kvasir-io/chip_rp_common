#pragma once
// Host stand-in for cortex_common/Barrier.hpp (host_tests.cmake): one thread, so a barrier is the compiler's alone, and
// a wait for an event returns at once.
#include <atomic>

namespace Kvasir::Core {
inline void dmb() { std::atomic_signal_fence(std::memory_order_seq_cst); }

inline void dsb() { std::atomic_signal_fence(std::memory_order_seq_cst); }

inline void isb() { std::atomic_signal_fence(std::memory_order_seq_cst); }

inline void sev() {}

inline void wfe() {}

inline void wfi() {}
}   // namespace Kvasir::Core
