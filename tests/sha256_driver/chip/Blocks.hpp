#pragma once
// sha256_driver_test.cpp's stand-in for the chip's block table (chip_rp2350 chip/Blocks.hpp): the SHA-256 block's row.
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Wait.hpp"
#include "peripherals/RESETS.hpp"

namespace Kvasir::Rp {
template<typename Regs>
struct Block {
    using Resets                = Kvasir::Peripheral::RESETS::Registers<>;
    static constexpr auto reset = Resets::RESET::sha256;

    static void waitResetDone() {
        static_cast<void>(
          Register::waitUntil<Register::Bound::Polls<100>, Register::OnTimeout::Report>(
            Register::isSet(Resets::RESET_DONE::sha256)));
    }
};
}   // namespace Kvasir::Rp
