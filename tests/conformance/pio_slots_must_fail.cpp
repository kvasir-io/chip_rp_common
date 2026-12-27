// The debug wire's PIO slots as must-fail cases (kvasir_conformance_must_fail, CMakeLists.txt): PioSwd loads its second
// driver, the after-OK one, over the first at run time (SwdPhyCore::loadProgram), and that one is longer - the slots
// behind the first driver's are its too. They are provided by PioSwd's Setup entry, so another program placed there is
// refused at build time instead of being overwritten while it runs.
// PIO_FAIL=0 must compile: a one-word program on the same block right behind the after-OK driver's last slot.
// PIO_FAIL=1 must fail naming the instruction slot: the program on the first slot the after-OK driver adds.

#include "kvasir_config.hpp"
// clang-format off: the SDK's Startup header before the chip, as main_tu.cpp
#include <kvasir/StartUp/StartUp.hpp>
// clang-format on

#include <chip/chip.hpp>
#include <chip/rp_common/PioStateMachine.hpp>
#include <chip/rp_common/pio/PioSwd.hpp>
#include <kvasir/Runtime/BootReport.hpp>
#include <kvasir/Runtime/FaultHandler.hpp>
#include <type_traits>

#ifndef PIO_FAIL
    #error "PIO_FAIL=<0..1> selects the case"
#endif

namespace {
using Kvasir::Io::PinLocation;

constexpr auto clockSpeedValue = Conformance::clockSpeedValue;
constexpr auto crystalSpeed    = 12'000'000;
using ClockSettings = Kvasir::DefaultClockSettings::Settings<clockSpeedValue, crystalSpeed>;

struct DmaConfig {
    static constexpr auto numberOfChannels     = 4;
    static constexpr auto callbackFunctionSize = 8;
    static constexpr auto isrPriority          = 3;
};

using Dma = Kvasir::DMA::DmaBase<DmaConfig>;

// the GPIO blocks out of reset (every pin entry claims their gates)
struct GpioBlocks {
    static constexpr auto powerClockEnable
      = list(clear(Kvasir::Peripheral::RESETS::Registers<>::RESET::io_bank0),
             clear(Kvasir::Peripheral::RESETS::Registers<>::RESET::pads_bank0));
};

struct SwdConfig {
    static constexpr auto clockSpeed  = clockSpeedValue;
    static constexpr auto pioInstance = 1;
    static constexpr auto driverSm    = 0;
    static constexpr auto samplerSm   = 1;
    static constexpr auto maxDivider  = 32;
    using Swclk                       = PinLocation<0, 14>;
    using Swdio                       = PinLocation<0, 15>;
};

struct SwdDmaChannels {
    static constexpr auto txChannel = Dma::Channel::ch2;
    static constexpr auto rxChannel = Dma::Channel::ch3;
    static constexpr auto priority  = Dma::Priority::high;
};

using SwdPhy = Kvasir::Swd::PioSwd<SwdConfig, Conformance::SystickClock, Dma, SwdDmaChannels>;
using Link   = SwdPhy::Link;
static_assert(!std::is_void_v<Link::AfterOkDriver>,
              "the case needs the after-OK driver at this clock");

constexpr unsigned firstDriverEnd
  = Link::driverOffset + static_cast<unsigned>(Link::Driver::instructions.size());
constexpr unsigned afterOkEnd = Link::driverOffset + static_cast<unsigned>(Link::driverWords);
static_assert(afterOkEnd > firstDriverEnd && afterOkEnd < 32,
              "a slot behind the after-OK driver is left");

// one instruction of another state machine on the same block
struct Other : Kvasir::Pio::Program<Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
    a.wrapTarget();
    a.set(Kvasir::Pio::Set::pins, 1);
    a.wrap();
})> {};

struct OtherConfig {
    static constexpr auto clockSpeed    = clockSpeedValue;
    static constexpr auto pioInstance   = 1;
    static constexpr auto smInstance    = 2;
    static constexpr auto programOffset = PIO_FAIL == 1 ? firstDriverEnd : afterOkEnd;
    static constexpr auto setPins       = brigand::list<PinLocation<0, 6>>{};
    static constexpr auto clockDiv      = 1.0;
};

using OtherSm = Kvasir::Pio::StateMachine<Other, OtherConfig>;
}   // namespace

using Startup = Kvasir::Startup::Startup<ClockSettings,
                                         Conformance::SystickClock,
                                         uc_log::ComBackend<uc_log::Tag::User>,
                                         Kvasir::Boot::Report<>,
                                         Kvasir::Fault::HandlerFor<>,
                                         GpioBlocks,
                                         Dma,
                                         SwdPhy::Entries,
                                         Kvasir::Pio::StartupOf<OtherSm>>;

int main() {
    while(true) { Startup::runChipEntries<Kvasir::Hook::MainLoop>(); }
}

template struct Kvasir::Startup::Start<Startup>;
