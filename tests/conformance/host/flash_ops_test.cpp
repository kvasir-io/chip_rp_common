// Flash work in a multicore image (XipControl.hpp XipDisabler, FlashOps.hpp, BootInfo.hpp explicitBuy). Asked for by
// core 1 it is a panic at the function that asked, before XIP goes off and before the record of an operation in flight
// is written: the next boot would report a reset in the middle of an operation that never began. Core 0's operation is
// recorded while it runs, and a DMA channel that reads the flash is paused as long. The boot ROM's functions are the
// test's.
#include "kvasir/Util/attributes.hpp"

// A host has no RAM section, and gcc refuses one that holds member functions (COMDAT) and static ones.
#undef KVASIR_RAM_FUNC_ATTRIBUTES
#define KVASIR_RAM_FUNC_ATTRIBUTES gnu::noinline

#include "chip/rp_common/Rom.hpp"
#include "harness/PanicCatcher.hpp"
#include "kvasir/Port/LinkerSymbols.hpp"
#include "kvasir_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace Rom {
using Plain = void (*)();
using Erase = void (*)(std::uint32_t,
                       std::size_t,
                       std::uint32_t,
                       std::uint8_t);
using Write = void (*)(std::uint32_t,
                       std::uint8_t const*,
                       std::size_t);
using Buy   = int (*)(std::uint8_t*,
                      std::uint32_t);

void xipOff();   // connect_internal_flash and flash_exit_xip, the first with XIP off
void xipOn();    // flash_flush_cache and flash_enter_cmd_xip, the last ones

void erase(std::uint32_t,
           std::size_t,
           std::uint32_t,
           std::uint8_t);
void write(std::uint32_t,
           std::uint8_t const*,
           std::size_t);
int  buy(std::uint8_t*,
         std::uint32_t);
}   // namespace Rom

// the boot ROM's table, named before the headers below use it
namespace Kvasir::RomFunctions {
template<>
Rom::Plain getRomFunctionPointer<'I',
                                 'F',
                                 Rom::Plain>() {
    return &Rom::xipOff;
}

template<>
Rom::Plain getRomFunctionPointer<'E',
                                 'X',
                                 Rom::Plain>() {
    return &Rom::xipOff;
}

template<>
Rom::Plain getRomFunctionPointer<'F',
                                 'C',
                                 Rom::Plain>() {
    return &Rom::xipOn;
}

template<>
Rom::Plain getRomFunctionPointer<'C',
                                 'X',
                                 Rom::Plain>() {
    return &Rom::xipOn;
}

template<>
Rom::Erase getRomFunctionPointer<'R',
                                 'E',
                                 Rom::Erase>() {
    return &Rom::erase;
}

template<>
Rom::Write getRomFunctionPointer<'R',
                                 'P',
                                 Rom::Write>() {
    return &Rom::write;
}

template<>
Rom::Buy getRomFunctionPointer<'E',
                               'B',
                               Rom::Buy>() {
    return &Rom::buy;
}
}   // namespace Kvasir::RomFunctions

#include "chip/rp_common/FlashOps.hpp"
#ifdef KVASIR_CHIP_RP2350
    #include "chip/rp_common/BootInfo.hpp"
#endif

template<>
struct Kvasir::Panic::PanicReaction<Kvasir::Tag::User> {
    using type = Kvasir::Test::CatchPanic;
};

// the image's initial stack, which the boot vector of FlashBusyBoot.hpp names
void _LINKER_stack_end_() {}

namespace {
using namespace Kvasir::Test;
using Sio  = Kvasir::Peripheral::SIO::Registers<0>;
using Kind = Kvasir::Flash::OpInFlight::Kind;
using Dma  = Kvasir::Peripheral::DMA::Registers<>::CH<0>;

namespace Record = Kvasir::Flash::Detail;

unsigned romCalls;
Kind     inFlight;   // the record as the boot ROM's function found it
#ifdef KVASIR_CHIP_RP2350
unsigned dmaCtrl;   // channel 0's CTRL then
#endif
unsigned xipCalls;   // the boot ROM's calls that switch XIP
unsigned xipRan;     // those that found channel 0 enabled

void romCalled() {
    ++romCalls;
    inFlight
      = Record::opInFlight.magic == Record::opInFlightMagic ? Record::opInFlight.kind : Kind::none;
#ifdef KVASIR_CHIP_RP2350
    dmaCtrl = recorder.model(Dma::AL1_CTRL::Addr::value).value;
#endif
}

void xipSwitched() {
    ++xipCalls;
    if((recorder.model(Dma::AL1_CTRL::Addr::value).value & Dma::CTRL_TRIG::en.mask) != 0U) {
        ++xipRan;
    }
}

constexpr unsigned running = Dma::CTRL_TRIG::en.mask | Dma::CTRL_TRIG::busy.mask;

// channel 0 copies out of the flash
void copyRuns() {
    using Resets                                          = Kvasir::Peripheral::RESETS::Registers<>;
    recorder.model(Resets::RESET_DONE::Addr::value).value = Resets::RESET_DONE::dma.mask;
    recorder.model(Dma::AL1_CTRL::Addr::value).value      = running;
    recorder.model(Dma::READ_ADDR::Addr::value).value     = 0x1000'0000U;
    xipCalls                                              = 0;
    xipRan                                                = 0;
}

void onCore(unsigned core) {
    recorder.reset();
    recorder.model(Sio::CPUID::Addr::value).value = core;
    Record::opInFlight                            = {};
    romCalls                                      = 0;
    inFlight                                      = Kind::none;
}

// what the next boot reports: .bss cleared, .noInit kept
bool nextBootReports() {
    Record::atBootTaken = false;
    Record::atBoot.reset();
    return Kvasir::Flash::opInFlightAtBoot().has_value();
}

std::array<std::uint8_t, 256> const page{};

void erase() { Kvasir::Bootrom::flashErase(0x1'2000U, 1); }

void program() { Kvasir::Bootrom::flashWrite(0x1'2000U, page.data(), page.size()); }

#ifndef KVASIR_TEST_NO_LONGJMP
template<typename F>
void refused(char const* name,
             F           f) {
    test(name);
    onCore(1);
    auto const panic = panicOf(f);
    CHECK(panic.has_value());
    if(panic) {
        CHECK(panic->cause == Kvasir::Panic::Cause::checkFailed);
        CHECK_EQ(panic->detail, 1U);
    }
    CHECK_EQ(romCalls, 0U);
    CHECK(inFlight == Kind::none);
    CHECK_EQ(Record::opInFlight.magic, 0U);
    CHECK(!nextBootReports());
}

// A section of its own, so that the test knows where the function's code begins and ends.
[[gnu::noinline,
  gnu::section("xip_off_user")]] void
xipOffUser() {
    Kvasir::Flash::XipDisabler const xip{};
}

extern "C" char const __start_xip_off_user[];
extern "C" char const __stop_xip_off_user[];

void refusalNamesTheFunction() {
    test("the refusal's pc is in the function that switches XIP off");
    onCore(1);
    auto const panic = panicOf([] { xipOffUser(); });
    CHECK(panic.has_value());
    if(panic) {
        CHECK(panic->pc > Kvasir::Panic::Detail::sitePc(__start_xip_off_user));
        CHECK(panic->pc <= Kvasir::Panic::Detail::sitePc(__stop_xip_off_user));
    }
}

void core1() {
    refused("core 1 erases", &erase);
    refused("core 1 programs", &program);
    #ifdef KVASIR_CHIP_RP2350
    refused("core 1 buys", [] {
        static std::array<std::uint32_t, Kvasir::Bootrom::explicitBuyScratchBytes / 4> scratch{};
        static_cast<void>(Kvasir::Bootrom::explicitBuy(scratch));
    });
    #endif
    refusalNamesTheFunction();
}
#endif

void pausedBeforeXipGoesOff() {
    test("a DMA channel that reads the flash is paused before the first call that takes XIP away");
    onCore(0);
    copyRuns();
    Kvasir::Flash::XipDisabler xip{};
    xip.disable();
    CHECK_EQ(xipCalls, 2U);
    CHECK_EQ(xipRan, 0U);
    CHECK_EQ(recorder.model(Dma::AL1_CTRL::Addr::value).value, unsigned{Dma::CTRL_TRIG::busy.mask});
}

#ifdef KVASIR_CHIP_RP2350
// Only here: a RAM image's XIP comes back through the boot ROM (XipDisabler::xipSetupFromRom); the RP2040's runs boot2.
void core0() {
    test("core 0 erases: recorded while it runs, not after");
    onCore(0);
    erase();
    CHECK_EQ(romCalls, 1U);
    CHECK(inFlight == Kind::erase);
    CHECK(!nextBootReports());

    test(
      "a DMA channel that reads the flash is paused while the boot ROM erases, and goes on after");
    onCore(0);
    copyRuns();
    erase();
    CHECK_EQ(xipCalls, 4U);   // off: two, on: two
    CHECK_EQ(xipRan, 0U);
    CHECK_EQ(dmaCtrl, unsigned{Dma::CTRL_TRIG::busy.mask});
    CHECK_EQ(recorder.model(Dma::AL1_CTRL::Addr::value).value, running);

    test("core 0 programs: recorded while it runs, not after");
    onCore(0);
    program();
    CHECK_EQ(romCalls, 1U);
    CHECK(inFlight == Kind::program);
    CHECK(!nextBootReports());

    test("core 0 buys: recorded while it runs, not after");
    onCore(0);
    static std::array<std::uint32_t, Kvasir::Bootrom::explicitBuyScratchBytes / 4> scratch{};
    CHECK_EQ(Kvasir::Bootrom::explicitBuy(scratch), 0);
    CHECK_EQ(romCalls, 1U);
    CHECK(inFlight == Kind::buy);
    CHECK(!nextBootReports());
}
#endif
}   // namespace

void Rom::xipOff() { xipSwitched(); }

void Rom::xipOn() { xipSwitched(); }

void Rom::erase(std::uint32_t,
                std::size_t,
                std::uint32_t,
                std::uint8_t) {
    romCalled();
}

void Rom::write(std::uint32_t,
                std::uint8_t const*,
                std::size_t) {
    romCalled();
}

int Rom::buy(std::uint8_t*,
             std::uint32_t) {
    romCalled();
    return 0;
}

int main() {
#ifndef KVASIR_TEST_NO_LONGJMP
    core1();
#endif
    pausedBeforeXipGoesOff();
#ifdef KVASIR_CHIP_RP2350
    core0();
#endif
    return report();
}
