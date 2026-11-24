#pragma once
#include "Clocks.hpp"
#include "CrystalCounts.hpp"
#include "FlashOps.hpp"
#include "FlashTimingMath.hpp"
#include "PllSearch.hpp"
#include "WaitBounds.hpp"
#include "XipTiming.hpp"
#include "XoscStartupConfig.hpp"
#include "core/Barrier.hpp"
#include "core/Delay.hpp"
#include "core/Special.hpp"
#include "kvasir/Common/Tags.hpp"
#include "kvasir/Port/Hooks.hpp"
#include "kvasir/Register/Memory.hpp"
#include "kvasir/Register/Register.hpp"
#include "kvasir/Util/Config.hpp"
#include "kvasir/Util/attributes.hpp"
#include "peripherals/CLOCKS.hpp"
#include "peripherals/PLL.hpp"
#include "peripherals/RESETS.hpp"
#include "peripherals/ROSC.hpp"
#include "peripherals/XOSC.hpp"

#ifdef KVASIR_CHIP_RP2350
    #include "XipControl.hpp"
    #include "peripherals/QMI.hpp"
#endif

#include "peripherals/XIP_CTRL.hpp"   // both chips have the XIP cache controller

#ifdef KVASIR_CHIP_RP2350
    #include "chip/WatchdogDomains.hpp"   // releasePowmanLposc (vregInit)
    #include "peripherals/POWMAN.hpp"
    #include "peripherals/TICKS.hpp"
#endif
#ifdef KVASIR_CHIP_RP2040
    #include "peripherals/VREG_AND_CHIP_RESET.hpp"
    #include "peripherals/WATCHDOG.hpp"
#endif
#include "peripherals/TIMER.hpp"

#include <bit>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <kvasir/Runtime/Panic.hpp>
#include <optional>
#include <string_view>
#include <type_traits>
#include <uc_log/uc_log.hpp>
#include <utility>

namespace Kvasir { namespace Clocks {
    // The two PLLs by name: the system PLL feeds clk_sys, the USB PLL clk_usb and clk_adc.
    using PllSys = Peripheral::PLL::Registers<0>;
    using PllUsb = Peripheral::PLL::Registers<1>;

    /// How far DefaultClockSettings::coreClockInit() got (initResult() below). Every wait in it is bounded and gives
    /// up instead of hanging; each way it stops leaves the clocks in a state of its own. Also what a run-time switch-up
    /// (DefaultClockSettings::startSources / switchToSources) stopped at.
    enum class InitResult : std::uint8_t {
        ok,
        voltageNotSet,   // RP2350 above 150 MHz: the regulator's update did not finish; clk_sys and clk_ref on the ROSC
        // (also after a core reset that left them on PLL_SYS and the crystal), clk_peri stopped
        xoscNotStable,   // no crystal, or one that did not start in XoscStableBoundFor or did not settle in
        // XoscMeasured's counts (Clocks::XoscStartupConfig): clk_sys and clk_ref on the ROSC
        pllSysNotLocked,   // PLL_SYS did not lock (or leave reset): clk_sys on clk_ref = the crystal, the TIMER true
        pllUsbNotLocked,   // PLL_USB did not lock (or leave reset): clk_sys on PLL_SYS, clk_usb and clk_adc off
        clockSwitchNotTaken,   // a glitchless switch did not show (CLK_REF/SYS_SELECTED), clk_peri did not stop, or the
                               // TIMER's reset did not finish
        degraded,   // no init's stop: Clocks::DegradedBoot (DegradedBoot.hpp) runs this boot on a fallback tree
        // (DefaultClockSettings::degradedClockInit, Clocks::degradedTree()) after the init failed in too many boots
    };

    /// The tree DefaultClockSettings::degradedClockInit() runs a degraded boot on (Clocks::DegradedBoot): only as far
    /// down as the failure needs - the crystal whenever it runs. Read back by Clocks::degradedTree().
    enum class DegradedTree : std::uint8_t {
        none,   // not degraded
        ringOscillator,   // no crystal: clk_ref and clk_sys on the ROSC, clk_ref at most the crystal's frequency
        crystal,   // the crystal runs, PLL_SYS does not: clk_ref and clk_sys on the crystal
        noPllUsb,   // the crystal and PLL_SYS run, PLL_USB does not: clk_sys on PLL_SYS at full speed
    };

    [[nodiscard]] constexpr std::string_view name(DegradedTree t) {
        switch(t) {
        case DegradedTree::none:           return "not degraded";
        case DegradedTree::ringOscillator: return "the ring oscillator";
        case DegradedTree::crystal:        return "the crystal";
        case DegradedTree::noPllUsb:       return "PLL_SYS without PLL_USB";
        }
        return "?";
    }

    [[nodiscard]] constexpr std::string_view name(InitResult r) {
        switch(r) {
        case InitResult::ok:                  return "ok";
        case InitResult::voltageNotSet:       return "core voltage not set";
        case InitResult::xoscNotStable:       return "crystal oscillator not stable";
        case InitResult::pllSysNotLocked:     return "PLL_SYS did not lock";
        case InitResult::pllUsbNotLocked:     return "PLL_USB did not lock";
        case InitResult::clockSwitchNotTaken: return "clock switch did not take";
        case InitResult::degraded:            return "degraded, on a fallback tree";
        }
        return "?";
    }
}}   // namespace Kvasir::Clocks

namespace Kvasir { namespace Clocks {

    /// What one crystal check found, in the check's own terms (Clocks::XoscStartupConfig): the clock init's
    /// (DefaultClockSettings::coreClockInit at boot, and a resus repair's run of it) or a run-time try's (crystalStarted,
    /// startSources: a degraded boot's switch-up). Why the crystal did or did not count as started: STATUS.STABLE and
    /// how many reads it took, and the frequency counter's counts of clk_xosc against clk_ref - the ring oscillator,
    /// whose settings are recorded with them, since the counts are only as steady as that reference. Plain stores and
    /// register reads: the clock init's is written before initMemory(), into .noInit (Detail::crystalCheckOfInit), and
    /// Clocks::DegradedBoot keeps the boot's after it (Report::bootCrystal). Counts are in 1/32 of what FC0 calls a kHz
    /// against refKhz: off by clk_ref's real frequency, the same for every count of one check.
    struct CrystalCheck {
        enum class Outcome : std::uint8_t {
            notRun,   // no check: the init stopped before the crystal (the voltage, a switch to the ROSC)
            settled,   // XoscMeasured: agree counts in a row, each within the tolerance of the one before
            stableOnly,   // XoscDelay: STATUS.STABLE is the whole check
            alreadyOnCrystal,   // clk_ref already ran from the crystal: nothing to count it against; settled
            notStable,   // STATUS.STABLE did not come within the bound: the crystal did not oscillate (the
                         // startup counter counts its edges)
            notSettled,   // STABLE came, but no agree counts in a row in maxCounts: switched off again
            startedNow,   // a run-time try found it off and enabled it; a later try looks at it
            stillNotStable,   // a run-time try found it enabled by an earlier one and STABLE still clear
        };

        std::uint32_t
                magic;   // Detail::crystalCheckMagic: written by a check, not power-on garbage
        Outcome outcome;
        bool
          foundEnabled;   // XOSC STATUS.ENABLED when the check started: something before left it on
        bool foundStable;   // XOSC STATUS.STABLE then
        bool
          randomisedFound;   // the ROSC's drive randomisation was on when the check started - for the clock
        // init: as a stage before the image left it (picotool's decryption stage
        // does); Clocks::onRingOscillator() switches it off before the counts
        bool measured;   // XoscMeasured (false: XoscDelay)
        std::uint32_t
          roscCtrlFound;   // ROSC CTRL (FREQ_RANGE) and FREQA (drive, randomisation) when the check started -
        std::uint32_t
          roscFreqaFound;   // for the clock init: as the stage before left them, before onRingOscillator()
        std::uint32_t
          stablePolls;   // reads of STATUS until STABLE; the bound's when it did not come; 0 when not waited
        std::uint32_t
          stableBound;   // the bound in reads (Chip::XoscStableBoundFor, counted at clk_ref's ceiling)
        std::uint32_t counts;   // FC0 counts taken
        std::uint32_t
          zeroCounts;   // of them 0: the count did not finish, or the crystal stopped in it (DIED)
        std::uint32_t bestRun;    // the longest run of nonzero counts in a row within the tolerance
        std::uint32_t minCount;   // the nonzero counts' range and the last count (0: none)
        std::uint32_t maxCount;
        std::uint32_t lastCount;
        std::uint32_t worstStep;   // the largest difference of two nonzero counts in a row
        std::uint32_t
          worstStepFrom;   // the count before it: the tolerance there was worstStepFrom >> toleranceShift
        // worstStep split at the run that settled the check (its last `agree` counts; Clocks::Detail::CrystalCounts):
        // the largest step within the run (0 unless settled; within the tolerance by definition), and the largest
        // before it - the step into the run included, every step of a check that did not settle: a crystal still
        // starting up into the first counts shows there, not in the run. Each with the count before it, as
        // worstStepFrom; worstStep is the larger of the two.
        std::uint32_t worstStepSettled;
        std::uint32_t worstStepSettledFrom;
        std::uint32_t worstStepBeforeSettled;
        std::uint32_t worstStepBeforeSettledFrom;
        std::uint32_t
          countsDiscarded;         // counts before the run that settled (all of them when none did)
        std::uint32_t refKhz;      // FC0_REF_KHZ the counts assumed (clk_ref's ceiling on the ROSC)
        std::uint32_t clkRefDiv;   // CLK_REF_DIV.INT as counted: clk_ref = the ROSC's output / this
        std::uint32_t
          clkRefSelected;   // CLK_REF_SELECTED as counted (one-hot over CLK_REF_CTRL.SRC)
        std::uint32_t
          roscCtrl;   // ROSC CTRL (FREQ_RANGE), FREQA (drive, DS0/DS1_RANDOM) and DIV as counted
        std::uint32_t roscFreqa;
        std::uint32_t roscDiv;
        std::uint32_t
          startupMs;   // the configuration the check ran with (Clocks::XoscStartupConfig)
        std::uint32_t agree;
        std::uint32_t toleranceShift;
        std::uint32_t interval;
        std::uint32_t maxCounts;
    };

    [[nodiscard]] constexpr std::string_view name(CrystalCheck::Outcome o) {
        switch(o) {
        case CrystalCheck::Outcome::notRun:           return "not run";
        case CrystalCheck::Outcome::settled:          return "settled";
        case CrystalCheck::Outcome::stableOnly:       return "stable (no measurement)";
        case CrystalCheck::Outcome::alreadyOnCrystal: return "clk_ref already on the crystal";
        case CrystalCheck::Outcome::notStable:        return "not stable within the bound";
        case CrystalCheck::Outcome::notSettled:       return "counts did not settle";
        case CrystalCheck::Outcome::startedNow:       return "started at this try";
        case CrystalCheck::Outcome::stillNotStable:   return "still not stable";
        }
        return "?";
    }

    namespace Detail {
        // "XSCK": a CrystalCheck a check wrote
        inline constexpr std::uint32_t crystalCheckMagic = 0x4B43'5358U;
        // The last clock init's check: coreClockInit runs before initMemory(), so .noInit, written whole by each run
        [[KVASIR_NOINIT]] inline CrystalCheck crystalCheckOfInit;
        // The last run-time try's (crystalStarted, startSources): after initMemory, a plain variable
        inline CrystalCheck crystalCheckOfTry{};
    }   // namespace Detail
}}   // namespace Kvasir::Clocks

namespace Kvasir { namespace DefaultClockSettings {
    // The clocks coreClockInit below programs, as Startup resources (Clocks.hpp). An
    // application's ClockSettings states them (every clock claim needs a provider) with
    //     using Provides = Kvasir::DefaultClockSettings::Provides<ClockSpeed, CrystalSpeed>;
    template<auto ClockSpeed, auto CrystalSpeed>
    using Provides = Clocks::DefaultProvides<ClockSpeed, CrystalSpeed>;

    namespace Detail {
        // CLK_x_SELECTED == 1 << src, one decoded bit per CTRL SRC value (RP2040 datasheet Tables 223/226, RP2350
        // Tables 590/593), as a wait condition on the register's one field; may read 0 mid-switch.
        template<auto Selected, unsigned Src>
        inline constexpr auto selectedIs
          = Kvasir::Register::FieldValue<std::remove_cvref_t<decltype(Selected)>,
                                         (std::uint32_t{1} << Src)>{};

        // Every wait of the clock init: bounded and OnTimeout::Report whatever wait policy the image injects - it runs
        // before initMemory(), where an injected Count, Log or Panic would write .bss or a record that the RAM
        // set-up then wipes. Registers only; true if `cond` held within `Bound`.
        template<typename Bound,
                 typename Cond>
        [[nodiscard,
          gnu::always_inline]] inline bool
        waited(Cond const& cond) {
            return static_cast<bool>(
              Kvasir::Register::waitUntil<Bound, Kvasir::Register::OnTimeout::Report>(cond));
        }

        namespace impl {
            template<auto CrystalSpeed,
                     typename Reg>

            static constexpr auto getXoscFreqRange() {
                if constexpr(CrystalSpeed >= 1'000'000 && CrystalSpeed <= 15'000'000) {
                    return Reg::FREQ_RANGEValC::_1_15mhz;
                } else if constexpr(CrystalSpeed >= 10'000'000 && CrystalSpeed <= 30'000'000) {
                    return Reg::FREQ_RANGEValC::_10_30mhz;
                } else if constexpr(CrystalSpeed >= 25'000'000 && CrystalSpeed <= 60'000'000) {
                    return Reg::FREQ_RANGEValC::_25_60mhz;
                } else if constexpr(CrystalSpeed >= 40'000'000 && CrystalSpeed <= 100'000'000) {
                    return Reg::FREQ_RANGEValC::_40_100mhz;
                } else {
                    static_assert(CrystalSpeed >= 1'000'000 && CrystalSpeed <= 100'000'000,
                                  "Crystal frequency must be between 1 MHz and 100 MHz");
                    return Reg::FREQ_RANGEValC::_1_15mhz;
                }
            }
        }   // namespace impl

        template<auto CrystalSpeed>
        static constexpr auto getXoscFreqRange() {
            using Reg = Kvasir::Peripheral::XOSC::Registers<>::CTRL;
            return impl::getXoscFreqRange<CrystalSpeed, Reg>();
        }

        // The image's Clocks::XoscStartupConfig, named late (the hook's specialisation comes after this header).
        template<auto CrystalSpeed>
        using XoscConfig = typename Kvasir::Port::LateT<
          Kvasir::Clocks::XoscStartupConfig<Kvasir::Tag::User>,
          std::integral_constant<decltype(CrystalSpeed), CrystalSpeed>>::type;

        // Whether the clock init switches the ROSC's drive randomisation off (the config's roscRandomisationOff; on
        // for a config that leaves it out)
        template<auto CrystalSpeed>
        [[nodiscard]] consteval bool roscRandomisationOffFor() {
            using Config = XoscConfig<CrystalSpeed>;
            return KVASIR_CONFIG_OR(Config, roscRandomisationOff, true);
        }

        // Whether the crystal checks keep their Clocks::CrystalCheck (the config's recordCheck) and where: the clock
        // init's in .noInit, a run-time try's in .bss - none where the config records nothing, and then the record is
        // not even referenced
        template<auto CrystalSpeed>
        [[nodiscard]] consteval bool crystalRecordFor() {
            return Clocks::Detail::recordsCrystalCheck<
              std::integral_constant<decltype(CrystalSpeed), CrystalSpeed>>();
        }

        template<auto CrystalSpeed>
        [[nodiscard,
          gnu::always_inline]] inline Clocks::CrystalCheck*
        initRecord() {
            if constexpr(crystalRecordFor<CrystalSpeed>()) {
                return &Clocks::Detail::crystalCheckOfInit;
            } else {
                return nullptr;
            }
        }

        template<auto CrystalSpeed>
        [[nodiscard,
          gnu::always_inline]] inline Clocks::CrystalCheck*
        tryRecord() {
            if constexpr(crystalRecordFor<CrystalSpeed>()) {
                return &Clocks::Detail::crystalCheckOfTry;
            } else {
                return nullptr;
            }
        }

        // XOSC.STARTUP.DELAY for Ms: what STATUS.STABLE waits for, in 256 crystal periods (XOSC.STARTUP, RP2040
        // Table 263). pico-sdk's formula (hardware_xosc/xosc.c), its 1 ms times PICO_XOSC_STARTUP_DELAY_MULTIPLIER
        // rounded the same way.
        template<auto          CrystalSpeed,
                 std::uint32_t Ms>
        constexpr std::uint32_t xoscStartupDelay() {
            constexpr std::uint64_t perMs
              = (static_cast<std::uint64_t>(CrystalSpeed) / 1'000 + 128) / 256;
            constexpr std::uint64_t delay = perMs * Ms;
            static_assert(delay >= 1 && delay <= 0x3fff,
                          "XOSC.STARTUP.DELAY holds 14 bits: the startupMs is out of its range for "
                          "this crystal");
            return static_cast<std::uint32_t>(delay);
        }

        // The crystal on, with the startup delay STATUS.STABLE stands for: STABLE is only that counter running out,
        // nothing measures the oscillation. The reset value (0xc4, ~4 ms at 12 MHz) is too short for a crystal that
        // builds up slowly after a power-on or a RUN reset: clk_sys switched to it on STABLE runs on a clock that is
        // not there yet, and the PLL_SYS VCO's power-up next to it ended in garbage executed from the XIP cache (a
        // UsageFault, a lockup or a stalled bus) on a board with such a crystal, every cold boot. A SYSRESETREQ keeps
        // the crystal running, which is why a debugger reset never showed it. DELAY is written while the crystal is
        // off (CTRL.ENABLE is the next write), so the count it starts is the new one. Clocks::XoscStartupConfig picks
        // the delay, and whether crystalSettled() measures after it.
        template<auto CrystalSpeed>
        [[gnu::always_inline]] inline void enableCrystal() {
            using XOSC = Kvasir::Peripheral::XOSC::Registers<>;
            using Kvasir::Register::value;
            constexpr std::uint32_t delay
              = xoscStartupDelay<CrystalSpeed, XoscConfig<CrystalSpeed>::startupMs>();
            apply(write(XOSC::STARTUP::delay, value<delay>()));
            apply(write(XOSC::CTRL::ENABLEValC::en), write(getXoscFreqRange<CrystalSpeed>()));
        }

        // One FC0 count of clk_xosc (XoscMeasured), in 1/32 of what FC0 calls a kHz: FC0_REF_KHZ claims the ROSC's
        // clk_ref ceiling, so the unit is off by clk_ref's real frequency - the same for every count of one wait.
        // 0 for a count that did not finish or a clock that stopped in it (Clocks::Detail::fc0Count, XipTiming.hpp: a
        // flash function, so before initMemory() too - FrequencyCounter::measureRaw is a RAM function and is not).
        template<typename Config>
        [[gnu::always_inline]] inline std::uint32_t xoscCount() {
            using Src = Kvasir::Peripheral::CLOCKS::Registers<>::FC0_SRC::FC0_SRCVal;
            return Clocks::Detail::fc0Count(
              static_cast<std::uint32_t>(Src::xosc_clksrc),
              static_cast<std::uint32_t>(Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling / 1'000),
              Config::interval);
        }

        // A crystal check's record started afresh (Clocks::CrystalCheck): nothing found, nothing counted, outcome
        // notRun - what an init that stops before the crystal leaves. With the ROSC's randomisation as found, before
        // Clocks::onRingOscillator() switches it off. Plain stores and register reads (before initMemory() too).
        [[gnu::noinline]] inline void startCrystalRecord(Clocks::CrystalCheck& c) {
            c                = Clocks::CrystalCheck{};
            c.magic          = Clocks::Detail::crystalCheckMagic;
            c.outcome        = Clocks::CrystalCheck::Outcome::notRun;
            using Rosc       = Kvasir::Peripheral::ROSC::Registers<>;
            c.roscCtrlFound  = Kvasir::Register::readWhole(Rosc::CTRL::FULLREGISTER);
            c.roscFreqaFound = Kvasir::Register::readWhole(Rosc::FREQA::FULLREGISTER);
#ifdef KVASIR_CHIP_RP2350
            using Freqa  = Kvasir::Peripheral::ROSC::Registers<>::FREQA;
            auto const r = apply(read(Freqa::ds0_random), read(Freqa::ds1_random));   // one load
            c.randomisedFound = get<0>(r) != 0U || get<1>(r) != 0U;
#endif
        }

        // Right before the crystal is enabled or looked at: what the XOSC says, the reference the counts will run
        // against (clk_ref's source and divisor, the ROSC's range, drive and divider) and the check's configuration.
        template<auto CrystalSpeed>
        [[gnu::noinline]] inline void beginCrystalCheck(Clocks::CrystalCheck& c) {
            using Config = XoscConfig<CrystalSpeed>;
            using Clk    = Kvasir::Peripheral::CLOCKS::Registers<>;
            using XOSC   = Kvasir::Peripheral::XOSC::Registers<>;
            using ROSC   = Kvasir::Peripheral::ROSC::Registers<>;
            using Kvasir::Register::readWhole;
            auto const st
              = apply(read(XOSC::STATUS::stable), read(XOSC::STATUS::enabled));   // one load
            c.foundStable  = get<0>(st) != 0U;
            c.foundEnabled = get<1>(st) != 0U;
            c.measured     = Config::check == Kvasir::Clocks::XoscCheck::measured;
            c.refKhz
              = static_cast<std::uint32_t>(Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling / 1'000);
            c.clkRefDiv = static_cast<std::uint32_t>(get<0>(apply(read(Clk::CLK_REF_DIV::_int))));
            c.clkRefSelected = readWhole(Clk::CLK_REF_SELECTED::FULLREGISTER);
            c.roscCtrl       = readWhole(ROSC::CTRL::FULLREGISTER);
            c.roscFreqa      = readWhole(ROSC::FREQA::FULLREGISTER);
            c.roscDiv        = readWhole(ROSC::DIV::FULLREGISTER);
            c.startupMs      = Config::startupMs;
            if constexpr(Config::check == Kvasir::Clocks::XoscCheck::measured) {
                c.agree          = Config::agree;
                c.toleranceShift = Config::toleranceShift;
                c.interval       = Config::interval;
                c.maxCounts      = Config::maxCounts;
            }
        }

        // After STATUS.STABLE: whether the crystal may clock the chip (Clocks::XoscStartupConfig). XoscDelay: yes,
        // STABLE is the whole check. XoscMeasured: Config::agree counts in a row within 1/2^toleranceShift of the one
        // before, of at most maxCounts; a crystal that does not get there is switched off again (STATUS.STABLE clears,
        // Clocks::initResult() then says xoscNotStable, and crystalStarted() starts it afresh). clk_ref is on the ROSC:
        // what is counted is the crystal against it, before anything runs from the crystal. A crystal clk_ref already
        // runs from (a degraded boot on the crystal, a resus repair's clk_ref, crystalStarted()'s run-time callers) is
        // settled: nothing to count it against, and switching it off would stop clk_ref and clk_sys for good. What the
        // counts came to goes into the record @p c.
        template<auto CrystalSpeed>
        [[nodiscard]] inline bool crystalSettled(Clocks::CrystalCheck* c) {
            using Config          = XoscConfig<CrystalSpeed>;
            using Outcome         = Clocks::CrystalCheck::Outcome;
            constexpr bool record = crystalRecordFor<CrystalSpeed>();
            if constexpr(Config::check == Kvasir::Clocks::XoscCheck::delay) {
                if constexpr(record) { c->outcome = Outcome::stableOnly; }
                return true;
            } else {
                using RefSelected = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_REF_SELECTED;
                // CLK_REF_SELECTED is one-hot over CTRL.SRC, 2 = xosc_clksrc (RP2040 Table 223, RP2350 Table 590)
                if(Kvasir::Register::fieldEquals(selectedIs<RefSelected::clk_ref_selected, 2>)) {
                    if constexpr(record) { c->outcome = Outcome::alreadyOnCrystal; }
                    return true;
                }
                // the counts and the record's statistics (CrystalCounts.hpp): a local, stored into the record once
                Clocks::Detail::CrystalCounts<Config::agree, Config::toleranceShift, record>
                  counts{};
                while(counts.n != Config::maxCounts) {
                    // FC0 is shared with Clocks::Resus's handler (FrequencyCounter, ClockOutput.hpp): a run-time
                    // caller (DegradedBoot, a resus repair) counts with interrupts masked; at boot they are anyway
                    std::uint32_t const count = [] {
                        Kvasir::Core::IrqGuard const guard{};
                        return xoscCount<Config>();
                    }();
                    if(counts.add(count)) { break; }
                }
                if constexpr(record) {
                    counts.finish();
                    c->counts                     = counts.n;
                    c->zeroCounts                 = counts.zeroCounts;
                    c->bestRun                    = counts.bestRun;
                    c->minCount                   = counts.minCount();
                    c->maxCount                   = counts.hi;
                    c->lastCount                  = counts.previous;
                    c->worstStep                  = counts.worstStep();
                    c->worstStepFrom              = counts.worstStepFrom();
                    c->worstStepSettled           = counts.inRun;
                    c->worstStepSettledFrom       = counts.inRunFrom;
                    c->worstStepBeforeSettled     = counts.before;
                    c->worstStepBeforeSettledFrom = counts.beforeFrom;
                    c->countsDiscarded            = counts.discarded();
                    c->outcome = counts.settled ? Outcome::settled : Outcome::notSettled;
                }
                if(counts.settled) { return true; }
                using XOSC = Kvasir::Peripheral::XOSC::Registers<>;
                apply(write(XOSC::CTRL::ENABLEValC::disable));
                return false;
            }
        }

        // The crystal enabled (enableCrystal) and taken as started (Clocks::XoscStartupConfig): STATUS.STABLE within
        // the config's bound (Chip::XoscStableBoundFor, counted at clk_ref's ceiling on the ROSC), then crystalSettled.
        // Into *c where the config records (its reads until STABLE; notStable when it did not come), from a record
        // the caller started (startCrystalRecord). The clock init's and startSources()'s crystal.
        template<auto CrystalSpeed>
        [[nodiscard]] inline bool startCrystal(Clocks::CrystalCheck* c) {
            using XOSC  = Kvasir::Peripheral::XOSC::Registers<>;
            using Bound = Kvasir::Chip::XoscStableBoundFor<XoscConfig<CrystalSpeed>::startupMs>;
            if constexpr(crystalRecordFor<CrystalSpeed>()) {
                beginCrystalCheck<CrystalSpeed>(*c);
                enableCrystal<CrystalSpeed>();
                auto const r
                  = Kvasir::Register::waitUntil<Bound, Kvasir::Register::OnTimeout::Report>(
                    Kvasir::Register::isSet(XOSC::STATUS::stable));
                c->stablePolls = r.polls;
                c->stableBound = Bound::polls;
                if(!r) {
                    c->outcome = Clocks::CrystalCheck::Outcome::notStable;
                    return false;
                }
            } else {
                enableCrystal<CrystalSpeed>();
                if(!waited<Bound>(Kvasir::Register::isSet(XOSC::STATUS::stable))) { return false; }
            }
            return crystalSettled<CrystalSpeed>(c);
        }
    }   // namespace Detail

    namespace Detail {
        // The CLK_REF_DIV that keeps clk_ref at refKhz at most on a ROSC whose undivided ceiling is baseKhz raised by
        // halves / 2 (roscRaisedHalves), behind ROSC.DIV's divisor div: the smallest k with k * div * refKhz at least
        // baseKhz * halves / 2, at most refDivMax. Compared in halves on both sides: k * div * refKhz * 2 is at most
        // 255 * 256 * 25 000 * 2, within 32 bits. A loop of multiplications, no division (the M0+ has none).
        [[nodiscard]] constexpr std::uint32_t roscRefDivisorFor(std::uint32_t div,
                                                                std::uint32_t halves,
                                                                std::uint32_t refKhz,
                                                                std::uint32_t baseKhz,
                                                                std::uint32_t refDivMax) {
            std::uint32_t const ceilingHalves = baseKhz * halves;
            std::uint32_t       k             = 1;
            while(k < refDivMax && k * div * refKhz * 2U < ceilingHalves) { ++k; }
            return k;
        }

        static_assert(std::uint64_t{255} * Kvasir::Rp::ChipTraits::roscDivOfOther * 25'000 * 2
                          <= 0xFFFF'FFFFU
                        && std::uint64_t{255} * 256 * 25'000 * 2 <= 0xFFFF'FFFFU
                        && 192'000U * 20 <= 0xFFFF'FFFFU,
                      "roscRefDivisorFor's products fit 32 bits");
        // the ROSC's 192 MHz undivided ceiling (Rp::ChipTraits::roscBaseHzCeiling) at clk_ref's 25 MHz (RP2350) and
        // 12 MHz (RP2040) ceilings, CLK_REF_DIV.INT 8 bits (RP2350) and 2 bits (RP2040)
        static_assert(roscRefDivisorFor(2,
                                        2,
                                        25'000,
                                        192'000,
                                        255)
                        == 4,
                      "the RP2350 A3+ boot ROM's ROSC (DIV 2, LOW, no drive): CLK_REF_DIV 4");
        static_assert(
          roscRefDivisorFor(2,
                            10,
                            25'000,
                            192'000,
                            255)
            == 20,
          "picotool's decryption stage's ROSC (DIV 2, HIGH, every drive 7): CLK_REF_DIV 20");
        static_assert(roscRefDivisorFor(8,
                                        2,
                                        25'000,
                                        192'000,
                                        255)
                        == 1,
                      "the RP2350 A2 boot ROM's ROSC (DIV 8): CLK_REF_DIV 1");
        static_assert(roscRefDivisorFor(16,
                                        2,
                                        12'000,
                                        192'000,
                                        3)
                        == 1,
                      "the RP2040's ROSC (DIV 16): CLK_REF_DIV 1");
        static_assert(roscRefDivisorFor(8,
                                        2,
                                        12'000,
                                        192'000,
                                        255)
                        == 2,
                      "a degraded boot on the RP2350 A2's ROSC, clk_ref at a 12 MHz crystal's "
                      "rate: CLK_REF_DIV 2");
        static_assert(roscRefDivisorFor(1,
                                        20,
                                        1'000,
                                        192'000,
                                        255)
                        == 255,
                      "never above CLK_REF_DIV.INT's largest");
        static_assert(
          roscRefDivisorFor(256,
                            20,
                            25'000,
                            192'000,
                            255)
            == 1,
          "the RP2350's slowest ROSC divisor (DIV 0 or out of range: 256): CLK_REF_DIV 1");

        // How far above the boot ROM's range (Rp::ChipTraits::roscBaseHzCeiling: FREQ_RANGE LOW, every drive 0, the
        // datasheet's guarantee) the ROSC may run as a stage before the image left it, in halves: FREQ_RANGE MEDIUM,
        // HIGH and TOOHIGH run "approximately 1.33, 2 and 4 times the LOW range" (RP2350 datasheet 8.3.5, "not fully
        // characterised": 1.5, 2.5 and 5 here), and any drive bit set in FREQA or FREQB adds up to a doubling (each bit
        // adds a drive, the datasheet gives no figure: picotool's decryption stage - HIGH, every drive 7 - measured 2.9
        // times the boot range on RP2350s, 140 MHz at DIV 2, which 2.5 x 2 holds with margin). Read, never written:
        // lowering the range glitches the clock clk_sys runs from (8.3.5). Registers only.
        [[nodiscard]] inline std::uint32_t roscRaisedHalves() {
            using Rosc  = Kvasir::Peripheral::ROSC::Registers<>;
            using Range = Rosc::CTRL::FREQ_RANGEVal;
            // FREQ_RANGE's reset value 0xaa0 is none of the four (RP2350 Table 638, RP2040 Table 266): the LOW ring
            auto const    range  = get<0>(apply(read(Rosc::CTRL::freq_range)));
            std::uint32_t halves = 2;
            if(range == Range::medium) { halves = 3; }
            if(range == Range::high) { halves = 5; }
            if(range == Range::toohigh) { halves = 10; }
            // DS0..DS3 in FREQA, DS4..DS7 in FREQB (3 drive bits each), one load a register
            auto const a      = apply(read(Rosc::FREQA::ds0),
                                      read(Rosc::FREQA::ds1),
                                      read(Rosc::FREQA::ds2),
                                      read(Rosc::FREQA::ds3));
            auto const b      = apply(read(Rosc::FREQB::ds4),
                                      read(Rosc::FREQB::ds5),
                                      read(Rosc::FREQB::ds6),
                                      read(Rosc::FREQB::ds7));
            bool const driven = get<0>(a) != 0U || get<1>(a) != 0U || get<2>(a) != 0U
                             || get<3>(a) != 0U || get<0>(b) != 0U || get<1>(b) != 0U
                             || get<2>(b) != 0U || get<3>(b) != 0U;
            if(driven) { halves *= 2; }
            return halves;
        }

        // CLK_REF_DIV for clk_ref on the ring oscillator (Clocks::onRingOscillator): the ROSC's undivided ceiling
        // (Rp::ChipTraits::roscBaseHzCeiling, raised by the range and drives found: roscRaisedHalves) over ROSC.DIV's
        // divisor (RP2040 Table 270: 0xaa0 + div; RP2350 Table 643: 0xaa00 + div; 0 and other values per the traits),
        // divided further until clk_ref is within CeilingHz (Rp::ChipTraits::clkRefOnRoscHzCeiling, or a degraded
        // boot's crystal frequency). At the clk_ref ceiling: 1 at the RP2040's
        // default divisor 16 and the RP2350 A2's boot divisor 8; 4 after the A3+ boot ROM's divisor 2 (<= 24 MHz); 20
        // after picotool's decryption stage (HIGH, every drive 7, divisor 2: ~7 MHz instead of 36). At most
        // CLK_REF_DIV.INT's largest value. Registers only; a loop of at most that many multiplications, no division
        // (the M0+ has no divide instruction).
        template<std::uint64_t CeilingHz = Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling>
        [[nodiscard]] std::uint32_t roscRefDivisor() {
            static_assert(CeilingHz >= 1'000'000, "a clk_ref ceiling in whole MHz at least");
            using Div                       = Kvasir::Peripheral::ROSC::Registers<>::DIV;
            using RefDiv                    = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_REF_DIV;
            using Traits                    = Kvasir::Rp::ChipTraits;
            constexpr std::uint32_t pass    = std::to_underlying(Div::DIVVal::pass);
            constexpr std::uint32_t intMask = std::remove_cvref_t<decltype(RefDiv::_int)>::mask;
            constexpr std::uint32_t refDivMax = intMask >> std::countr_zero(intMask);
            constexpr auto baseKhz  = static_cast<std::uint32_t>(Traits::roscBaseHzCeiling / 1000);
            constexpr auto refKhz   = static_cast<std::uint32_t>(CeilingHz / 1000);
            std::uint32_t const raw = std::to_underlying(get<0>(apply(read(Div::div))));
            std::uint32_t       div = Traits::roscDivOfOther;
            if(raw >= pass && raw - pass <= Traits::roscDivMax) {
                div = raw == pass ? Traits::roscDivOfZero : raw - pass;
            }
            return roscRefDivisorFor(div, roscRaisedHalves(), refKhz, baseKhz, refDivMax);
        }
    }   // namespace Detail
}}   // namespace Kvasir::DefaultClockSettings

namespace Kvasir { namespace Clocks {
    /// The ring oscillator's drive randomisation off (ROSC FREQA DS0_RANDOM and DS1_RANDOM), its drive strengths and
    /// FREQ_RANGE kept. A stage that ran before the image may leave it on - picotool's decryption stage for an
    /// encrypted image does (enc_bootloader.c runtime_init_clocks: "Enable rosc randomisation") - and on it clk_ref on
    /// the ROSC jitters on purpose: the reference the crystal is counted against at boot
    /// (DefaultClockSettings::Detail::crystalSettled, 1/2^toleranceShift between two counts) and the clock the TIMER
    /// ticks from until the crystal takes over. FREQA applies a write only with its password; FREQB has no random
    /// bits. The frequency changes to the steady one of the drives as they are. A register read and at most one write:
    /// before initMemory() too. Clocks::onRingOscillator() runs it first. RP2350 only: the RP2040's ROSC does not
    /// randomise.
    inline void roscRandomisationOff() {
#ifdef KVASIR_CHIP_RP2350
        using Freqa  = Kvasir::Peripheral::ROSC::Registers<>::FREQA;
        auto const r = apply(read(Freqa::ds0_random), read(Freqa::ds1_random));   // one load
        if(get<0>(r) == 0U && get<1>(r) == 0U) { return; }
        apply(write(Freqa::PASSWDValC::pass), clear(Freqa::ds0_random), clear(Freqa::ds1_random));
#endif
    }

    /// clk_ref and clk_sys on the ring oscillator - the tree's safe state, from any state - with clk_ref divided to
    /// CeilingHz at most (DefaultClockSettings::detail::roscRefDivisor; by default Rp::ChipTraits::
    /// clkRefOnRoscHzCeiling): the RP2350 A3+ boot ROM runs the ROSC at divisor 2, 18.4 to 96 MHz (datasheet 8.3.1 md
    /// l.31039), over clk_ref's 25 MHz (8.2.2 md l.30741) at CLK_REF_DIV 1. A divisor that grows goes before the
    /// source, one that shrinks after it (pico-sdk clock_configure, RP2350 datasheet md l.28728, RP2040 md l.10247):
    /// clk_ref never runs faster than either setting allows; on the ROSC already, the divisor changes on the fly
    /// ("All dividers support on-the-fly divisor changes", RP2350 md l.28540, RP2040 md l.10060). Then clk_sys to
    /// clk_ref, undivided. Registers only, each glitchless switch waited for bounded (CLK_x_SELECTED); false if one
    /// does not show. The first switches of coreClockInit() and degradedClockInit(), and what a test that breaks a
    /// source on purpose does first: never break the clock clk_sys runs from. With RandomisationOff (the clock init
    /// passes Clocks::XoscStartupConfig's roscRandomisationOff) the ROSC's drive randomisation goes off before anything
    /// else (roscRandomisationOff): the tree's safe state is then a steady one. The ROSC's range and drives are left as
    /// found - lowering them glitches the clock clk_sys runs from (RP2350 datasheet 8.3.5) -: the divisor takes them
    /// into account instead (roscRefDivisor).
    template<std::uint64_t CeilingHz        = Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling,
             bool          RandomisationOff = true>
    [[nodiscard]] bool onRingOscillator() {
        using Clk = Kvasir::Peripheral::CLOCKS::Registers<>;
        using DefaultClockSettings::Detail::selectedIs;
        using DefaultClockSettings::Detail::waited;
        using Kvasir::Register::value;
        if constexpr(RandomisationOff) { roscRandomisationOff(); }
        std::uint32_t const want = DefaultClockSettings::Detail::roscRefDivisor<CeilingHz>();
        // INT 0 (= its largest + 1) is never written by Kvasir; the A3+ boot ROM leaves 5 (md l.76340)
        std::uint32_t const now = get<0>(apply(read(Clk::CLK_REF_DIV::_int)));
        if(want > now) { apply(write(Clk::CLK_REF_DIV::_int, want)); }
        apply(write(Clk::CLK_REF_CTRL::SRCValC::rosc_clksrc_ph));
        if(!waited<Kvasir::Chip::ClkSelectedBound>(
             selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected, 0>))
        {
            return false;
        }
        if(want < now) { apply(write(Clk::CLK_REF_DIV::_int, want)); }
        apply(write(Clk::CLK_SYS_CTRL::SRCValC::clk_ref));
        if(!waited<Kvasir::Chip::ClkSelectedBound>(
             selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected, 0>))
        {
            return false;
        }
        // a previous image's divider would stay: INT 1, FRAC 0 (RP2040 Table 225, RP2350 Table 592); changing it on
        // the fly is allowed (RP2040 2.15.3.3, RP2350 8.1.3.3)
        apply(write(Clk::CLK_SYS_DIV::_int, value<std::uint32_t{1}>()),
              write(Clk::CLK_SYS_DIV::frac, value<std::uint32_t{0}>()));
        return true;
    }
}}   // namespace Kvasir::Clocks

namespace Kvasir { namespace DefaultClockSettings {

    // Core voltage for the requested clock. Reset value is 1.10 V, the
    // datasheet setting for 150 MHz; above that the regulator must be raised
    // before the PLL switch. 1.15 V covers up to ~266 MHz - extend the range
    // only together with hardware validation.
    //
    // POWMAN writes are ignored unless bits 31:16 carry the 0x5AFE password: the SVD's
    // PASSWORD key field, which every write of VREG names (a compile error otherwise).
    //
    // The sequence is pico-sdk's vreg_set_voltage (hardware_vreg/vreg.c) on the RP2350, and every
    // step of it is load-bearing:
    //   - VREG_CTRL.UNLOCK first: "The regulator can be directly controlled by software, but must
    //     first be unlocked by writing a 1 to the UNLOCK field in the VREG_CTRL register" (RP2350
    //     datasheet 6.3.2). Locked, the VSEL write sets UPDATE_IN_PROGRESS and nothing else: the bit
    //     stays set for good, the voltage stays at 1.10 V and the PLL switch below runs the core at
    //     ClockSpeed on it. Seen at 200 MHz: VREG 0x80C0 -- VSEL 1.15 V, UPDATE_IN_PROGRESS -- for
    //     as long as the image ran. It cannot be relocked; pico-sdk leaves it unlocked too.
    //   - Then time for the output to get there before the PLL switch: UPDATE_IN_PROGRESS covers the
    //     register update only, and VOUT_OK cannot tell 1.10 V from 1.15 V (it asserts at 90 % of the
    //     selected voltage, 6.3.4). pico-sdk waits SYS_CLK_VREG_VOLTAGE_AUTO_ADJUST_DELAY_US, 1 ms
    //     (pico_runtime_init/runtime_init_clocks.c); the data sheet gives no settling time.
    //   - SYSCFG.AUXCTRL bit 0 cleared before that (for every image): it forces POWMAN onto the 32 kHz LPOSC, which
    //     the boot ROM's reboot() and Kvasir's own watchdog resets set before a reset (chip/WatchdogDomains.hpp
    //     forcePowmanOnLposc, releasePowmanLposc) and which survives the boot ROM's reboot (found set, 1, in a
    //     running image). On the LPOSC every POWMAN access takes ~100 us: the two bounded polls below were
    //     10 s of every boot. Nothing in this image needs it set; the next reset that needs it sets
    //     it again.
    //
    // False when the regulator's update after the VSEL write does not finish in its bound (Chip::VregUpdateBound):
    // coreClockInit then switches nothing (no PLL on a voltage that may not be there; InitResult::voltageNotSet).
    template<auto ClockSpeed>
    [[nodiscard]] bool vregInit() {
#ifdef KVASIR_CHIP_RP2350
        // every image, whatever its clock: POWMAN (and the AON timer) back on their own clock
        Kvasir::Rp::WatchdogDomains::releasePowmanLposc();
        if constexpr(ClockSpeed > 150'000'000) {
            static_assert(ClockSpeed <= 266'000'000,
                          "no validated core voltage for this clock - extend "
                          "vregInit together with hardware validation");
            using VREG     = Kvasir::Peripheral::POWMAN::Registers<>::VREG;
            using VregCtrl = Kvasir::Peripheral::POWMAN::Registers<>::VREG_CTRL;
            using Kvasir::Register::value;
            constexpr std::uint32_t vsel1v15 = 0b01100;

            apply(write(VregCtrl::PASSWORDValC::password), set(VregCtrl::unlock));

            // The regulator ignores writes while an update is in flight (6.3.2, md l.25339); an update takes
            // microseconds, so the polls are bounded (at clk_ref speed a few ms each).
            bool const idle = Detail::waited<Kvasir::Chip::VregUpdateBound>(
              Kvasir::Register::isClear(VREG::update_in_progress));
            // Only a change needs the write and the settling time. The voltage is back at 1.10 V "at
            // initial power-on or after a reset event" (6.3.2), which events the data sheet does not
            // list; a core-0-only reset keeps it, and may even find clk_sys still on the PLL here. A VSEL
            // that reads right proves nothing while an update hangs: one written locked reads 1.15 V for good.
            if(!idle || get<0>(apply(read(VREG::vsel))) != vsel1v15) {
                apply(write(VREG::PASSWORDValC::password),
                      write(VREG::vsel, value<std::uint32_t, vsel1v15>()));
                if(!Detail::waited<Kvasir::Chip::VregUpdateBound>(
                     Kvasir::Register::isClear(VREG::update_in_progress)))
                {
                    return false;
                }
                // Still before the PLL switch: clk_sys on the ROSC, which the boot ROM of an A3 runs at
                // up to 96 MHz (8.3, md l.31039). 192 000 cycles are at least 2 ms at that (1 ms is what is
                // needed); on a slow ROSC (4.6 MHz before A3) some tens of ms, once, on the boot that
                // changes the voltage.
                Kvasir::Core::spinCycles<192'000>();
            }
        }
        return true;
#elifdef KVASIR_CHIP_RP2040
        // RP2040. Reset value is 1.10 V (vsel 0b01011), the datasheet setting for 133 MHz.
        // 200 MHz at 1.15 V (0b01100) is the one overclock pico-sdk validates
        // (SYS_CLK_VREG_VOLTAGE_AUTO_ADJUST); nothing above it is.
        if constexpr(ClockSpeed > 133'000'000) {
            static_assert(ClockSpeed <= 200'000'000,
                          "no validated core voltage for this clock on the RP2040 - extend "
                          "vregInit together with hardware validation");
            using VREG = Kvasir::Peripheral::VREG_AND_CHIP_RESET::Registers<>::VREG;
            using Kvasir::Register::value;
            constexpr std::uint32_t vsel1v15 = 0b01100;
            apply(write(VREG::vsel, value<std::uint32_t, vsel1v15>()));
            // The RP2040 regulator has no "update in progress" flag; pico-sdk waits 1 ms.
            // This runs before the crystal is up, on the ring oscillator at up to ~12 MHz,
            // so the wait is counted: 24 000 cycles are at least 2 ms at that (1 ms is what is
            // needed), and only a few ms at the slowest.
            Kvasir::Core::spinCycles<24'000>();
        }
        return true;
#else
        static_assert(ClockSpeed <= 150'000'000,
                      "no POWMAN register description - cannot raise the core "
                      "voltage this clock needs");
        return true;
#endif
    }

    namespace Detail {
        // The QMI's M0_TIMING for the flash at the final clock: divider, sample delay,
        // deselect time (the fields: FlashTimingMath.hpp, with flashClkdiv and bootClkdiv). Applied by
        // XipReadMode::apply() in peripheryClockInit(), from RAM, after the PLL switch - see flashInit() for why
        // not earlier.
#ifdef KVASIR_CHIP_RP2350
        template<auto ClockSpeed,
                 auto MaxFlashFreq>
        constexpr std::uint32_t flashTiming() {
            constexpr FlashTimingFields f = flashTimingFields<ClockSpeed, MaxFlashFreq>();
            using Timing                  = Kvasir::Peripheral::QMI::Registers<0>::M0_TIMING;
            using Kvasir::Register::deposit;
            return deposit(Timing::cooldown, f.cooldown)
                 | deposit(Timing::min_deselect, f.minDeselect)
                 | deposit(Timing::rxdelay, f.rxdelay) | deposit(Timing::clkdiv, f.clkdiv);
        }
#endif

        // A degraded boot's M0_TIMING (peripheryClockInit; Clocks::DegradedBoot): the final timing with the boot's
        // divider - or one more where the final sample delay needs it. It reads on the ROSC and the crystal, and at the
        // full clock: QMI samples "simultaneously with the launch of the next SCK edge, plus any delay configured by
        // M0_TIMING.RXDELAY" (RP2350 datasheet 12.14.3, md l.66099), counted in half clk_sys cycles (md l.66440), and the
        // flash launches its bit half an SCK period - CLKDIV half clk_sys cycles - before that edge: an RXDELAY below
        // CLKDIV samples the bit in its window at a slow clock (from 233 MHz on the final RXDELAY is 4: CLKDIV 5), and at
        // the full clock flashInit's argument holds (the round trip is at most half an SCK period at that divider).
        // Every field but CLKDIV is the final one, so the switch-up writes CLKDIV alone - the one field the QMI takes
        // while it fetches (md l.66441), whatever another core runs from flash.
#ifdef KVASIR_CHIP_RP2350
        template<auto ClockSpeed,
                 auto MaxFlashFreq>
        constexpr std::uint32_t degradedFlashTiming() {
            using Timing                    = Kvasir::Peripheral::QMI::Registers<0>::M0_TIMING;
            constexpr std::uint32_t full    = flashTiming<ClockSpeed, MaxFlashFreq>();
            constexpr std::uint32_t rxdelay = Kvasir::Register::extract(Timing::rxdelay, full);
            constexpr std::uint32_t boot    = bootClkdiv<ClockSpeed, MaxFlashFreq>();
            constexpr std::uint32_t div     = rxdelay < boot ? boot : rxdelay + 1;
            static_assert(Clocks::Detail::readsAtAnySlowerClock(rxdelay, div),
                          "a degraded boot's flash timing reads at every clock up to the full one "
                          "(XipTiming.hpp)");
            return (full & ~Timing::clkdiv.mask) | Kvasir::Register::deposit(Timing::clkdiv, div);
        }
#endif
    }   // namespace Detail

    // Before the PLL switch, from flash, on the ring oscillator: only the divider.
    //
    // CLKDIV is the one M0_TIMING field the QMI lets software change while it is fetching;
    // everything else needs the QMI idle, which code running from flash cannot promise.
    // And the sample delay that is right at the final clock is wrong here: with the
    // divider at 2 the next bit lands half an SCK period after the sample edge, which at
    // ROSC speed is long before a 7.5 ns rxdelay samples. Divider 4 with the bootrom's rxdelay 2
    // reads clean at ROSC and at any final clk_sys the divider rule allows, so this is
    // what the code between here and peripheryClockInit() runs on - or the final divider,
    // when a slow flash needs a larger one.
    template<auto ClockSpeed,
             auto MaxFlashFreq = 100'000'000>
    void flashInit() {
#ifdef KVASIR_CHIP_RP2350
        using namespace Kvasir::Peripheral::QMI;
        using QMI = Registers<0>;
        (void)Detail::flashTiming<ClockSpeed, MaxFlashFreq>();   // the static_asserts
        constexpr std::uint32_t bootClkdiv = Detail::bootClkdiv<ClockSpeed, MaxFlashFreq>();
        // This divider with rxdelay 2 (XipReadMode::TimingAtClkRef, which the resus handler runs
        // coreClockInit() on) samples half an SCK period plus one clk_sys cycle after the edge the
        // flash launches on. The bit is valid from 10 ns after that edge at the latest: 2.5 ns
        // clk_sys to QSPI output + 1.5 ns QSPI input to clk_sys (RP2350 datasheet Table 1401,
        // 3.3 V) + 6 ns tCLQV (W25Q128JV AC table; the W25Q64JV family). Holds up to ~300 MHz.
        constexpr unsigned long long samplePs = (bootClkdiv / 2 + 1) * 1'000'000'000'000ULL
                                              / static_cast<unsigned long long>(ClockSpeed);
        static_assert(samplePs >= 10'000,
                      "clk_sys too fast for the boot/resus flash timing: the flash's data is not "
                      "valid yet when the QMI samples it (see flashInit)");
        apply(write(QMI::M0_TIMING::clkdiv, value<std::uint32_t, bootClkdiv>()));
        // A larger divider is only in effect after the next QMI access, and it has to be before
        // clk_sys goes up (RP2350 datasheet, Table 1406 M0_TIMING.CLKDIV): the next fetch may hit
        // the XIP cache, so read the uncached alias (XIP_NOCACHE_NOALLOC_BASE, 2.2 address map).
        Kvasir::Core::dsb();
        (void)Kvasir::Memory::load<std::uint32_t>(Kvasir::Flash::XipReadMode::xipNoCacheBase);
        Kvasir::Core::dsb();
#endif

        // Restore XIP cache to reset state. The debugger may disable it during flash writes;
        // a run_low reset leaves peripheral state as-is, so this ensures the cache is always
        // enabled regardless of reset cause.
        apply(Kvasir::Peripheral::XIP_CTRL::Registers<>::CTRL::overrideDefaults());
    }

    namespace Detail {
        // The TIMER's microsecond tick, in every image: the generator divides clk_ref (the crystal, after
        // coreClockInit's switch) by CYCLES. RP2040: WATCHDOG.TICK (4.7.2, Table 571: ENABLE resets to 1, CYCLES to
        // 0 - no tick), which the TIMER needs to count at all (4.6.4: "The Watchdog tick ... must be running for the
        // timer to start counting"). RP2350: TICKS.TIMER0_CTRL / TIMER0_CYCLES (8.5, Tables 656-657, ENABLE resets
        // to 0); "Before changing the cycle count, always stop the tick generator" (8.5.1). And TIMER (TIMER0) out
        // of reset: FirstInitStep holds it there. With it the TIMER counts microseconds in an image that clocks
        // itself by SysTick too, which AnnouncedReset's and uc_log's bounded waits time themselves by
        // (kvasir_announced_reset_time_us); a TimerClock in the list configures the same values again.
        // False if the TIMER's reset does not finish (bounded).
        template<auto CrystalSpeed>
        [[nodiscard]] bool startTimerTick() {
            static_assert(CrystalSpeed % 1'000'000 == 0,
                          "the TIMER tick needs clk_ref in whole MHz");
            static constexpr auto cycles = static_cast<std::uint32_t>(CrystalSpeed / 1'000'000);
            static_assert(cycles > 0 && cycles < (1U << 9U),
                          "the tick's CYCLES field is nine bits");
            using Kvasir::Register::value;
            using RST = Kvasir::Peripheral::RESETS::Registers<0>;
#ifdef KVASIR_CHIP_RP2350
            using Ticks = Kvasir::Peripheral::TICKS::Registers<>;
            apply(clear(Ticks::TIMER0_CTRL::enable));
            apply(write(Ticks::TIMER0_CYCLES::timer0_cycles, value<cycles>()));
            apply(set(Ticks::TIMER0_CTRL::enable));
            apply(clear(RST::RESET::timer0));
            return waited<Kvasir::Chip::ResetDoneBound>(
              Kvasir::Register::isSet(RST::RESET_DONE::timer0));
#else
            using Tick = Kvasir::Peripheral::WATCHDOG::Registers<>::TICK;
            apply(clear(Tick::enable));
            apply(write(Tick::cycles, value<cycles>()), set(Tick::enable));
            apply(clear(RST::RESET::timer));
            return waited<Kvasir::Chip::ResetDoneBound>(
              Kvasir::Register::isSet(RST::RESET_DONE::timer));
#endif
        }

        // One PLL from reset to running at S (RP2040 DS 2.18.3, RP2350 DS 8.6.4 "Configuration": reset, REFDIV/FBDIV, power up
        // the VCO, wait for LOCK, the post dividers, then power them up). Registers only: coreClockInit runs before
        // initMemory(). False, with the post dividers still off, if the reset or the lock does not come in its bound
        // (LockBound: Chip::PllLockBound at the clk_sys the wait runs on).
        template<typename Pll,
                 auto        ResetField,
                 auto        DoneField,
                 PllSettings S,
                 typename LockBound>
        [[nodiscard,
          gnu::always_inline]] inline bool
        pllInit() {
            using Kvasir::Register::value;
            // reset pll
            apply(set(ResetField));
            apply(clear(ResetField));
            if(!waited<Kvasir::Chip::ResetDoneBound>(Kvasir::Register::isSet(DoneField))) {
                return false;
            }

            apply(Pll::CS::overrideDefaults(clear(Pll::CS::bypass),
                                            write(Pll::CS::refdiv, value<S.refdiv>())));

            apply(write(Pll::FBDIV_INT::fbdiv_int, value<S.fbdiv>()));

            apply(Pll::PWR::overrideDefaults(clear(Pll::PWR::vcopd),
                                             clear(Pll::PWR::pd),
                                             set(Pll::PWR::postdivpd)));

            // wait for PLL lock
            if(!waited<LockBound>(Kvasir::Register::isSet(Pll::CS::lock))) { return false; }

            apply(Pll::PRIM::overrideDefaults(write(Pll::PRIM::postdiv1, value<S.pd1>()),
                                              write(Pll::PRIM::postdiv2, value<S.pd2>())));

            apply(Pll::PWR::overrideDefaults(clear(Pll::PWR::vcopd),
                                             clear(Pll::PWR::pd),
                                             clear(Pll::PWR::postdivpd)));
            return true;
        }
    }   // namespace Detail

    namespace Detail {
        // A generator without a glitchless mux stopped before its AUXSRC changes (RP2040 datasheet 2.15.3.2, RP2350
        // 8.1.3.2). RP2350: CTRL.ENABLED follows ENABLE once it has stopped (Tables 594, 600, 603), waited for bounded;
        // RP2040: no such bit - three cycles of the slowest old source (the ROSC, Rp::ChipTraits::roscHzFloor) at the
        // fastest clk_sys, counted (pico-sdk clock_configure: "Delay for 3 cycles of the target clock", md l.10247).
        // False if it did not stop.
        template<typename Ctrl>
        [[nodiscard,
          gnu::always_inline]] inline bool
        stopGenerator() {
            apply(clear(Ctrl::enable));
#ifdef KVASIR_CHIP_RP2350
            return waited<Kvasir::Chip::ClkSelectedBound>(Kvasir::Register::isClear(Ctrl::enabled));
#else
            constexpr auto floorHz = Kvasir::Rp::ChipTraits::roscHzFloor;
            Kvasir::Core::spinCycles<static_cast<std::uint32_t>(
              3 * ((Kvasir::Rp::ChipTraits::cpuHzCeiling + floorHz - 1) / floorHz))>();
            return true;
#endif
        }

        // A generator without a glitchless mux running from `Src` (one of its AUXSRC values): ENABLE and AUXSRC in one
        // load
        template<typename Ctrl,
                 auto Src>
        [[nodiscard,
          gnu::always_inline]] inline bool
        runsFrom() {
            auto const c = apply(read(Ctrl::enable), read(Ctrl::auxsrc));
            return static_cast<bool>(get<0>(c)) && get<1>(c) == Src;
        }

        // clk_usb and clk_adc to one source: stopped, the source, started (no glitchless mux)
        template<typename UsbSrc,
                 typename AdcSrc>
        [[nodiscard]] bool usbAdcTo(UsbSrc usb,
                                    AdcSrc adc) {
            using Clk = Kvasir::Peripheral::CLOCKS::Registers<>;
            if(!stopGenerator<Clk::CLK_USB_CTRL>() || !stopGenerator<Clk::CLK_ADC_CTRL>()) {
                return false;
            }
            apply(write(usb), write(adc));
            apply(set(Clk::CLK_USB_CTRL::enable), set(Clk::CLK_ADC_CTRL::enable));
            return true;
        }

        // A PLL out of reset and locked (RESETS before its registers, kvasir-chip-rp's rule)
        template<typename Pll,
                 auto ResetField,
                 auto DoneField>
        [[nodiscard,
          gnu::always_inline]] inline bool
        pllUp() {
            return !apply(read(ResetField)) && apply(read(DoneField)) && apply(read(Pll::CS::lock));
        }

        // clk_sys on PLL_SYS: the glitchless mux on its aux input (CLK_SYS_SELECTED one-hot over SRC, RP2040 Table 226,
        // RP2350 Table 593) and the aux mux on PLL_SYS
        [[nodiscard,
          gnu::always_inline]] inline bool
        sysOnPllSys() {
            using Sys = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_SYS_CTRL;
            return Kvasir::Register::fieldEquals(
                     selectedIs<
                       Kvasir::Peripheral::CLOCKS::Registers<>::CLK_SYS_SELECTED::clk_sys_selected,
                       1>)
                && get<0>(apply(read(Sys::auxsrc))) == Sys::AUXSRCVal::clksrc_pll_sys;
        }
    }   // namespace Detail

    // The boot's clock tree, from whatever the boot ROM, a previous image or a resus left: clk_ref on the crystal,
    // clk_sys = clk_peri on PLL_SYS at ClockSpeed, clk_usb and clk_adc on PLL_USB at 48 MHz. Registers only (it runs
    // before initMemory(), and whatever it wrote to .data or .bss would be wiped), but for the crystal check's record
    // in .noInit, which initMemory() leaves (Clocks::CrystalCheck, Clocks::lastInitCrystalCheck()). Every wait is bounded
    // (detail::waited, OnTimeout::Report): a step that does not finish stops the init there instead of hanging, and
    // Kvasir::Clocks::initResult() reads from the registers how far it got - peripheryClockInit() asks it at boot, the
    // resus handler after a repair.
    template<auto ClockSpeed,
             auto CrystalSpeed,
             auto MaxFlashFreq = 100'000'000>
    void coreClockInit() {
        using Kvasir::Register::value;

        static constexpr auto pllSettings    = Detail::calcPllSettings(ClockSpeed, CrystalSpeed);
        static constexpr auto usbPllSettings = Detail::calcPllSettings(48'000'000, CrystalSpeed);

        static_assert(pllSettings.refdiv != 0,
                      "no PLL setting for ClockSpeed: none comes nearer than ClockSpeed itself "
                      "(the PLL gives 750 MHz / 49 at the least, see detail::calcPllSettings)");
        static_assert(usbPllSettings.refdiv != 0, "no USB PLL setting for 48 MHz");
        // exactly, or the message says by how much it is missed
        Prescaler::assertInTolerance<Detail::pllOutput(CrystalSpeed, pllSettings),
                                     ClockSpeed,
                                     Prescaler::Tolerance{0, 1},
                                     "clk_sys PLL">();
        Prescaler::assertInTolerance<Detail::pllOutput(CrystalSpeed, usbPllSettings),
                                     48'000'000,
                                     Prescaler::Tolerance{0, 1},
                                     "clk_usb PLL">();

        using PeriClock   = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_PERI_CTRL;
        using SysClock    = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_SYS_CTRL;
        using RefClock    = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_REF_CTRL;
        using RefClockDiv = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_REF_DIV;
        using UsbClock    = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_USB_CTRL;
        using AdcClock    = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_ADC_CTRL;
        using SysSelected = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_SYS_SELECTED;
        using RefSelected = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_REF_SELECTED;
        using RST         = Kvasir::Peripheral::RESETS::Registers<0>;
        using PLL         = Kvasir::Peripheral::PLL::Registers<0>;
        using USBPLL      = Kvasir::Peripheral::PLL::Registers<1>;
        using Detail::waited;

        // The crystal check's record (Clocks::CrystalCheck, where Clocks::XoscStartupConfig records): started before
        // anything, so an init that stops before the crystal leaves notRun, and with the ROSC's randomisation as the
        // stage before left it
        Clocks::CrystalCheck* const crystalCheck = Detail::initRecord<CrystalSpeed>();
        if constexpr(Detail::crystalRecordFor<CrystalSpeed>()) {
            Detail::startCrystalRecord(*crystalCheck);
        }

        // clk_usb / clk_adc off first (their destinations are in reset at boot; a resus repair resets PLL_USB
        // below anyway): only the last step turns them on again, so their enables tell initResult() a finished init
        apply(clear(UsbClock::enable), clear(AdcClock::enable));

        // Voltage first, then flash timing, then the PLL switch - all three
        // still running from ROSC, so the core never executes a cycle at the
        // new frequency on the old voltage. A regulator that does not take the voltage stops the init after the
        // switches to the ROSC below (InitResult::voltageNotSet): no crystal or PLL on it, and clk_sys off a PLL a
        // core reset left it on.
        bool const voltageSet = vregInit<ClockSpeed>();
        flashInit<ClockSpeed, MaxFlashFreq>();

        // After a core-only reset (RP2040 datasheet 2.4.2.9, RP2350 7.3.1) clk_sys may still run on PLL_SYS via its
        // aux mux. So: glitchless muxes to safe sources first (Clocks::onRingOscillator: clk_ref on the ROSC divided
        // to its ceiling, clk_sys on clk_ref, polling CLK_x_SELECTED), aux muxes changed only while deselected,
        // generators without a glitchless mux disabled for two source cycles first (RP2040 2.15.3.2, RP2350
        // 8.1.3.2). Field writes on purpose: overrideDefaults would also reset AUXSRC (RP2350 Table 591).
        if(!Clocks::onRingOscillator<Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling,
                                     Detail::roscRandomisationOffFor<CrystalSpeed>()>())
        {
            return;
        }

        // clk_peri has no glitchless mux: disable, let it stop, aux to clk_sys; enabled again after the PLL. Its
        // destinations (UART, SPI) are held in reset by FirstInitStep as well.
        apply(clear(PeriClock::enable));
#ifdef KVASIR_CHIP_RP2350
        // CTRL.ENABLED follows ENABLE once the generator has stopped (RP2350 Table 594, 8.1.3.2)
        if(!waited<Kvasir::Chip::ClkSelectedBound>(Kvasir::Register::isClear(PeriClock::enabled))) {
            return;
        }
        // never written before: INT 1 (Table 595, reset 1)
        apply(write(Kvasir::Peripheral::CLOCKS::Registers<>::CLK_PERI_DIV::_int,
                    value<std::uint32_t{1}>()));
#else
        // the RP2040 has no ENABLED bit: two cycles of the old source (clk_sys or slower) pass in these
        Kvasir::Core::spinCycles<64>();
#endif
        apply(write(PeriClock::AUXSRCValC::clk_sys));

        // A clk_sys resus (Clocks::Resus) survives a core reset: the clocks block is not
        // reset by SYSRESETREQ, so after an unhandled event every debugger reset boots with
        // clk_sys forced to clk_ref, the PLL switch below has no effect, and the flash
        // timing peripheryClockInit() applies for ClockSpeed reads garbage at 12 MHz - a
        // HardFault before main, on every reset, until the resus is released.
        // clk_sys is on clk_ref now (CLK_SYS_SELECTED said so), so releasing it changes nothing here.
        {
            using ResusCtrl   = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_SYS_RESUS_CTRL;
            using ResusStatus = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_SYS_RESUS_STATUS;
            if(apply(read(ResusStatus::resussed))) {
                apply(set(ResusCtrl::clear));
                apply(clear(ResusCtrl::clear));
            }
        }
        if(!voltageSet) { return; }

        // the crystal: "XOSC startup takes several milliseconds" (RP2040 datasheet 2.15.2 md l.9904, RP2350 8.1 md
        // l.28379), on clk_ref on the ROSC (Chip::XoscStableBoundFor counts at its ceiling), then
        // Clocks::XoscStartupConfig's check
        if(!Detail::startCrystal<CrystalSpeed>(crystalCheck)) { return; }

        // clk_ref to the crystal, then undivided, and the TIMER's microsecond tick from it - before the PLLs, so a PLL
        // that does not lock leaves clk_sys on clk_ref = the crystal (where a resus puts it too) with the TIMER and the
        // frequency counter's reference true. The source before the divisor: on the ROSC clk_ref runs divided
        // (Clocks::onRingOscillator: 4 after the RP2350 A3+ boot ROM's ROSC divisor 2, "Bootrom changes" md l.76340),
        // and the divisor 1 first would run clk_ref - and clk_sys on it - at up to 96 MHz (8.3 md l.31039), over
        // clk_ref's 25 MHz (8.2.2 md l.30741); a divisor that shrinks goes after the source (pico-sdk clock_configure,
        // md l.28728)
        apply(write(RefClock::SRCValC::xosc_clksrc));
        if(!waited<Kvasir::Chip::ClkSelectedBound>(
             Detail::selectedIs<RefSelected::clk_ref_selected, 2>))
        {
            return;
        }
        apply(write(RefClockDiv::_int, value<std::uint32_t{1}>()));
        if(!Detail::startTimerTick<CrystalSpeed>()) { return; }

        {   //sys pll, waited for with clk_sys on clk_ref = the crystal
            if(!Detail::pllInit<PLL,
                                RST::RESET::pll_sys,
                                RST::RESET_DONE::pll_sys,
                                pllSettings,
                                Kvasir::Chip::PllLockBound<CrystalSpeed>>())
            {
                return;
            }

            // clk_sys to the PLL: the aux mux first, while the glitchless mux is still on clk_ref, then the switch
            apply(write(SysClock::AUXSRCValC::clksrc_pll_sys));
            apply(write(SysClock::SRCValC::clksrc_clk_sys_aux));
            if(!waited<Kvasir::Chip::ClkSelectedBound>(
                 Detail::selectedIs<SysSelected::clk_sys_selected, 1>))
            {
                return;
            }

            // enable periphery clock (its AUXSRC is clk_sys since above)
            apply(set(PeriClock::enable));
        }

        {   //usb pll, waited for with clk_sys on PLL_SYS
            if(!Detail::pllInit<USBPLL,
                                RST::RESET::pll_usb,
                                RST::RESET_DONE::pll_usb,
                                usbPllSettings,
                                Kvasir::Chip::PllLockBound<ClockSpeed>>())
            {
                return;
            }

            // clk_usb / clk_adc: no glitchless mux - the source while disabled, then the enable
            apply(write(UsbClock::AUXSRCValC::clksrc_pll_usb),
                  write(AdcClock::AUXSRCValC::clksrc_pll_usb));
            apply(set(UsbClock::enable), set(AdcClock::enable));
        }
    }

    // The tree Clocks::DegradedBoot (DegradedBoot.hpp) runs a boot on after the clock init failed in too many boots in
    // a row - degraded only as far as the failure needs, from whatever coreClockInit() left:
    //   - the crystal does not run (XOSC.STATUS.STABLE clear): clk_ref and clk_sys on the ring oscillator
    //     (Clocks::onRingOscillator), clk_ref divided to CrystalSpeed at most (the ticks, below);
    //   - the crystal runs: clk_ref on it, undivided, and clk_sys on clk_ref - unless clk_sys runs from a locked
    //     PLL_SYS already (only PLL_USB failed), where it stays at full speed;
    // then clk_peri on clk_sys, the TIMER ticking from clk_ref, and clk_usb and clk_adc on the ROSC or the crystal: no
    // block an image releases from reset is left without a clock (the datasheets do not say whether RESET_DONE of a
    // block whose clock is stopped ever sets: RP2040 2.14 md l.9471, RP2350 7.5 md l.27797). clk_usb's source is what
    // Clocks::degradedTree() reads, so it is the last step: a degraded tree is one whose set-up finished (a TIMER that
    // did not leave reset ends in the clock-init panic, not in a boot DegradedBoot never retries). No PLL is started
    // here - the switch-up tries both (startSources). Registers only, every wait bounded; DegradedTree::none if a
    // switch does not show (the boot then ends in the clock-init panic, as without a DegradedBoot).
    //
    // What it costs until the switch-up: no USB (clk_usb is not 48 MHz) and the ADC at the ROSC's or the crystal's
    // rate; on the ROSC and the crystal every divider a driver computed from ClockSpeed (baud rates, PWM, SPI, I2C,
    // PIO) and SysTick off by ClockSpeed / clk_sys; the flash on the boot's divider (peripheryClockInit); on the ROSC
    // the RP2040's RTC without its clock (Rtc.hpp runs clk_rtc from the crystal) and its stack canary seed from ROSC
    // RANDOMBIT, which is not random while the cores run from the ROSC (Rosc.hpp). The ticks: the TIMER and the
    // watchdog count ticks the tick generators divide from clk_ref ("The tick generators use clk_ref as their reference
    // clock", RP2350 datasheet 8.5 md l.31547, TICKS TIMER0/TIMER1/WATCHDOG; the RP2040's one tick, WATCHDOG.TICK,
    // "clk_tick, is driven from clk_ref", 4.7.2 md l.30072), CYCLES = the crystal's MHz as every Kvasir tick user
    // writes it (a TimerClock, the watchdog driver, coreClockInit). On the crystal they stay exact. On the ROSC clk_ref
    // runs at most at the crystal's frequency (the ROSC itself: RP2040 1.8 to 12 MHz, RP2350 4.6 to 24 MHz at the boot
    // divisor, datasheet 2.17 md l.12313, 8.3.1 md l.31035), so a tick lasts at least its microsecond: the TIMER runs
    // slow (up to the crystal over the ROSC's floor) and an armed watchdog bites late, never early. At the switch-up
    // the ticks become exact: a watchdog count started on slower ticks then ends sooner, but never before its nominal
    // time after the last feed.
    template<auto CrystalSpeed>
    [[nodiscard]] Clocks::DegradedTree degradedClockInit() {
        using Clocks::DegradedTree;
        using Clk  = Kvasir::Peripheral::CLOCKS::Registers<>;
        using XOSC = Kvasir::Peripheral::XOSC::Registers<>;
        using RST  = Kvasir::Peripheral::RESETS::Registers<0>;
        using PLL  = Kvasir::Peripheral::PLL::Registers<0>;
        using Detail::selectedIs;
        using Detail::waited;
        using Kvasir::Register::value;
        // clk_ref on the ROSC at most at the crystal's frequency, and never over its own ceiling
        constexpr std::uint64_t roscRefHz
          = Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling < static_cast<std::uint64_t>(CrystalSpeed)
            ? Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling
            : static_cast<std::uint64_t>(CrystalSpeed);
        DegradedTree tree{DegradedTree::none};
        if(!apply(read(XOSC::STATUS::stable))) {
            if(!Clocks::onRingOscillator<roscRefHz,
                                         Detail::roscRandomisationOffFor<CrystalSpeed>()>())
            {
                return DegradedTree::none;
            }
            tree = DegradedTree::ringOscillator;
        } else {
            // CLK_x_SELECTED is one-hot over CTRL.SRC (RP2040 Tables 223/226, RP2350 Tables 590/593); the source before
            // a divisor that shrinks (onRingOscillator)
            if(!Kvasir::Register::fieldEquals(
                 selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected, 2>))
            {
                apply(write(Clk::CLK_REF_CTRL::SRCValC::xosc_clksrc));
                if(!waited<Kvasir::Chip::ClkSelectedBound>(
                     selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected, 2>))
                {
                    return DegradedTree::none;
                }
            }
            apply(write(Clk::CLK_REF_DIV::_int, value<std::uint32_t{1}>()));
            bool const onPllSys
              = Detail::sysOnPllSys()
             && Detail::pllUp<PLL, RST::RESET::pll_sys, RST::RESET_DONE::pll_sys>();
            if(!onPllSys) {
                apply(write(Clk::CLK_SYS_CTRL::SRCValC::clk_ref));
                if(!waited<Kvasir::Chip::ClkSelectedBound>(
                     selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected, 0>))
                {
                    return DegradedTree::none;
                }
                // a previous image's divider would stay (onRingOscillator)
                apply(write(Clk::CLK_SYS_DIV::_int, value<std::uint32_t{1}>()),
                      write(Clk::CLK_SYS_DIV::frac, value<std::uint32_t{0}>()));
            }
            tree = onPllSys ? DegradedTree::noPllUsb : DegradedTree::crystal;
        }
        // clk_peri: no glitchless mux - stopped, clk_sys, started
        if(!Detail::stopGenerator<Clk::CLK_PERI_CTRL>()) { return DegradedTree::none; }
        apply(write(Clk::CLK_PERI_CTRL::AUXSRCValC::clk_sys));
        apply(set(Clk::CLK_PERI_CTRL::enable));
        if(!Detail::startTimerTick<CrystalSpeed>()) { return DegradedTree::none; }
        bool const marked = tree == DegradedTree::ringOscillator
                            ? Detail::usbAdcTo(Clk::CLK_USB_CTRL::AUXSRCValC::rosc_clksrc_ph,
                                               Clk::CLK_ADC_CTRL::AUXSRCValC::rosc_clksrc_ph)
                            : Detail::usbAdcTo(Clk::CLK_USB_CTRL::AUXSRCValC::xosc_clksrc,
                                               Clk::CLK_ADC_CTRL::AUXSRCValC::xosc_clksrc);
        return marked ? tree : DegradedTree::none;
    }

    // The crystal started without waiting for it, for a caller that looks again on its own schedule (Clocks::
    // DegradedBoot's and Resus's tries: a missing crystal does not hold their loop for XoscStableBoundFor): XOSC.CTRL
    // enabled at CrystalSpeed's range unless STATUS.ENABLED says it is on already (a write while it starts up is not
    // needed; RP2040 datasheet Table 261 md l.12237, RP2350 Table 632 md l.30944). True if it is stable now. What it
    // found goes into the run-time try's record (Clocks::Detail::crystalCheckOfTry, Clocks::lastTryCrystalCheck())
    // where Clocks::XoscStartupConfig records.
    template<auto CrystalSpeed>
    [[nodiscard]] bool crystalStarted() {
        using XOSC                         = Kvasir::Peripheral::XOSC::Registers<>;
        using Outcome                      = Clocks::CrystalCheck::Outcome;
        constexpr bool              record = Detail::crystalRecordFor<CrystalSpeed>();
        Clocks::CrystalCheck* const check  = Detail::tryRecord<CrystalSpeed>();
        if constexpr(record) {
            Detail::startCrystalRecord(*check);
            Detail::beginCrystalCheck<CrystalSpeed>(*check);
        }
        auto const st
          = apply(read(XOSC::STATUS::stable), read(XOSC::STATUS::enabled));   // one load
        if(static_cast<bool>(get<0>(st))) { return Detail::crystalSettled<CrystalSpeed>(check); }
        if(static_cast<bool>(get<1>(st))) {
            if constexpr(record) { check->outcome = Outcome::stillNotStable; }
        } else {
            Detail::enableCrystal<CrystalSpeed>();
            if constexpr(record) { check->outcome = Outcome::startedNow; }
        }
        return false;
    }

    // Run time, from a tree whose clk_sys does not run from the sources the full tree needs (a degraded boot, a resus
    // repair that failed): the voltage, the crystal and the PLLs brought up while interrupts stay on - nothing
    // switched, every wait bounded at the clock it runs on (clk_sys = clk_ref: the ROSC divided to Rp::ChipTraits::
    // clkRefOnRoscHzCeiling, or the crystal; PLL_SYS after a repair or a degraded boot that stopped at PLL_USB). A PLL
    // clk_sys runs from is left alone; clk_usb and clk_adc are stopped first only when they run from PLL_USB (a
    // degraded tree's run from the ROSC or the crystal). Returns the first source that does not come, or ok;
    // switchToSources() then switches, interrupts masked. From flash: the timing it is on reads at every clock involved
    // (flashInit's boot timing, a degraded boot's degradedFlashTiming, the resus's TimingAtClkRef).
    // The caller's loop is held for the bound of a source that does not come: a crystal that does not start
    // XoscStableBoundFor (~0.85 s on an RP2350 A2's ROSC at the default's 100 ms, measured; ~1.6 s at XoscDelay's
    // 192 ms) and then XoscMeasured's counts (Clocks::XoscStartupConfig), a PLL PllLockBound - crystalStarted() first keeps the crystal's out of it.
    template<auto ClockSpeed,
             auto CrystalSpeed>
    [[nodiscard]] Clocks::InitResult startSources() {
        using Clocks::InitResult;
        static constexpr auto pllSettings    = Detail::calcPllSettings(ClockSpeed, CrystalSpeed);
        static constexpr auto usbPllSettings = Detail::calcPllSettings(48'000'000, CrystalSpeed);
        // clk_sys = clk_ref while a PLL comes up: on the ROSC or the crystal, whichever may be faster
        static constexpr std::uint64_t refHz
          = Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling > static_cast<std::uint64_t>(CrystalSpeed)
            ? Kvasir::Rp::ChipTraits::clkRefOnRoscHzCeiling
            : static_cast<std::uint64_t>(CrystalSpeed);
        using Clk    = Kvasir::Peripheral::CLOCKS::Registers<>;
        using XOSC   = Kvasir::Peripheral::XOSC::Registers<>;
        using RST    = Kvasir::Peripheral::RESETS::Registers<0>;
        using PLL    = Kvasir::Peripheral::PLL::Registers<0>;
        using USBPLL = Kvasir::Peripheral::PLL::Registers<1>;

        if(!vregInit<ClockSpeed>()) { return InitResult::voltageNotSet; }
        if(!apply(read(XOSC::STATUS::stable))) {
            Clocks::CrystalCheck* const check = Detail::tryRecord<CrystalSpeed>();
            if constexpr(Detail::crystalRecordFor<CrystalSpeed>()) {
                Detail::startCrystalRecord(*check);
            }
            if(!Detail::startCrystal<CrystalSpeed>(check)) { return InitResult::xoscNotStable; }
        }
        bool const sysOnPll = Detail::sysOnPllSys();
        if(sysOnPll) {
            if(!Detail::pllUp<PLL, RST::RESET::pll_sys, RST::RESET_DONE::pll_sys>()) {
                return InitResult::pllSysNotLocked;
            }
        } else if(!Detail::pllInit<PLL,
                                   RST::RESET::pll_sys,
                                   RST::RESET_DONE::pll_sys,
                                   pllSettings,
                                   Kvasir::Chip::PllLockBound<refHz>>())
        {
            return InitResult::pllSysNotLocked;
        }
        using Usb                    = Clk::CLK_USB_CTRL;
        using Adc                    = Clk::CLK_ADC_CTRL;
        constexpr auto usbFromPllUsb = Usb::AUXSRCVal::clksrc_pll_usb;
        constexpr auto adcFromPllUsb = Adc::AUXSRCVal::clksrc_pll_usb;
        bool const     usbOn         = Detail::runsFrom<Usb, usbFromPllUsb>();
        bool const     adcOn         = Detail::runsFrom<Adc, adcFromPllUsb>();
        if(usbOn && adcOn && Detail::pllUp<USBPLL, RST::RESET::pll_usb, RST::RESET_DONE::pll_usb>())
        {
            return InitResult::ok;
        }
        // nothing may run from PLL_USB while it is reset
        if(usbOn || adcOn) {
            if(!Detail::stopGenerator<Usb>() || !Detail::stopGenerator<Adc>()) {
                return InitResult::clockSwitchNotTaken;
            }
        }
        bool const usbPll = sysOnPll ? Detail::pllInit<USBPLL,
                                                       RST::RESET::pll_usb,
                                                       RST::RESET_DONE::pll_usb,
                                                       usbPllSettings,
                                                       Kvasir::Chip::PllLockBound<ClockSpeed>>()
                                     : Detail::pllInit<USBPLL,
                                                       RST::RESET::pll_usb,
                                                       RST::RESET_DONE::pll_usb,
                                                       usbPllSettings,
                                                       Kvasir::Chip::PllLockBound<refHz>>();
        return usbPll ? InitResult::ok : InitResult::pllUsbNotLocked;
    }

    // The switch after startSources(), interrupts masked by the caller (a resus handler must not run in between): the
    // sources checked again (an interrupt may have reset one meanwhile), clk_ref to the crystal, then undivided (the
    // source before a divisor that shrinks), clk_sys to PLL_SYS through its aux mux (from clk_ref), clk_peri on
    // clk_sys, clk_usb and clk_adc to PLL_USB - each step skipped where the tree is there already. The TIMER's tick
    // keeps the crystal's CYCLES the boot (or degradedClockInit) gave it: it ticks true from the switch on. Registers
    // only, bounded; the flash keeps its timing (the caller puts the full clock's back: peripheryClockInit, or the
    // resus's saved one).
    template<auto ClockSpeed,
             auto CrystalSpeed>
    [[nodiscard]] Clocks::InitResult switchToSources() {
        using Clocks::InitResult;
        using Clk    = Kvasir::Peripheral::CLOCKS::Registers<>;
        using XOSC   = Kvasir::Peripheral::XOSC::Registers<>;
        using RST    = Kvasir::Peripheral::RESETS::Registers<0>;
        using PLL    = Kvasir::Peripheral::PLL::Registers<0>;
        using USBPLL = Kvasir::Peripheral::PLL::Registers<1>;
        using Detail::selectedIs;
        using Detail::waited;
        using Kvasir::Register::fieldEquals;
        using Kvasir::Register::value;

        if(!apply(read(XOSC::STATUS::stable))) { return InitResult::xoscNotStable; }
        if(!Detail::pllUp<PLL, RST::RESET::pll_sys, RST::RESET_DONE::pll_sys>()) {
            return InitResult::pllSysNotLocked;
        }
        if(!Detail::pllUp<USBPLL, RST::RESET::pll_usb, RST::RESET_DONE::pll_usb>()) {
            return InitResult::pllUsbNotLocked;
        }
        // CLK_x_SELECTED is one-hot over CTRL.SRC (RP2040 Tables 223/226, RP2350 Tables 590/593)
        if(!fieldEquals(selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected, 2>)) {
            apply(write(Clk::CLK_REF_CTRL::SRCValC::xosc_clksrc));
            if(!waited<Kvasir::Chip::ClkSelectedBound>(
                 selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected, 2>))
            {
                return InitResult::clockSwitchNotTaken;
            }
        }
        apply(write(Clk::CLK_REF_DIV::_int, value<std::uint32_t{1}>()));
        if(!Detail::sysOnPllSys()) {
            // the aux mux changes only while the glitchless one is on clk_ref
            if(!fieldEquals(selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected, 0>)) {
                apply(write(Clk::CLK_SYS_CTRL::SRCValC::clk_ref));
                if(!waited<Kvasir::Chip::ClkSelectedBound>(
                     selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected, 0>))
                {
                    return InitResult::clockSwitchNotTaken;
                }
            }
            apply(write(Clk::CLK_SYS_CTRL::AUXSRCValC::clksrc_pll_sys));
            apply(write(Clk::CLK_SYS_CTRL::SRCValC::clksrc_clk_sys_aux));
            if(!waited<Kvasir::Chip::ClkSelectedBound>(
                 selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected, 1>))
            {
                return InitResult::clockSwitchNotTaken;
            }
        }
        // clk_peri: a failed init stopped it before the crystal; on clk_sys it follows the switch without a glitch
        if(!apply(read(Clk::CLK_PERI_CTRL::enable))) {
            apply(write(Clk::CLK_PERI_CTRL::AUXSRCValC::clk_sys));
            apply(set(Clk::CLK_PERI_CTRL::enable));
        }
        using Usb = Clk::CLK_USB_CTRL;
        using Adc = Clk::CLK_ADC_CTRL;
        if(!Detail::runsFrom<Usb, Usb::AUXSRCVal::clksrc_pll_usb>()
           || !Detail::runsFrom<Adc, Adc::AUXSRCVal::clksrc_pll_usb>())
        {
            if(!Detail::usbAdcTo(Usb::AUXSRCValC::clksrc_pll_usb, Adc::AUXSRCValC::clksrc_pll_usb))
            {
                return InitResult::clockSwitchNotTaken;
            }
        }
        return InitResult::ok;
    }
}}   // namespace Kvasir::DefaultClockSettings

namespace Kvasir { namespace Clocks {
    /// How far DefaultClockSettings::coreClockInit() got, read back from the registers it leaves: it runs before
    /// initMemory() and keeps no variable (its crystal check's .noInit record says why the crystal did or did not count
    /// as started, not how far the init got). Its last step alone turns clk_usb and clk_adc on from PLL_USB (its first
    /// turned them off), so both running from PLL_USB = every wait held. Otherwise the first fact of the finished tree
    /// that does not hold, in the order coreClockInit establishes them, names where it stopped (InitResult's comments
    /// say the state each leaves); `degraded` for the tree a Clocks::DegradedBoot runs a boot on. A block's registers
    /// are read only after RESETS says it is out of reset. Read right after a clock init (peripheryClockInit at boot,
    /// the resus after a repair): it describes the last one, and an application that turns clk_usb or clk_adc off or
    /// onto another source later reads "not ok".
    [[nodiscard]] inline bool initFinished() {
        using Clk = Kvasir::Peripheral::CLOCKS::Registers<>;
        using Usb = Clk::CLK_USB_CTRL;
        using Adc = Clk::CLK_ADC_CTRL;
        return DefaultClockSettings::Detail::runsFrom<Usb, Usb::AUXSRCVal::clksrc_pll_usb>()
            && DefaultClockSettings::Detail::runsFrom<Adc, Adc::AUXSRCVal::clksrc_pll_usb>();
    }

    /// Which of DefaultClockSettings::degradedClockInit()'s trees this boot runs on (Clocks::DegradedBoot), from the
    /// registers: clk_usb from the ring oscillator or the crystal, which nothing else in Kvasir sets (one load), and
    /// for the crystal whether clk_sys runs from PLL_SYS. DegradedTree::none for every other tree.
    [[nodiscard]] inline DegradedTree degradedTree() {
        using Usb    = Kvasir::Peripheral::CLOCKS::Registers<>::CLK_USB_CTRL;
        auto const c = apply(read(Usb::enable), read(Usb::auxsrc));
        if(!static_cast<bool>(get<0>(c))) { return DegradedTree::none; }
        if(get<1>(c) == Usb::AUXSRCVal::rosc_clksrc_ph) { return DegradedTree::ringOscillator; }
        if(get<1>(c) != Usb::AUXSRCVal::xosc_clksrc) { return DegradedTree::none; }
        return DefaultClockSettings::Detail::sysOnPllSys() ? DegradedTree::noPllUsb
                                                           : DegradedTree::crystal;
    }

    /// This boot runs on one of DefaultClockSettings::degradedClockInit()'s trees (Clocks::DegradedBoot).
    [[nodiscard]] inline bool degraded() { return degradedTree() != DegradedTree::none; }

    /// clk_sys runs from PLL_SYS (its glitchless mux on the aux input, the aux mux on PLL_SYS): what a test that
    /// breaks PLL_SYS on purpose asks first - never break the clock clk_sys runs from.
    [[nodiscard]] inline bool sysOnPllSys() { return DefaultClockSettings::Detail::sysOnPllSys(); }

    namespace Detail {
        // initResult()'s answer when the init did not finish: cold and out of line, so the boot that works pays two
        // register reads
        [[nodiscard,
          gnu::noinline,
          gnu::cold]] inline InitResult
        whereInitStopped() {
            using Clk = Kvasir::Peripheral::CLOCKS::Registers<>;
            using RST = Kvasir::Peripheral::RESETS::Registers<0>;
            if(degraded()) { return InitResult::degraded; }
#ifdef KVASIR_CHIP_RP2350
            // RP2350 datasheet 6.3.2 md l.25339, VREG bit 15 (md l.25806); never set unless a VSEL write is in flight
            if(apply(read(Kvasir::Peripheral::POWMAN::Registers<>::VREG::update_in_progress))) {
                return InitResult::voltageNotSet;
            }
#endif
            // CLK_x_SELECTED is one-hot over CTRL.SRC (RP2040 datasheet Tables 223/226, RP2350 Tables 590/593)
            if(!apply(read(Kvasir::Peripheral::XOSC::Registers<>::STATUS::stable))) {
                // The crystal step comes after the switches to the ROSC: an init that stopped before it (a power-on
                // boot, where the crystal was never enabled) left them undone
                bool const parked
                  = Register::fieldEquals(DefaultClockSettings::Detail::
                                            selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected, 0>)
                 && Register::fieldEquals(DefaultClockSettings::Detail::
                                            selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected, 0>);
#ifdef KVASIR_CHIP_RP2350
                // and the RP2350's clk_peri is stopped before the crystal is enabled: a stop that did not show
                // (CTRL.ENABLE clear, ENABLED still set: Table 594) ended the init there, not the crystal
                if(parked) {
                    auto const peri
                      = apply(read(Clk::CLK_PERI_CTRL::enable), read(Clk::CLK_PERI_CTRL::enabled));
                    if(!static_cast<bool>(get<0>(peri)) && static_cast<bool>(get<1>(peri))) {
                        return InitResult::clockSwitchNotTaken;
                    }
                }
#endif
                return parked ? InitResult::xoscNotStable : InitResult::clockSwitchNotTaken;
            }
            if(!Register::fieldEquals(
                 DefaultClockSettings::Detail::selectedIs<Clk::CLK_REF_SELECTED::clk_ref_selected,
                                                          2>))
            {
                return InitResult::clockSwitchNotTaken;
            }
#ifdef KVASIR_CHIP_RP2350
            if(apply(read(RST::RESET::timer0)) || !apply(read(RST::RESET_DONE::timer0))) {
                return InitResult::clockSwitchNotTaken;
            }
#else
            if(apply(read(RST::RESET::timer)) || !apply(read(RST::RESET_DONE::timer))) {
                return InitResult::clockSwitchNotTaken;
            }
#endif
            if(apply(read(RST::RESET::pll_sys)) || !apply(read(RST::RESET_DONE::pll_sys))
               || !apply(read(PllSys::CS::lock)))
            {
                return InitResult::pllSysNotLocked;
            }
            if(!Register::fieldEquals(
                 DefaultClockSettings::Detail::selectedIs<Clk::CLK_SYS_SELECTED::clk_sys_selected,
                                                          1>))
            {
                return InitResult::clockSwitchNotTaken;
            }
            if(apply(read(RST::RESET::pll_usb)) || !apply(read(RST::RESET_DONE::pll_usb))
               || !apply(read(PllUsb::CS::lock)))
            {
                return InitResult::pllUsbNotLocked;
            }
            // every fact holds but the last step's: a core reset kept the previous tree running and the switch to the
            // ring oscillator (or clk_peri's stop) did not finish
            return InitResult::clockSwitchNotTaken;
        }
    }   // namespace Detail

    [[nodiscard]] inline InitResult initResult() {
        return initFinished() ? InitResult::ok : Detail::whereInitStopped();
    }

    namespace Detail {
        // onVerifiedFullClock() on clk_sys in kHz from @p countClkSysKhz(), asked only where the registers left a
        // question (XipTiming.hpp xipTimingTrustedBy)
        template<typename... Dep,
                 typename CountKhz>
        [[nodiscard]] inline bool onVerifiedFullClockBy(CountKhz const& countClkSysKhz) {
            if(!Clocks::initFinished() || !Clocks::sysOnPllSys() || fastTimingKhz == 0) {
                return false;
            }
            if constexpr(verifiesClkSys<Dep...>()) {
                return withinTolerance(countClkSysKhz(), fastTimingKhz);
            } else {
                return true;
            }
        }
    }   // namespace Detail

    /// clk_sys runs from PLL_SYS at the full clock the boot (or a degraded boot's switch-up) verified, counted against
    /// the crystal again now (XipTiming.hpp), and clk_usb and clk_adc from PLL_USB: the tree the image is built for -
    /// measured, not only selected. On the RP2350 the flash runs on the full clock's timing then. What a write the next
    /// boot depends on (an A/B trial's buy) waits for. One FC0 count (~0.25 ms, interrupts masked for it); without
    /// Clocks::XoscStartupConfig's verifyClkSys none - the registers' word for it.
    template<typename... Dep>
    [[nodiscard]] inline bool onVerifiedFullClock() {
        return Detail::onVerifiedFullClockBy<Dep...>([] { return clkSysKhz(); });
    }

    /// onVerifiedFullClock() on a count of clk_sys the caller made instead of one made now, as xipTimingTrustedAt() is
    /// to xipTimingTrusted(): @p countedKhz in kHz against the crystal, clk_ref on it undivided (what clkSysKhz()
    /// counts; 0 for none). For a report; as old as that count, so a buy asks onVerifiedFullClock().
    template<typename... Dep>
    [[nodiscard]] inline bool onVerifiedFullClockAt(std::uint32_t countedKhz) {
        return Detail::onVerifiedFullClockBy<Dep...>([countedKhz] { return countedKhz; });
    }

    /// The last clock init's crystal check (DefaultClockSettings::coreClockInit: the boot's, until a resus repair runs
    /// the init again - Clocks::DegradedBoot::report() keeps the boot's), or none when no init recorded one - always
    /// none where Clocks::XoscStartupConfig records nothing.
    template<typename... Dep>
    [[nodiscard]] inline std::optional<CrystalCheck> lastInitCrystalCheck() {
        if constexpr(Detail::recordsCrystalCheck<Dep...>()) {
            // A plain read: this run's own clock init wrote the record (through crystalCheckTarget's pointer), and
            // the memory initialisation between the two leaves .noInit alone - no other run's content is read here.
            CrystalCheck const c = Detail::crystalCheckOfInit;
            if(c.magic != Detail::crystalCheckMagic) { return std::nullopt; }
            return c;
        } else {
            return std::nullopt;
        }
    }

    /// The last run-time try's crystal check (crystalStarted, startSources: a degraded boot's switch-up, a resus
    /// repair's retry), or none before the first - always none where Clocks::XoscStartupConfig records nothing.
    template<typename... Dep>
    [[nodiscard]] inline std::optional<CrystalCheck> lastTryCrystalCheck() {
        if constexpr(Detail::recordsCrystalCheck<Dep...>()) {
            CrystalCheck const c = Detail::crystalCheckOfTry;
            if(c.magic != Detail::crystalCheckMagic) { return std::nullopt; }
            return c;
        } else {
            return std::nullopt;
        }
    }
}}   // namespace Kvasir::Clocks

namespace Kvasir { namespace DefaultClockSettings {
    namespace Detail {
        // The clocks did not come up at boot: the panic (Cause::clockInit, detail = the InitResult), whose default
        // reaction records it, lets the printer take the log and reboots through the chip's Port::Reboot - the next
        // boot's report names it, and a crystal that was only slow gets a fresh start (every RP image's
        // Clocks::DegradedBoot ends the loop after its limit). Cold, out of line: the boot that works pays a branch.
        //
        // An init that stopped before the TIMER's tick (the voltage, the switches, the crystal, clk_ref's switch) left
        // the TIMER held in reset, and the panic's log line and its reboot's printer waits read TIMERAWL: what a read
        // of a block that RESETS holds returns, the datasheets do not say (RP2040 2.14 md l.9471, RP2350 7.5 md
        // l.27797; the RP2350 read it as standing still). The TIMER is released first, its tick from clk_ref: on the
        // ROSC it counts off by the ROSC's error, but it counts. After the attribution, which reads the TIMER's reset
        // bit.
        template<auto CrystalSpeed>
        [[noreturn,
          gnu::noinline,
          gnu::cold]] void
        clockInitFailed() {
            auto const r = Clocks::initResult();
            using RST    = Kvasir::Peripheral::RESETS::Registers<0>;
#ifdef KVASIR_CHIP_RP2350
            bool const timerHeld = apply(read(RST::RESET::timer0));
#else
            bool const timerHeld = apply(read(RST::RESET::timer));
#endif
            if(timerHeld) { static_cast<void>(startTimerTick<CrystalSpeed>()); }
            KVASIR_DETAIL_FATAL_AT(Kvasir::Panic::Cause::clockInit,
                                   KVASIR_DETAIL_CALLER_PC(),
                                   static_cast<std::uint32_t>(r),
                                   "clock init did not finish: {} ({})",
                                   Clocks::name(r),
                                   static_cast<std::uint32_t>(r));
        }
    }   // namespace Detail

    // After initMemory(): the RAM functions exist now, and interrupts are not enabled yet.
    // First coreClockInit's outcome (Clocks::initResult()): a log line and a panic record survive from here on, and
    // the flash timing below is for the full clock. Then the flash's read mode and final timing (see flashInit() and
    // XipReadMode). A project that passes its own MaxFlashFreq must pass it here and to coreClockInit(). A boot a
    // Clocks::DegradedBoot runs on a degraded tree (its postMemoryInit came first) sets the read mode up too (quad
    // enable, continuous EBh: at boot, while no other core runs) but keeps the boot's divider while clk_sys does not
    // run from PLL_SYS (detail::degradedFlashTiming): the switch-up then writes CLKDIV alone (flashAfterSwitchUp), no
    // XIP-off command and no idle QMI needed at run time.
    template<auto ClockSpeed,
             auto CrystalSpeed,
             auto MaxFlashFreq = 100'000'000>
    void peripheryClockInit() {
        bool const finished = Clocks::initFinished();
        if(!finished && !Clocks::degraded()) [[unlikely]] {
            Detail::clockInitFailed<CrystalSpeed>();
        }
        // the counts' reference from here on (XipTiming.hpp)
        Clocks::Detail::crystalKhz = static_cast<std::uint32_t>(CrystalSpeed / 1000);
        // Whether clk_sys, counted against the crystal, runs at the full clock - whatever the registers say of the
        // tree (XipTiming.hpp). The RP2350's full-clock flash timing reads right at that clock only: taken only then,
        // otherwise the degraded boot's, which reads at every clock up to the full one (degradedFlashTiming) - a slow
        // XIP, never a shifted one; Clocks::DegradedBoot tries the full one again from the main loop
        // (flashAfterSwitchUp). On both chips the count is what Clocks::onVerifiedFullClock() starts from. Without
        // Clocks::XoscStartupConfig's verifyClkSys no count: the registers' word for it.
        constexpr auto fullKhz = static_cast<std::uint32_t>(ClockSpeed / 1000);
        bool           atSpeed = finished || Detail::sysOnPllSys();
        if constexpr(Clocks::Detail::verifiesClkSys<
                       std::integral_constant<decltype(CrystalSpeed), CrystalSpeed>>())
        {
            atSpeed = atSpeed && Clocks::clkSysAt(fullKhz);
        }
#ifdef KVASIR_CHIP_RP2350
        Kvasir::Detail::enableQuadIo();
        std::uint32_t const timing = atSpeed
                                     ? Detail::flashTiming<ClockSpeed, MaxFlashFreq>()
                                     : Detail::degradedFlashTiming<ClockSpeed, MaxFlashFreq>();
        auto const          irqs   = Kvasir::Core::IrqState::saveAndMask();
        Kvasir::Flash::XipReadMode::apply(timing);
        irqs.restore();
#endif
        Clocks::Detail::fastTimingKhz = atSpeed ? fullKhz : 0U;
    }

    // After a degraded boot's switch-up (Clocks::DegradedBoot: clk_sys at ClockSpeed again), the flash's divider for
    // the full clock. A degraded boot's timing differs from the final one in CLKDIV alone
    // (detail::degradedFlashTiming), the one M0_TIMING field that "can be changed on-the-fly, even when the QMI is
    // currently accessing memory in this address window. All other parameters must only be changed when the QMI is
    // idle." (RP2350 datasheet, M0_TIMING md l.66441): a register write at run time, no XIP-off command (a BBh flash's
    // quad enable reads the JEDEC id in direct mode), no read-mode change and no wait for an idle QMI, whatever another
    // core fetches from flash meanwhile - those ran at boot, single-core (peripheryClockInit). Only once clk_sys,
    // counted against the crystal, runs at ClockSpeed (XipTiming.hpp): the full clock's divider makes the timing one
    // that reads at that clock alone. False, the degraded timing kept, where it does not - Clocks::DegradedBoot tries
    // again. The RP2040's flash runs on boot2's SSI divider, which no clock switch changes: nothing to write there, the
    // count alone (Clocks::onVerifiedFullClock()). Idempotent. Without Clocks::XoscStartupConfig's verifyClkSys no
    // count: always true.
    template<auto ClockSpeed,
             auto MaxFlashFreq = 100'000'000>
    [[nodiscard]] bool flashAfterSwitchUp() {
        constexpr auto fullKhz = static_cast<std::uint32_t>(ClockSpeed / 1000);
        if constexpr(Clocks::Detail::verifiesClkSys<
                       std::integral_constant<decltype(ClockSpeed), ClockSpeed>>())
        {
            if(!Clocks::clkSysAt(fullKhz)) { return false; }
        }
#ifdef KVASIR_CHIP_RP2350
        using Timing = Kvasir::Peripheral::QMI::Registers<0>::M0_TIMING;
        using Kvasir::Register::value;
        apply(write(Timing::clkdiv, value<Detail::flashClkdiv<ClockSpeed, MaxFlashFreq>()>()));
#endif
        Clocks::Detail::fastTimingKhz = fullKhz;
        return true;
    }

    // An application's whole ClockSettings in one line:
    //     using ClockSettings = Kvasir::DefaultClockSettings::Settings<ClockSpeed, CrystalSpeed>;
    // Provides (the clock check), coreClockInit() and peripheryClockInit() with the same three arguments, so the
    // numbers are spelled once - and what Clocks::DegradedBoot (every RP image, DegradedBoot.hpp) and Clocks::Resus
    // need of the tree: how a boot's init is judged (initFinished), the degraded tree (degradedClockInit), and the
    // run-time switch-up (crystalStarted, startSources, switchToSources, flashAfterSwitchUp). A ClockSettings with a
    // coreClockInit of its own derives from Settings when its tree is this one, or names these for its own.
    template<auto ClockSpeed, auto CrystalSpeed, auto MaxFlashFreq = 100'000'000>
    struct Settings {
        using Provides = DefaultClockSettings::Provides<ClockSpeed, CrystalSpeed>;

        static void coreClockInit() {
            DefaultClockSettings::coreClockInit<ClockSpeed, CrystalSpeed, MaxFlashFreq>();
        }

        static void peripheryClockInit() {
            DefaultClockSettings::peripheryClockInit<ClockSpeed, CrystalSpeed, MaxFlashFreq>();
        }

        [[nodiscard]] static bool initFinished() { return Clocks::initFinished(); }

        [[nodiscard]] static Clocks::DegradedTree degradedClockInit() {
            return DefaultClockSettings::degradedClockInit<CrystalSpeed>();
        }

        [[nodiscard]] static bool crystalStarted() {
            return DefaultClockSettings::crystalStarted<CrystalSpeed>();
        }

        [[nodiscard]] static Clocks::InitResult startSources() {
            return DefaultClockSettings::startSources<ClockSpeed, CrystalSpeed>();
        }

        [[nodiscard]] static Clocks::InitResult switchToSources() {
            return DefaultClockSettings::switchToSources<ClockSpeed, CrystalSpeed>();
        }

        [[nodiscard]] static bool flashAfterSwitchUp() {
            return DefaultClockSettings::flashAfterSwitchUp<ClockSpeed, MaxFlashFreq>();
        }
    };

    /// What Clocks::DegradedBoot and Clocks::Resus need of a ClockSettings (Settings above has it all).
    template<typename CS>
    concept DegradableClockSettings = requires {
        typename CS::Provides;
        { CS::initFinished() } -> std::same_as<bool>;
        { CS::degradedClockInit() } -> std::same_as<Clocks::DegradedTree>;
        { CS::crystalStarted() } -> std::same_as<bool>;
        { CS::startSources() } -> std::same_as<Clocks::InitResult>;
        { CS::switchToSources() } -> std::same_as<Clocks::InitResult>;
        { CS::flashAfterSwitchUp() } -> std::same_as<bool>;
    };
}}   // namespace Kvasir::DefaultClockSettings

namespace Kvasir { namespace Clocks { namespace Detail {
    // Clocks::DegradedBoot's verdict on this boot, for the boot report (Port::StartNotes below): what the boot's own
    // clock init stopped at (ok: this boot is not degraded), the tree it runs on, and in how many boots in a row before
    // it the init had failed. Set after initMemory(), by DegradedBoot's postMemoryInit.
    inline InitResult    degradedBy{InitResult::ok};
    inline DegradedTree  degradedOn{DegradedTree::none};
    inline std::uint32_t failedBootsBefore{0};
}}}   // namespace Kvasir::Clocks::Detail

namespace Kvasir { namespace Clocks { namespace Detail {
    // What running on a degraded tree costs until the switch-up (degradedClockInit's list), for the boot report
    [[nodiscard]] constexpr std::string_view costOf(DegradedTree t) {
        switch(t) {
        case DegradedTree::noPllUsb:
            return "no USB, the ADC at the crystal's rate, the rest at full speed";
        case DegradedTree::crystal:
            return "no USB; the ADC, SysTick and the dividers computed for the full clock off "
                   "by ClockSpeed / the crystal; the TIMER and the watchdog exact";
        case DegradedTree::ringOscillator:
            return "no USB; the ADC, SysTick and the dividers computed for the full clock off; "
                   "the TIMER and the watchdog slow, never fast";
        case DegradedTree::none: return "";
        }
        return "";
    }
}}}   // namespace Kvasir::Clocks::Detail

/// The chip's lines in the boot report (kvasir/Port/Hooks.hpp, Boot::logBoot): the flash operation the previous run
/// was reset in (FlashOps.hpp, Flash::opInFlightAtBoot()) and whether the flash was still busy after it
/// (FlashBusyBoot.hpp, Flash::BusyBoot::atBoot()); why this boot runs degraded, on which tree, what that costs,
/// and what the crystal check found; for a boot on the full tree whose clk_sys did not count at the full clock, that
/// the flash runs on the slow timing; nothing for a boot whose clocks came up after a run that ended no flash
/// operation half-way.
template<typename... Ts>
struct Kvasir::Port::StartNotes<Kvasir::Tag::User, Ts...> {
    void operator()() const {
        if(auto const op = Kvasir::Flash::opInFlightAtBoot()) {
            UC_LOG_W(
              "boot: the previous run was reset in a flash {} of {} B at flash offset {:#010x}, "
              "which it began "
              "{} us into its boot",
              Kvasir::Flash::name(op->kind),
              op->bytes,
              op->offset,
              op->startUs);
        }
        // after that reset the watchdog boot vector waited for the flash, then reset once more (FlashBusyBoot.hpp):
        // two reads are the least it makes (ready twice in a row), more mean the flash was still busy
        if(auto const busy = Kvasir::Flash::BusyBoot::atBoot()) {
            if(busy->ready) {
                UC_LOG_W(
                  "boot: after that reset the watchdog boot vector read the flash's status {} "
                  "times until it "
                  "was ready (2: at once; status {:#04x}), then reset the chip once more",
                  busy->polls,
                  busy->status);
            } else {
                UC_LOG_W(
                  "boot: after that reset the flash never read ready in {} status reads (status "
                  "{:#04x}); the "
                  "watchdog boot vector reset the chip once more",
                  busy->polls,
                  busy->status);
            }
            if(!busy->powmanOnLposc) {
                UC_LOG_W(
                  "boot: POWMAN was not on the LPOSC at that reset (SYSCFG.AUXCTRL bit 0): its "
                  "registers may have taken the glitch of the CLOCKS reset");
            }
        }
        auto const tree = Kvasir::Clocks::Detail::degradedOn;
        if(tree == Kvasir::Clocks::DegradedTree::none) {
            // the full tree, but clk_sys did not count at the full clock in peripheryClockInit (XipTiming.hpp)
            if(Kvasir::Clocks::Detail::verifiesClkSys<Ts...>()
               && Kvasir::Clocks::fastTimingKhz() == 0)
            {
                UC_LOG_W(
                  "boot: clk_sys counts {} kHz against the crystal, not the full clock: the flash "
                  "runs on the "
                  "slow timing; tried again from the main loop",
                  Kvasir::Clocks::clkSysKhz());
            }
            return;
        }
        UC_LOG_W(
          "boot: clocks degraded: the clock init failed in {} boots in a row ({}), "
          "this one runs on {} - {}; the crystal and the PLLs are retried from the main loop",
          Kvasir::Clocks::Detail::failedBootsBefore + 1,
          Kvasir::Clocks::name(Kvasir::Clocks::Detail::degradedBy),
          Kvasir::Clocks::name(tree),
          Kvasir::Clocks::Detail::costOf(tree));
        // why the crystal did not count as started, in this boot's check (Clocks::CrystalCheck), where it is recorded
        if(auto const c = Kvasir::Clocks::lastInitCrystalCheck<Ts...>()) {
            UC_LOG_W(
              "boot: crystal check: {}; STABLE after {} of {} reads; {} counts ({} zero), best run "
              "{} of {}, "
              "worst step {} on {} (tolerance: >> {}); ROSC randomisation {} at the start",
              Kvasir::Clocks::name(c->outcome),
              c->stablePolls,
              c->stableBound,
              c->counts,
              c->zeroCounts,
              c->bestRun,
              c->agree,
              c->worstStep,
              c->worstStepFrom,
              c->toleranceShift,
              c->randomisedFound ? std::string_view{"on"} : std::string_view{"off"});
        }
    }
};
