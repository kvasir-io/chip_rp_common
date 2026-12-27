#pragma once
// Link kvasir::devices (not only kvasir::bus): the Phy contract is kvasir/Swd/Phy.hpp, the clock a Units::Hertz
// (Quantities.hpp, mp-units).
// A Serial Wire Debug host on two PIO state machines and two DMA channels: the Phy of kvasir_devices' Kvasir::Swd
// (Dap.hpp, MemAp.hpp, CortexM.hpp run on it), at the wire's rate - no CPU and no interrupt inside a burst.
//
// pio/SwdProgram.hpp has the two programs (the driver: SWCLK and SWDIO out; the sampler: SWDIO in), pio/SwdPhyCore.hpp
// what goes into and comes out of them and the search for the sample point. Here is the chip:
//   - A burst: its records go by DMA into the driver's TX FIFO, its samples by DMA out of the sampler's RX FIFO. The
//     call returns when both machines rest - the driver stalled at its `pull` with the FIFO empty, the sampler's words
//     all taken - or after a time no burst of that size takes: PhyFault::timeout, both channels aborted and both
//     machines started again.
//   - A sampler that stalled on its full FIFO took its samples late (FDEBUG.RXSTALL, "State machine has stalled on full
//     RX FIFO during a blocking PUSH, or an IN with autopush", RP2350 datasheet PIO FDEBUG, md l.49763):
//     PhyFault::samplesLost, never wrong data.
//   - The clock: SWCLK = clk_sys / (the program's cycles a bit x a divider). The divider is the integer part of both
//     machines' SMx_CLKDIV ("Frequency = clock freq / (CLKDIV_INT + CLKDIV_FRAC / 256)", RP2350 datasheet Table 1051),
//     written while they rest; both dividers are then restarted in one write, which keeps the two machines' cycles in
//     step ("if multiple clock dividers with the same divisor are restarted simultaneously ... the execution clocks of
//     those state machines will run in precise lockstep", "useful to resynchronise clock dividers after the divisors
//     (SMx_CLKDIV) have been changed on-the-fly": PIO CTRL.CLKDIV_RESTART, md l.49689). limit() sets it for a ceiling,
//     slower() doubles it; the sample point is looked for again after either.
//   - The pins while nobody talks to a target: release() switches both pads' outputs off ("OD: Output disable. Has
//     priority over output enable from peripherals", PADS_BANK0 GPIOn, md l.41263); the next burst switches them on.
//     They are released from the Startup's end on (inside it, between the machines' own entries and this driver's,
//     both are driven for a moment and SWCLK goes low once), and after a burst that did not finish.
//     SWCLK has no pull of this chip's: let go, it is where the target's pull puts it. A target that pulls it down
//     (an RP2350 pulls it up, datasheet Table 1677) sees a clock edge when the pins are let go and one when they are
//     taken again - so what follows a release is a line sequence (an attach begins with one), not a transfer.
//
// The two machines are on one PIO block and use its IRQ flag 4 (swdSyncIrq) between them: no other program on that
// block may use that flag. The sampler's program is loaded at programOffset, the driver's right behind it - and in
// DataPhase::afterOk (kvasir/Swd/Phy.hpp: no data phase behind a WAIT or FAULT, for a port with CTRL/STAT.ORUNDETECT
// clear) the second driver's words over it while both machines rest: 5 + 26 of the block's 32 slots from
// programOffset. The driver's EXECCTRL.JMP_PIN is SWDIO for it.
//
// SwdConfig: clockSpeed (clk_sys in Hz), pioInstance, driverSm, samplerSm, the pin types Swclk and Swdio; and where the
// default is not wanted: programOffset (0), lowCycles (2) and highCycles (1) of SWCLK in machine cycles, maxDivider
// (512), swdioPullUp (true: a line nobody drives reads high, so a missing target shows as no answer and not as noise),
// driveStrength (8 mA), slewFast (true). In the Startup list: PioSwd<...>::Entries.
#include "chip/rp_common/DMA.hpp"
#include "chip/rp_common/Io.hpp"
#include "chip/rp_common/PIO.hpp"
#include "chip/rp_common/PioStateMachine.hpp"
#include "chip/rp_common/pio/SwdPhyCore.hpp"
#include "chip/rp_common/pio/SwdProgram.hpp"
#include "kvasir/Devices/Quantities.hpp"
#include "kvasir/Hal/DmaHandoff.hpp"
#include "kvasir/Swd/Phy.hpp"
#include "kvasir/Util/Config.hpp"
#include "peripherals/PIO.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>
#include <type_traits>
#include <utility>

namespace Kvasir { namespace Swd {

    namespace Detail {
        /// A list of `Pin`, or of nothing.
        template<bool On, typename Pin>
        struct PinIf {
            using type = brigand::list<>;
        };

        template<typename Pin>
        struct PinIf<true, Pin> {
            using type = brigand::list<Pin>;
        };

        /// SWCLK of a system clock of `systemClock` hertz (a config's clockSpeed), `cyclesPerBit` machine cycles a
        /// bit and a clock divider: in whole hertz, rounded up.
        constexpr Units::Hertz swdClock(std::uint32_t systemClock,
                                        unsigned      cyclesPerBit,
                                        std::uint32_t divider) {
            std::uint64_t const cycles = std::uint64_t{cyclesPerBit} * divider;
            return Units::hertz(static_cast<std::uint32_t>((systemClock + cycles - 1U) / cycles));
        }

        /// PioSwd's machines, DMA channels and Startup entries: what moves a burst (SwdLink, SwdPhyCore.hpp). No
        /// object holds anything: the state is the chip's.
        template<typename SwdConfig, typename Clock, typename Dma, typename DmaChannels>
        struct PioSwdLink {
            static constexpr unsigned lowCycles    = KVASIR_CONFIG_OR(SwdConfig, lowCycles, 2);
            static constexpr unsigned highCycles   = KVASIR_CONFIG_OR(SwdConfig, highCycles, 1);
            static constexpr unsigned cyclesPerBit = lowCycles + highCycles;
            static constexpr auto maxDividerAsked  = KVASIR_CONFIG_OR(SwdConfig, maxDivider, 512);
            static_assert(maxDividerAsked >= 1 && maxDividerAsked <= 65535,
                          "PioSwd: maxDivider is the integer part of SMx_CLKDIV, 1..65535");
            static constexpr std::uint16_t maxDivider = static_cast<std::uint16_t>(maxDividerAsked);

            using Driver  = SwdDriverProgram<lowCycles, highCycles>;
            using Sampler = SwdSamplerProgram<cyclesPerBit>;
            /// The driver of a data phase after an OK only (SwdProgram.hpp), where this clock shape has it.
            using AfterOkDriver = std::conditional_t<
              swdAfterOkReaches<Driver, Sampler, SwdAfterOkShape<lowCycles, highCycles>>,
              SwdAfterOkDriverProgram<lowCycles, highCycles>,
              void>;

            static constexpr unsigned samplerOffset = KVASIR_CONFIG_OR(SwdConfig, programOffset, 0);
            static constexpr unsigned driverOffset
              = samplerOffset + static_cast<unsigned>(Sampler::instructions.size());

            static constexpr std::size_t driverWords = [] {
                if constexpr(std::is_void_v<AfterOkDriver>) {
                    return Driver::instructions.size();
                } else {
                    return std::max(Driver::instructions.size(),
                                    AfterOkDriver::instructions.size());
                }
            }();
            static_assert(
              driverOffset + driverWords <= 32,
              "PioSwd: the sampler and the longer of the two drivers do not fit the block's 32 "
              "instruction slots at this programOffset");

            struct DriverConfig {
                static constexpr auto   clockSpeed    = SwdConfig::clockSpeed;
                static constexpr auto   pioInstance   = SwdConfig::pioInstance;
                static constexpr auto   smInstance    = SwdConfig::driverSm;
                static constexpr auto   programOffset = driverOffset;
                static constexpr double clockDiv      = 1.0;
                static constexpr auto   sidesetPins   = brigand::list<typename SwdConfig::Swclk>{};
                static constexpr auto   outPins       = brigand::list<typename SwdConfig::Swdio>{};
                static constexpr auto   setPins       = brigand::list<typename SwdConfig::Swdio>{};
                // the ACK's first bit, for the driver of a data phase after an OK only
                static constexpr auto jmpPin = brigand::list<typename SwdConfig::Swdio>{};
                // SWCLK rests high between records (SwdProgram.hpp)
                static constexpr auto pinsInitialHigh = brigand::list<typename SwdConfig::Swclk>{};
                static constexpr auto pullUpPins =
                  typename PinIf<KVASIR_CONFIG_OR(SwdConfig, swdioPullUp, true),
                                 typename SwdConfig::Swdio>::type{};
                static constexpr bool startEnabled = false;   // both are started together (start())
                static constexpr auto driveStrength
                  = KVASIR_CONFIG_OR(SwdConfig, driveStrength, Kvasir::Io::DriveStrength::mA8);
                static constexpr bool slewFast = KVASIR_CONFIG_OR(SwdConfig, slewFast, true);
            };

            struct SamplerConfig {
                static constexpr auto   clockSpeed    = SwdConfig::clockSpeed;
                static constexpr auto   pioInstance   = SwdConfig::pioInstance;
                static constexpr auto   smInstance    = SwdConfig::samplerSm;
                static constexpr auto   programOffset = samplerOffset;
                static constexpr double clockDiv      = 1.0;
                static constexpr auto   inPins        = brigand::list<typename SwdConfig::Swdio>{};
                // the pad is the driver's; the sample is taken where the training put it, not two cycles later
                static constexpr auto foreignPads     = brigand::list<typename SwdConfig::Swdio>{};
                static constexpr auto inputSyncBypass = brigand::list<typename SwdConfig::Swdio>{};
                static constexpr bool startEnabled    = false;
            };

            using DriverSm  = Kvasir::Pio::StateMachine<Driver, DriverConfig>;
            using SamplerSm = Kvasir::Pio::StateMachine<Sampler, SamplerConfig>;

            static constexpr auto txChannel = DmaChannels::txChannel;
            static constexpr auto rxChannel = DmaChannels::rxChannel;
            static constexpr auto priority  = DmaChannels::priority;

            // The slots the after-OK driver takes beyond the first driver's (its words are written over the first's at
            // run time, SwdPhyCore::loadProgram): provided here, as the driver's StateMachine provides its own, so that
            // another program placed there is a build error instead of a program overwritten while it runs.
            static constexpr unsigned long long afterOkId = [] {
                if constexpr(std::is_void_v<AfterOkDriver>) {
                    return 0ULL;
                } else {
                    return Kvasir::Pio::programId<AfterOkDriver>();
                }
            }();

            template<std::size_t... Is>
            static auto afterOkSlots(std::index_sequence<Is...>)
              -> brigand::list<Kvasir::Pio::InstructionResource<
                static_cast<unsigned>(SwdConfig::pioInstance),
                driverOffset + static_cast<unsigned>(Driver::instructions.size() + Is),
                afterOkId>...>;

            /// The Startup entry behind the two machines': the DMA channels, the after-OK driver's slots, and the start.
            struct Setup {
                using Claims   = Kvasir::DMA::Claims<Dma, txChannel, rxChannel>;
                using Provides = decltype(afterOkSlots(
                  std::make_index_sequence<driverWords - Driver::instructions.size()>{}));

                static void runtimeInit() { start(); }
            };

            /// What the Startup list names.
            struct Entries {
                using StartupEntries = brigand::
                  list<Kvasir::Pio::StartupOf<DriverSm>, Kvasir::Pio::StartupOf<SamplerSm>, Setup>;
            };

            // ---- SwdLink
            [[SWD_HOT]] static std::expected<void,
                                             PhyFault>
            run(std::span<std::uint32_t const> records,
                std::span<std::uint32_t>       samples) {
                prepare();
                Kvasir::Hal::handToHardware();
                startRx(samples);
                Dma::template start<txChannel, txConfig<true>>(DriverSm::txFifoAddress,
                                                               records.data(),
                                                               records.size());
                return finish(records.size(), !samples.empty());
            }

            [[SWD_HOT]] static std::expected<void,
                                             PhyFault>
            repeat(std::uint32_t            record,
                   std::size_t              count,
                   std::span<std::uint32_t> samples) {
                prepare();
                repeated_ = record;
                Kvasir::Hal::handToHardware();
                startRx(samples);
                Dma::template start<txChannel, txConfig<false>>(DriverSm::txFifoAddress,
                                                                &repeated_,
                                                                count);
                return finish(count, !samples.empty());
            }

            /// Both machines rest: the sampler waits on the word that is rewritten.
            [[SWD_HOT]] static void sampleDelay(unsigned delay) {
                InstrMem::writeWhole(samplerOffset, Sampler::sampleDelay(delay));
            }

            /// Both machines rest: the driver at its `pull`, a word both of its programs have alike.
            [[SWD_HOT]] static void driverWord(unsigned      index,
                                               std::uint16_t word) {
                InstrMem::writeWhole(driverOffset + index, word);
            }

            static bool slower() {
                if(pace_.divider() > maxDivider / 2U) { return false; }
                setDivider(static_cast<std::uint16_t>(pace_.divider() * 2U));
                return true;
            }

            // ---- the clock
            /// SWCLK at the fastest, and as it is now. In whole hertz, rounded up: a ceiling of exactly what clock()
            /// says keeps the clock (rounded down, 16 666 666 Hz would ask for the next slower one than the
            /// 16 666 666.7 Hz it stands for).
            static constexpr Units::Hertz fastestClock{
              swdClock(static_cast<std::uint32_t>(SwdConfig::clockSpeed), cyclesPerBit, 1)};

            [[nodiscard]] static Units::Hertz clock() {
                return swdClock(static_cast<std::uint32_t>(SwdConfig::clockSpeed),
                                cyclesPerBit,
                                pace_.divider());
            }

            /// The fastest clock not above `ceiling` (the slowest there is, if that is above it too). True: the clock
            /// is another now.
            static bool limit(Units::Hertz ceiling) {
                // the smallest divider with clk_sys / (cycles a bit x divider) <= ceiling
                std::uint64_t const perDivider = std::uint64_t{std::max<std::uint32_t>(
                                                   ceiling.numerical_value_in(Units::si::hertz),
                                                   1U)}
                                               * cyclesPerBit;
                std::uint64_t const wanted
                  = (static_cast<std::uint64_t>(SwdConfig::clockSpeed) + perDivider - 1U)
                  / perDivider;
                auto const divider
                  = static_cast<std::uint16_t>(std::clamp<std::uint64_t>(wanted, 1U, maxDivider));
                if(divider == pace_.divider()) { return false; }
                setDivider(divider);
                return true;
            }

            // ---- the pins
            /// Both pads' outputs off, until the next burst.
            static void release() {
                apply(set(ClockPad::od));
                apply(set(DataPad::od));
                released_ = true;
            }

            /// Whether the pins are let go: nothing was sent since release(), the Startup, or a burst that did not
            /// finish.
            [[nodiscard]] static bool released() { return released_; }

            /// Bursts that did not finish, and bursts the sampler stalled in.
            [[nodiscard]] static std::uint32_t timeouts() { return timeouts_; }

            [[nodiscard]] static std::uint32_t samplesLost() { return samplesLost_; }

            /// Bursts that did not finish and whose DMA channels did not come to rest when aborted either.
            [[nodiscard]] static std::uint32_t channelsStuck() { return channelsStuck_; }

        private:
            using PioRegs       = Kvasir::Peripheral::PIO::Registers<SwdConfig::pioInstance>;
            using InstrMem      = Kvasir::Register::Array<PioRegs::template INSTR_MEM, 32>;
            using DriverClkdiv  = typename PioRegs::template SM<SwdConfig::driverSm>::CLKDIV;
            using SamplerClkdiv = typename PioRegs::template SM<SwdConfig::samplerSm>::CLKDIV;
            using ClockPad
              = Kvasir::Io::Detail::Pad<Kvasir::Io::pinNumber(typename SwdConfig::Swclk{})>;
            using DataPad
              = Kvasir::Io::Detail::Pad<Kvasir::Io::pinNumber(typename SwdConfig::Swdio{})>;

            static_assert(SwdConfig::driverSm != SwdConfig::samplerSm,
                          "PioSwd: the driver and the sampler are two state machines");

            /// Where the driver rests: stalled at the `pull` behind "top".
            static constexpr std::uint32_t driverRest = driverOffset + Driver::offset("top") + 1U;

            /// One machine cycle at divider 1, rounded up.
            static constexpr std::chrono::nanoseconds cycleTime{
              (1'000'000'000LL + static_cast<std::int64_t>(SwdConfig::clockSpeed) - 1)
              / static_cast<std::int64_t>(SwdConfig::clockSpeed)};

            /// A jump to the driver's first instruction that keeps SWCLK high. A machine without a side-set enable
            /// bit sets its side-set pins with every instruction ("If there is no enable bit, every instruction on
            /// that state machine will perform a side-set", RP2350 datasheet 11.5.1, md l.47419), and of a forced one
            /// only the delay is said to be left out ("Delay cycles are ignored on instructions written to the INSTR
            /// register", 11.5.7, md l.48000): a plain forced `jmp` has the clock's bit at 0. That bit is the top one
            /// of the instruction's side-set/delay field, bits 12:8 ("The MSBs of an instruction's side-set/delay
            /// field ... are used for side-set data", SMx_PINCTRL.SIDESET_BASE, md l.50132).
            static constexpr std::uint16_t driverToTop = static_cast<std::uint16_t>(
              ((driverOffset + Driver::offset("top")) & 0x1FU) | (1U << 12U));

            using Budget = SwdBurstBudget<typename Clock::duration>;

            // the clock divider, and with it a burst's bound (budget())
            inline static Budget        pace_{Budget::at(cycleTime, cyclesPerBit, 1)};
            inline static bool          released_{};
            inline static std::uint32_t repeated_{};
            inline static std::uint32_t timeouts_{};
            inline static std::uint32_t samplesLost_{};
            inline static std::uint32_t channelsStuck_{};

            template<bool Increment>
            static constexpr ::Kvasir::DMA::ChannelConfig txConfig{
              .priority       = priority,
              .trigger        = DriverSm::template txDmaTrigger<Dma>(),
              .size           = Dma::TransferSize::size32,
              .incrementRead  = Increment,
              .incrementWrite = false,
              .irqQuiet       = true};   // the end of a burst is polled (finish())

            static constexpr ::Kvasir::DMA::ChannelConfig rxConfig{
              .priority       = priority,
              .trigger        = SamplerSm::template rxDmaTrigger<Dma>(),
              .size           = Dma::TransferSize::size32,
              .incrementRead  = false,
              .incrementWrite = true,
              .irqQuiet       = true};

            [[SWD_HOT]] static void startRx(std::span<std::uint32_t> samples) {
                if(samples.empty()) { return; }
                Dma::template start<rxChannel, rxConfig>(samples.data(),
                                                         SamplerSm::rxFifoAddress,
                                                         samples.size());
            }

            // The sampler's Y: the samples of a transfer less one. A forced `set y` reaches 31 at most, so the word goes
            // through the machine's TX FIFO, which its program does not use (forced instructions: RP2350 datasheet
            // 11.5.7; they run on a machine that is not enabled, as the pin set-up of every state machine relies on).
            static void loadSampleCount() {
                SamplerSm::tryPush(swdTransferSamples - 1U);
                SamplerSm::exec(Kvasir::Pio::Enc::pull(false, true));
                SamplerSm::exec(
                  Kvasir::Pio::Enc::out(static_cast<unsigned>(Kvasir::Pio::Out::y), 32));
            }

            [[SWD_HOT]] static void clearSamplerStall() {
                apply(Kvasir::Register::reset(
                  Kvasir::Register::bit<SwdConfig::samplerSm>(PioRegs::FDEBUG::rxstall)));
            }

            [[nodiscard]] static bool samplerStalled() {
                return get<0>(apply(read(
                         Kvasir::Register::bit<SwdConfig::samplerSm>(PioRegs::FDEBUG::rxstall))))
                    != 0;
            }

            // Both machines from their first instruction, nothing in a FIFO, nothing pending between them; the pins
            // released. The Startup's last step for them, and what follows a burst that did not finish.
            // The pins are let go first, and the driver is not sent to its start with StateMachine::restartAt(): that
            // forced `jmp` has no side-set bit and would pull SWCLK low (driverToTop) - with the pads still on after a
            // burst that broke off, an edge of its own for a target in the middle of a transfer.
            [[SWD_HOT]] static void start() {
                DriverSm::setEnabled(false);
                SamplerSm::setEnabled(false);
                release();
                DriverSm::clearFifos();
                SamplerSm::clearFifos();
                SamplerSm::clearIrqFlags(1U << static_cast<unsigned>(swdSyncIrq));
                clearSamplerStall();
                DriverSm::restartState();
                DriverSm::exec(driverToTop);
                SamplerSm::restartAt(Sampler::offset("top"));
                loadSampleCount();
                Kvasir::Pio::startInSync<DriverSm, SamplerSm>();
            }

            static void setDivider(std::uint16_t divider) {
                pace_ = Budget::at(cycleTime, cyclesPerBit, divider);
                apply(write(DriverClkdiv::_int, divider));
                apply(write(SamplerClkdiv::_int, divider));
                apply(Kvasir::Register::atomic(
                  set(Kvasir::Register::bit<SwdConfig::driverSm>(PioRegs::CTRL::clkdiv_restart)),
                  set(Kvasir::Register::bit<SwdConfig::samplerSm>(PioRegs::CTRL::clkdiv_restart))));
            }

            // The data pad first: should the clock pad's coming on be an edge for the target (one that pulls SWCLK
            // down), the line has the driver's level at it and not a floating one.
            [[SWD_HOT]] static void prepare() {
                if(released_) {
                    apply(clear(DataPad::od));
                    apply(clear(ClockPad::od));
                    released_ = false;
                }
                clearSamplerStall();
            }

            // A burst's bound (SwdBurstBudget, worked out where the divider is set).
            [[nodiscard,
              SWD_HOT]] static typename Clock::duration
            budget(std::size_t words) {
                return pace_.of(words);
            }

            // In this order: every record is in the FIFO, the driver has taken them all, and it is back at its `pull`
            // (it leaves that address with each word it takes, so being there with nothing left is being done); the
            // sampler's words are all in memory.
            [[nodiscard,
              SWD_HOT]] static bool
            atRest(bool sampled) {
                return Dma::template ready<txChannel>() && DriverSm::txEmpty()
                    && DriverSm::pc() == driverRest
                    && (!sampled || Dma::template ready<rxChannel>());
            }

            [[SWD_HOT]] static std::expected<void,
                                             PhyFault>
            finish(std::size_t words,
                   bool        sampled) {
                auto const deadline = Clock::now() + budget(words);
                while(!atRest(sampled)) {
                    if(Clock::now() >= deadline) {
                        if(atRest(sampled)) { break; }
                        // a channel that is still busy may not be started again ("The channel must not be restarted
                        // until its CTRL.BUSY flag de-asserts", RP2350 datasheet 12.6.8.3); nothing here can make it
                        // rest, so it is counted for whoever watches the driver
                        if(!Dma::template abort<txChannel, rxChannel>()) { ++channelsStuck_; }
                        start();
                        ++timeouts_;
                        return std::unexpected{PhyFault::timeout};
                    }
                }
                Kvasir::Hal::takeFromHardware();
                // a word more than the burst's: the samples are not the transfers' any more
                bool const lost = samplerStalled() || !SamplerSm::rxEmpty();
                if(lost) {
                    start();
                    ++samplesLost_;
                    return std::unexpected{PhyFault::samplesLost};
                }
                return {};
            }
        };
    }   // namespace Detail

    /// The Phy. One object; `MaxRun`: the transfers of one burst (the object holds four words for each).
    template<typename SwdConfig,
             typename Clock,
             typename Dma,
             typename DmaChannels,
             std::size_t MaxRun = 256>
    class PioSwd
      : public Detail::SwdPhyCore<
          typename Detail::PioSwdLink<SwdConfig, Clock, Dma, DmaChannels>::Driver,
          typename Detail::PioSwdLink<SwdConfig, Clock, Dma, DmaChannels>::AfterOkDriver,
          typename Detail::PioSwdLink<SwdConfig, Clock, Dma, DmaChannels>::Sampler,
          Detail::PioSwdLink<SwdConfig, Clock, Dma, DmaChannels>,
          MaxRun> {
    public:
        using Link    = Detail::PioSwdLink<SwdConfig, Clock, Dma, DmaChannels>;
        using Entries = typename Link::Entries;
        using Core    = Detail::SwdPhyCore<typename Link::Driver,
                                           typename Link::AfterOkDriver,
                                           typename Link::Sampler,
                                           Link,
                                           MaxRun>;

        constexpr PioSwd()
          : Core{link_,
                 Link::driverOffset,
                 {}} {}

        /// SWCLK as it is now, and the fastest it can be.
        [[nodiscard]] static Units::Hertz clock() { return Link::clock(); }

        static constexpr Units::Hertz fastestClock{Link::fastestClock};

        /// SWCLK never above `ceiling` from now on (slower() still slows it; the next limit() sets it again). What it
        /// is. The sample point of another clock is another: looked for at once, and where nothing answers now, in
        /// front of the next DPIDR read - as it is while the pins are let go: nothing is clocked into a target nobody
        /// talks to.
        Units::Hertz limit(Units::Hertz ceiling) {
            if(Link::limit(ceiling)) {
                if(Link::released()) {
                    this->untrain();
                } else {
                    this->retrain();
                }
            }
            return Link::clock();
        }

        /// Both pins let go until the next transfer or sequence.
        static void release() { Link::release(); }

        [[nodiscard]] static std::uint32_t timeouts() { return Link::timeouts(); }

        [[nodiscard]] static std::uint32_t samplesLost() { return Link::samplesLost(); }

        [[nodiscard]] static std::uint32_t channelsStuck() { return Link::channelsStuck(); }

    private:
        inline static Link link_{};
    };

}}   // namespace Kvasir::Swd
