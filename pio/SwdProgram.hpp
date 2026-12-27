#pragma once
// The PIO programs of a Serial Wire Debug host, and the words that go into and come out of them. Apart from the driver so
// the host tests (tests/swd_program_test.cpp) run them cycle by cycle against a model of a debug port, without a chip.
//
// Two state machines of one PIO block share the SWDIO pin:
//   - the driver owns SWCLK (side-set) and SWDIO as an output: it clocks every bit and drives the host's;
//   - the sampler has no outputs: started by the driver for every transfer, it takes one sample of SWDIO per clock
//     period, at a cycle the host chooses (the delay of its `wait`), so the sample point can sit anywhere in a period
//     and further than a period after the clock edge - a debug port answers a round trip after the edge that asks.
//
// Every transfer has the same 46 clock periods (Arm Debug Interface v6, IHI 0074E, B4.2.1 / B4.2.2: 8 request bits,
// turnaround, 3 ACK bits, then 33 data bits and a turnaround for a read, or a turnaround and 33 data bits for a write),
// whatever the target acknowledges. That is the protocol's shape only while the debug port's CTRL/STAT.ORUNDETECT is
// set ("a data transfer phase is required on all responses, including WAIT and FAULT", B4.1.1): a host that uses these
// programs sets it first, with transfers that are never answered WAIT or FAULT (a DPIDR read, an ABORT write: B4.2.3,
// B4.2.4), and reads the ACK of every transfer afterwards, out of the samples.
//
// The driver takes records from its TX FIFO, the first 5 bits of each the address to continue at:
//   transfer: one word (+ the data word of a write, which is taken from the FIFO also when it is not driven) -
//             request(), read(), write()
//   drive:    two words, 33 bits driven as they are (line reset, the dormant wake-up, idle periods) - drive()
// The sampler pushes two words per transfer (46 samples) - Samples, decode().
//
// A second driver, SwdAfterOkDriverProgram, is for a host that runs the port with ORUNDETECT clear (a CMSIS-DAP
// client: OpenOCD clears it in every CTRL/STAT write): it clocks a transfer's data phase only after an OK. "This phase
// is only present when either: a data read or data write request is followed by a valid (OK) acknowledge response; the
// CTRL/STAT.ORUNDETECT flag is 0b1" (B4.1.1); a WAIT or FAULT is the request, a turnaround, the ACK and a turnaround
// (B4.2.3, B4.2.4, Table B4-6: "No data phase, unless overrun detection is enabled"), for a read and a write alike.
// Clocking the 33 periods anyway is a protocol error: a write's data, and a read's released line pulled up to ones,
// are taken for a request (B4.2.5). It is loaded over the first at run time (SwdPhyCore: the words that differ), both
// fitting into one block beside the sampler: 26 words, the first 19 in the first one's place - not as a mode of the
// first, whose request and turnaround cycles stay as they are.
#include "Asm.hpp"

// SWD_HOT: where an image places the code every transfer runs (kvasir_devices' kvasir/Swd/Hot.hpp). This header
// stands without that package (the programs alone, as their test builds them): nothing where the image places nothing.
#if defined(KVASIR_HOT_FUNCS_RAM) || defined(KVASIR_HOT_FUNCS_FLASH)
    #include "kvasir/Swd/Hot.hpp"
#else
    #define SWD_HOT
#endif

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace Kvasir { namespace Swd { namespace Detail {

    /// The PIO IRQ flag the driver raises for the sampler at the start of every transfer.
    inline constexpr int swdSyncIrq = 4;

    /// Clock periods of one transfer (IHI 0074E B4.2.1, B4.2.2), and the samples the sampler takes of it.
    inline constexpr unsigned swdTransferPeriods = 46;
    inline constexpr unsigned swdTransferSamples = 46;
    /// Clock periods of a WAIT or FAULT without a data phase: request, turnaround, ACK, turnaround (B4.2.3, B4.2.4).
    inline constexpr unsigned swdShortTransferPeriods = 13;

    /// The time a burst of the line may take before it counts as stuck (PioSwdLink::budget), at a clock divider: for
    /// each FIFO word twice its longest record - a read with what its record adds, swdTransferPeriods and 6 more
    /// periods of `cyclesPerBit` machine cycles at the divider - and 200 us for whatever keeps a DMA channel waiting.
    /// A word's share in `Duration`'s ticks is worked out once with the divider (at()) and rounded up, so that a
    /// burst's bound is a multiplication, no 64-bit division a burst; it is never below the whole product cast down
    /// and a tick more, the bound it replaces, and at most a tick a word above it. The divider is kept with it: the
    /// two cannot disagree.
    template<typename Duration>
    class SwdBurstBudget {
    public:
        [[nodiscard]] static constexpr SwdBurstBudget at(std::chrono::nanoseconds cycleTime,
                                                         unsigned                 cyclesPerBit,
                                                         std::uint16_t            divider) {
            return SwdBurstBudget{
              divider,
              std::chrono::ceil<Duration>(cycleTime
                                          * static_cast<std::int64_t>(2U * (swdTransferPeriods + 6U)
                                                                      * cyclesPerBit * divider))};
        }

        [[nodiscard]] constexpr std::uint16_t divider() const { return divider_; }

        /// The bound of a burst of `words` FIFO words.
        [[nodiscard,
          SWD_HOT]] constexpr Duration
        of(std::size_t words) const {
            return (perWord_ * static_cast<typename Duration::rep>(words))
                 + std::chrono::duration_cast<Duration>(std::chrono::microseconds{200})
                 + Duration{1};
        }

    private:
        constexpr SwdBurstBudget(std::uint16_t divider,
                                 Duration      perWord)
          : divider_{divider}
          , perWord_{perWord} {}

        std::uint16_t divider_;
        Duration      perWord_;
    };

    /// Cycles the pad, the wire and the target are allowed besides the round trip a driver's clock shape allows: the
    /// input synchroniser's two where it is not bypassed, and one. Where the sample point is looked for (SwdPhyCore's
    /// window) and where SwdAfterOkDriverProgram reads the ACK both count with it.
    inline constexpr unsigned swdAnswerLag = 3;

    /// SWCLK (side-set) and SWDIO as an output. A bit is `Low` cycles of SWCLK low, then `High` cycles high; the host's
    /// bits change at the falling edge and the target takes them at the rising one ("sampling is performed on the rising
    /// edge of SWCLK", IHI 0074E B4.3.1). Between records the clock rests high with the host driving the line.
    ///
    /// X counts bits. The ISR holds a record's 33rd driven bit (nothing is sampled here). OUT, SET: SWDIO; shift right
    /// (LSB first, B4.1.5), no autopull: `jmp !osre` ends the 32 bits of a data word.
    template<unsigned Low, unsigned High>
    struct SwdDriverProgram : Kvasir::Pio::Program<Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
        using namespace Kvasir::Pio;
        a.sideSet(1);   // SWCLK
        a.outConfig(1, true, false, 32);
        a.setConfig(1);
        a.wrapTarget();
        a.label("top");
        a.set(Set::pindirs, 1)
          .side(1);                  // after a read: the turnaround is over, the host drives again
        a.pull().side(1);            // a record; between bursts the machine rests here
        a.out(Out::pc, 5).side(1);   // -> request | drive

        a.label("request");
        a.irqWait(swdSyncIrq)
          .side(1);   // the sampler starts; until it has taken the flag the clock rests
        a.set(Set::x, 7).side(1);
        a.label("requestBit");   // periods 1..8: Start, APnDP, RnW, A[2:3], Parity, Stop, Park
        a.out(Out::pins, 1).side(0).delay(Low - 1);
        a.jmp(Cond::xDec, "requestBit").side(1).delay(High - 1);
        a.set(Set::pindirs, 0)
          .side(0)
          .delay(Low - 1);   // period 9, the turnaround: released at its falling edge
        a.out(Out::x, 6).side(1).delay(High
                                       - 1);   // the periods nobody or the target drives, less one
        a.label(
          "released");   // periods 10..46 of a read (ACK, data, turnaround), 10..13 of a write (ACK, turnaround)
        a.nop().side(0).delay(Low - 1);
        a.jmp(Cond::xDec, "released").side(1).delay(High - 1);
        a.out(Out::pc, 5).side(1);   // a read: -> top; a write: -> drive

        a.label("drive");
        a.out(Out::isr, 1).side(1);       // bit 33: a write's parity
        a.pull().side(1);                 // bits 1..32
        a.set(Set::pindirs, 1).side(1);   // a write: the target let go a period ago
        a.label("driveBit");
        a.out(Out::pins, 1).side(0).delay(Low - 1);
        a.jmp(Cond::notOsre, "driveBit").side(1).delay(High - 1);
        a.mov(MovDst::pins, MovSrc::isr).side(0).delay(Low - 1);
        a.nop().side(1).delay(High - 1);
        a.wrap();
    })> {
        static_assert(Low >= 1 && Low <= 16 && High >= 1 && High <= 16,
                      "a clock phase is 1..16 cycles (one side-set bit leaves 4 delay bits)");
        static constexpr unsigned lowCycles    = Low;
        static constexpr unsigned highCycles   = High;
        static constexpr unsigned cyclesPerBit = Low + High;
        /// Cycles a record adds to its bits: the clock rests high that long (the sampler's hand-over not counted).
        static constexpr unsigned readOverhead  = 3 + 2 + 1;
        static constexpr unsigned writeOverhead = 3 + 2 + 1 + 3;
        static constexpr unsigned driveOverhead = 3 + 3;
        /// The longest round trip, in cycles from a clock edge at the host's pad to the target's answer there: the
        /// target lets go of a read's last bit that long after the rising edge of period 45, and the host drives again
        /// one period, the high phase and two cycles after that edge.
        static constexpr unsigned maxRoundTripCycles = Low + High + High + 1;
    };

    /// The cycles of SwdAfterOkDriverProgram<Low, High>. Its driver takes the ACK's first bit itself (`jmp pin`; the
    /// GPIO input is the sampler's, synchroniser bypass included: "bypassed, on a per-GPIO basis" by the block's
    /// INPUT_SYNC_BYPASS, RP2350 datasheet 11.5.6.3) - 1 for an OK, 0 for a WAIT or FAULT (Table B4-1: OK 0b100, WAIT 0b010, FAULT 0b001 as ACK[0:2], ACK[0]
    /// first on the wire, B4.1.5) - and must have it before the falling edge of period 14, where the next request or
    /// idle cycles begin. A target drives that bit from a round trip behind the rising edge of period 9 for a period;
    /// that round trip is anything from 0 to the longest a sample point can be trained at (SwdPhyCore's window:
    /// a period less a cycle, the clock shape's longest round trip, swdAnswerLag and a cycle of the two machines'
    /// hand-over). So the clock rests high behind that edge - the turnaround's high phase made longer - until the bit is
    /// there for every one of them, `ackSampleCycles` behind the edge, and the driver takes it in the last cycles of
    /// that rest: the bit stays until a round trip behind the next rising edge (B4.3.1: the target changes the line
    /// at rising edges), which comes after. No speed limit follows: what a training can find, this reads.
    ///
    /// The rest is the only clock period that is longer, by `stretchCycles` - IHI 0074E gives the SWD clock no timing
    /// ("This specification does not describe the physical characteristics of the SWD interface, such as signal
    /// timings", B4 introduction), lets it stop when the port is idle (B4.1.1, B4.3.1), and a port samples and changes
    /// the line at the clock's edges only (B4.3.1); a phase held longer is a slower clock for one period. The first
    /// driver already holds the high phase of a write's period 13 four cycles longer. Everything behind the rest moves
    /// by `stretchCycles`: the sampler's sample point for this driver is the trained one that much later
    /// (SwdPhyCore::afterOkPoint), at which the ACK's first bit - longer by the same - is still read.
    template<unsigned Low, unsigned High>
    struct SwdAfterOkShape {
        static constexpr unsigned period = Low + High;
        static constexpr unsigned maxRoundTripCycles
          = Low + High + High + 1;   // as SwdDriverProgram
        /// From the rising edge of period 9 to the `jmp pin`.
        static constexpr unsigned ackSampleCycles
          = (period - 1) + maxRoundTripCycles + swdAnswerLag + 2;
        /// The two delays of the rest in front of the `jmp pin` (`out y` and `out x`, 4 delay bits each).
        static constexpr unsigned firstDelay  = std::min(15U, ackSampleCycles - 2);
        static constexpr unsigned secondDelay = ackSampleCycles - 2 - firstDelay;
        /// Whether the rest fits the two delays: a shape up to 5 + 5 cycles a bit.
        static constexpr bool fits = secondDelay <= 15;
        /// The rest: from the rising edge of period 9 the clock is high ackSampleCycles + 3 cycles (the `jmp pin`
        /// and the two equal paths behind it) instead of High.
        static constexpr unsigned stretchCycles = ackSampleCycles + 3 - High;
    };

    /// The driver that clocks a data phase after an OK only. Records (RecordsAfterOk) as the first driver's, a
    /// transfer's with two more fields: where to go on after a WAIT or FAULT, and the released periods in front of
    /// the data or the end. Its words 0..2 are the first driver's (the machine rests at word 1 while one is loaded over
    /// the other), and so are its wrap and its rest address.
    ///
    /// After the request and the turnaround's low phase (as the first driver's), the rest (SwdAfterOkShape), `out y`
    /// the address for a WAIT or FAULT, `out x` the released periods, and `jmp pin`:
    ///   1 (OK - or nobody answers, the line pulled up: the first driver's back-off): X periods released and the
    ///     record's next address, as the first driver - a read's ACK, data and turnaround, a write's ACK and turnaround
    ///     and its data;
    ///   0 (WAIT, FAULT): 4 periods released - ACK and turnaround, periods 10..13 - and then Y: a read's `top`, the
    ///     host driving again as behind a read's last turnaround; a write's `drain`, which takes the data word from the
    ///     FIFO and drives none of it.
    /// Both paths are three cycles from the `jmp pin` to the falling edge of period 10, so the sampler's samples of
    /// the ACK are where they are for either.
    template<unsigned Low, unsigned High>
    struct SwdAfterOkDriverProgram
      : Kvasir::Pio::Program<Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
          using namespace Kvasir::Pio;
          using Shape = SwdAfterOkShape<Low, High>;
          a.sideSet(1);   // SWCLK
          a.outConfig(1, true, false, 32);
          a.setConfig(1);
          a.wrapTarget();
          a.label("top");
          a.set(Set::pindirs, 1).side(1);
          a.pull().side(1);
          a.out(Out::pc, 5).side(1);

          a.label("request");
          a.irqWait(swdSyncIrq).side(1);
          a.set(Set::x, 7).side(1);
          a.label("requestBit");
          a.out(Out::pins, 1).side(0).delay(Low - 1);
          a.jmp(Cond::xDec, "requestBit").side(1).delay(High - 1);
          a.set(Set::pindirs, 0).side(0).delay(Low - 1);       // period 9, the turnaround
          a.out(Out::y, 5).side(1).delay(Shape::firstDelay);   // its high phase, held: the rest
          a.out(Out::x, 6).side(1).delay(Shape::secondDelay);
          a.label("ack");
          a.jmp(Cond::pin, "ok").side(1);          // ACK[0]
          a.set(Set::x, 3).side(1);                // WAIT, FAULT: periods 10..13
          a.mov(MovDst::osr, MovSrc::y).side(1);   // and then Y
          a.label("released");
          a.nop().side(0).delay(Low - 1);
          a.jmp(Cond::xDec, "released").side(1).delay(High - 1);
          a.out(Out::pc, 5).side(1);

          a.label("drive");
          a.out(Out::isr, 1).side(1);
          a.jmp("drivePull").side(1);
          a.label("drain");
          a.pull().side(1);   // a WAIT or FAULT to a write: its data word, not driven
          a.wrap();
          a.label("drivePull");
          a.pull().side(1);
          a.set(Set::pindirs, 1).side(1);
          a.label("driveBit");
          a.out(Out::pins, 1).side(0).delay(Low - 1);
          a.jmp(Cond::notOsre, "driveBit").side(1).delay(High - 1);
          a.mov(MovDst::pins, MovSrc::isr).side(0).delay(Low - 1);
          a.jmp("top").side(1).delay(High - 1);
          a.label("ok");
          a.jmp("released").side(1).delay(1);   // as long as the two instructions of the other path
      })> {
        using Shape = SwdAfterOkShape<Low, High>;
        static_assert(Low >= 1 && Low <= 16 && High >= 1 && High <= 16,
                      "a clock phase is 1..16 cycles (one side-set bit leaves 4 delay bits)");
        static_assert(
          Shape::fits,
          "the rest in front of the ACK's bit does not fit two delays of 15 at this clock shape");
        static constexpr unsigned lowCycles          = Low;
        static constexpr unsigned highCycles         = High;
        static constexpr unsigned cyclesPerBit       = Low + High;
        static constexpr unsigned maxRoundTripCycles = Shape::maxRoundTripCycles;
        static constexpr unsigned ackSampleCycles    = Shape::ackSampleCycles;
        static constexpr unsigned stretchCycles      = Shape::stretchCycles;
        /// Cycles a record adds to its bits, the rest not counted: a read's as the first driver's; a write's one more
        /// (the jump to its data's `pull`); a WAIT or FAULT ends as a read does.
        static constexpr unsigned readOverhead  = 3 + 2 + 1;
        static constexpr unsigned writeOverhead = 3 + 2 + 1 + 4;
        static constexpr unsigned driveOverhead = 3 + 4;
    };

    /// One sample of SWDIO per clock period, `swdTransferSamples` of them from the driver's go. IN: SWDIO; shift right,
    /// autopush at 32, the rest pushed at the end: two words per transfer (Samples).
    ///
    /// Y holds the sample count less one: the host puts it there once, before the first transfer (a forced `set y` does
    /// not reach 45: `out y, 32` of a word pulled for it). The delay of the first instruction is the sample point: the
    /// host rewrites that word (sampleDelay()) while the machine waits there.
    template<unsigned Period>
    struct SwdSamplerProgram : Kvasir::Pio::Program<Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
        using namespace Kvasir::Pio;
        a.inConfig(32, true, true, 32);
        a.wrapTarget();
        a.label("top");
        a.wait(
          1,
          Wait::irq,
          swdSyncIrq);   // the driver's transfer start; takes the flag, which lets the driver go on
        a.mov(MovDst::x, MovSrc::y);
        a.label("sample");
        a.in(In::pins, 1).delay(Period - 2);
        a.jmp(Cond::xDec, "sample");
        a.push();   // the samples past the 32 the autopush took
        a.wrap();
    })> {
        static_assert(Period >= 2 && Period <= 33,
                      "a sample takes two instructions; 5 delay bits");
        static constexpr unsigned cyclesPerSample = Period;
        static constexpr unsigned maxSampleDelay  = 31;

        /// The word for the program's first slot with `delay` cycles between the driver's go and the first sample.
        static constexpr std::uint16_t sampleDelay(unsigned delay) {
            return static_cast<std::uint16_t>((SwdSamplerProgram::instructions[0] & 0xE0FFU)
                                              | ((delay & 0x1FU) << 8U));
        }
    };

    // ---- records ------------------------------------------------------------------------------------------------

    /// A request's 8 bits as they go onto the wire, bit 0 first (IHI 0074E B4.2: Start 1, APnDP, RnW, A[2], A[3], Parity
    /// over those four (even, B4.1.6), Stop 0, Park 1). `address` is the register's, 0x0 / 0x4 / 0x8 / 0xC.
    constexpr std::uint8_t request(bool         accessPort,
                                   bool         read,
                                   std::uint8_t address) {
        unsigned const a2     = (address >> 2U) & 1U;
        unsigned const a3     = (address >> 3U) & 1U;
        unsigned const ap     = accessPort ? 1U : 0U;
        unsigned const rnw    = read ? 1U : 0U;
        unsigned const parity = (ap + rnw + a2 + a3) & 1U;
        return static_cast<std::uint8_t>(1U | (ap << 1U) | (rnw << 2U) | (a2 << 3U) | (a3 << 4U)
                                         | (parity << 5U) | (1U << 7U));
    }

    /// The parity bit of 32 data bits: set when an odd number of them is (even parity, IHI 0074E B4.1.6).
    constexpr bool parityBit(std::uint32_t data) { return (std::popcount(data) & 1) != 0; }

    /// The records of a driver program loaded at `base` (its load offset in the PIO's instruction memory: `out pc`
    /// takes absolute addresses).
    template<typename Driver>
    struct Records {
        unsigned base{};

        /// A read: one word.
        [[nodiscard,
          gnu::always_inline]] constexpr std::uint32_t
        read(std::uint8_t requestBits) const {
            return header(requestBits, releasedRead, Driver::offset("top"), false);
        }

        /// A write: these two words.
        [[nodiscard,
          gnu::always_inline]] constexpr std::array<std::uint32_t,
                                                    2>
        write(std::uint8_t  requestBits,
              std::uint32_t data) const {
            return {header(requestBits, releasedWrite, Driver::offset("drive"), parityBit(data)),
                    data};
        }

        /// 33 bits driven as they are: `bits` first, bit 0 first, then `last`.
        [[nodiscard,
          gnu::always_inline]] constexpr std::array<std::uint32_t,
                                                    2>
        drive(std::uint32_t bits,
              bool          last) const {
            return {(base + Driver::offset("drive")) | ((last ? 1U : 0U) << 5U), bits};
        }

    private:
        // the periods of a transfer the host does not drive, after the turnaround of period 9
        static constexpr unsigned releasedRead  = 37;   // 3 ACK, 33 data, the turnaround
        static constexpr unsigned releasedWrite = 4;    // 3 ACK, the turnaround

        [[nodiscard,
          gnu::always_inline]] constexpr std::uint32_t
        header(std::uint8_t requestBits,
               unsigned     released,
               unsigned     next,
               bool         parity) const {
            return (base + Driver::offset("request")) | (std::uint32_t{requestBits} << 5U)
                 | ((released - 1U) << 13U) | ((base + next) << 19U) | ((parity ? 1U : 0U) << 24U);
        }
    };

    /// The records of SwdAfterOkDriverProgram loaded at `base`: a transfer's header has, in the order the driver takes
    /// them, the address to go on at, the request, where to go on after a WAIT or FAULT, the released periods less
    /// one, the next address and a write's parity (30 bits).
    template<typename Driver>
    struct RecordsAfterOk {
        unsigned base{};

        [[nodiscard,
          gnu::always_inline]] constexpr std::uint32_t
        read(std::uint8_t requestBits) const {
            return header(requestBits,
                          Driver::offset("top"),
                          releasedRead,
                          Driver::offset("top"),
                          false);
        }

        [[nodiscard,
          gnu::always_inline]] constexpr std::array<std::uint32_t,
                                                    2>
        write(std::uint8_t  requestBits,
              std::uint32_t data) const {
            return {header(requestBits,
                           Driver::offset("drain"),
                           releasedWrite,
                           Driver::offset("drive"),
                           parityBit(data)),
                    data};
        }

        [[nodiscard,
          gnu::always_inline]] constexpr std::array<std::uint32_t,
                                                    2>
        drive(std::uint32_t bits,
              bool          last) const {
            return {(base + Driver::offset("drive")) | ((last ? 1U : 0U) << 5U), bits};
        }

    private:
        static constexpr unsigned releasedRead  = 37;   // 3 ACK, 33 data, the turnaround
        static constexpr unsigned releasedWrite = 4;    // 3 ACK, the turnaround

        [[nodiscard,
          gnu::always_inline]] constexpr std::uint32_t
        header(std::uint8_t requestBits,
               unsigned     notOk,
               unsigned     released,
               unsigned     next,
               bool         parity) const {
            return (base + Driver::offset("request")) | (std::uint32_t{requestBits} << 5U)
                 | ((base + notOk) << 13U) | ((released - 1U) << 18U) | ((base + next) << 24U)
                 | ((parity ? 1U : 0U) << 29U);
        }
    };

    // ---- samples ------------------------------------------------------------------------------------------------

    enum class Ack : std::uint8_t { ok = 0b001, wait = 0b010, fault = 0b100 };

    /// What a transfer's samples say, read with the ACK's first bit at sample `first`.
    struct Answer {
        std::uint8_t
          ack{};   // ACK[0:2] as a number, bit 0 first on the wire: an Ack, or no answer (0, 7)
        std::uint32_t data{};       // a read's RDATA
        bool          parityOk{};   // of RDATA

        [[nodiscard]] constexpr bool ok() const {
            return ack == static_cast<std::uint8_t>(Ack::ok);
        }
    };

    /// The two words the sampler pushed for one transfer: sample k is bit k.
    constexpr std::uint64_t samples(std::uint32_t first32,
                                    std::uint32_t rest) {
        return std::uint64_t{first32} | (std::uint64_t{rest >> (64U - swdTransferSamples)} << 32U);
    }

    /// The last sample index the ACK's first bit can have: the parity bit is 35 samples behind it.
    inline constexpr unsigned swdLastAckSample = swdTransferSamples - 36;

    ///
    /// In shifts of 32 bits, as decodeReadRun(): the ACK and the data's first bit lie in the first word for every
    /// `first` up to swdLastAckSample, the data's last bits and the parity in the second - a shift of the 64 bits by a
    /// number known only at run time is a library call on a 32-bit core, three of them a transfer.
    [[SWD_HOT]] constexpr Answer decode(std::uint64_t all,
                                        unsigned      first) {
        static_assert(swdLastAckSample + 3U < 32U,
                      "the ACK and the data's first bit lie in the first word");
        auto const     low    = static_cast<std::uint32_t>(all);
        auto const     high   = static_cast<std::uint32_t>(all >> 32U);
        unsigned const dataAt = first + 3U;
        Answer         a;
        a.ack      = static_cast<std::uint8_t>((low >> first) & 7U);
        a.data     = (low >> dataAt) | (high << (32U - dataAt));
        a.parityOk = (((high >> dataAt) & 1U) != 0) == parityBit(a.data);
        return a;
    }

    /// A run of reads' samples (two words a transfer, as the sampler pushed them) into `out`, one word a transfer:
    /// whether every transfer was acknowledged OK with the parity of its data right. As decode() says of each, and
    /// what a run of a thousand words needs it to cost: the ACK's place is the same for all of them, so the shifts are
    /// of 32 bits and fixed for the run, the parity is folded in place, and what is wrong is gathered and looked at
    /// once. False: which transfer it was and what it said is decode()'s to tell; `out` then holds what the samples
    /// held, right or not.
    [[SWD_HOT]] constexpr bool decodeReadRun(std::span<std::uint32_t const> samples,
                                             unsigned                       first,
                                             std::span<std::uint32_t>       out) {
        static_assert(swdLastAckSample + 3U < 32U,
                      "the ACK and the data's first bit lie in the first word");
        unsigned const dataAt = first + 3U;     // the data's first bit: in the first word
        unsigned const upper  = 32U - dataAt;   // where the second word's bits join it
        std::uint32_t  wrong  = 0;
        for(std::size_t i = 0; i != out.size(); ++i) {
            std::uint32_t const low  = samples[2 * i];
            std::uint32_t const high = samples[(2 * i) + 1] >> (64U - swdTransferSamples);
            std::uint32_t const data = (low >> dataAt) | (high << upper);
            std::uint32_t       fold = data ^ (data >> 16U);
            fold ^= fold >> 8U;
            fold ^= fold >> 4U;
            // 0x6996: the parity of each of the sixteen values of four bits
            std::uint32_t const odd = (0x6996U >> (fold & 0xFU)) & 1U;
            wrong |= (((low >> first) & 7U) ^ 1U /* Ack::ok */) | (odd ^ ((high >> dataAt) & 1U));
            out[i] = data;
        }
        return wrong == 0;
    }

}}}   // namespace Kvasir::Swd::Detail
