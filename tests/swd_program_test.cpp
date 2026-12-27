// The Serial Wire Debug host's PIO programs (pio/SwdProgram.hpp), on the host.
//
// Both state machines run cycle by cycle (PioSim.hpp) against a debug port that sees nothing but the two pins
// (SwdTargetModel.hpp) and answers a chosen number of cycles after the clock edge - the round trip through pads and
// wire, which at tens of MHz is as long as a bit. For several clock shapes and round trips this checks:
//   - the wire: 46 clock periods a transfer, every phase as long as the program says, the host's bits changing at
//     falling edges, the line released and taken back where the protocol has its turnarounds, nobody driving against
//     the other, the machines at rest with the clock high and the host driving;
//   - the dormant wake-up and the line reset out of `drive` records, a DPIDR read behind them;
//   - the sample point: which sampler delays read a transfer right, that they are a whole clock period wide, and that
//     they follow the round trip cycle for cycle - what a host's training relies on;
//   - bursts of reads and writes through a MEM-AP, data and parity; a target that is busy: WAIT, the sticky overrun,
//     FAULT for the rest, and the replay after an ABORT; why overrun detection has to be on first;
//   - an RX FIFO nobody empties: the stall flag is set, the one sign a host has that samples were lost;
//   - the cycles a transfer takes, printed as transfers a second.
#include "PioSim.hpp"
#include "SwdBench.hpp"
#include "SwdTargetModel.hpp"
#include "pio/SwdProgram.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <optional>
#include <ratio>
#include <vector>

namespace {

using Kvasir::Swd::Detail::parityBit;
using Kvasir::Swd::Detail::request;
using Kvasir::Swd::Detail::samples;
using Kvasir::Swd::Detail::SwdDriverProgram;
using Kvasir::Swd::Detail::swdLastAckSample;
using Kvasir::Swd::Detail::SwdSamplerProgram;
using Kvasir::Swd::Detail::swdTransferPeriods;

// ---- the words, without a simulator ----------------------------------------------------------------------------
// IHI 0074E B4.2: Start, APnDP, RnW, A[2], A[3], Parity, Stop, Park - bit 0 first
static_assert(request(false,
                      true,
                      0x0)
                == 0b1010'0101,
              "DPIDR read: 1 0 1 0 0 1 0 1 on the wire (Figure B4-8)");
static_assert(request(false,
                      false,
                      0x0)
                == 0b1000'0001,
              "ABORT write");
static_assert(request(false,
                      true,
                      0x4)
                == 0b1000'1101,
              "CTRL/STAT read");
static_assert(request(false,
                      false,
                      0x8)
                == 0b1011'0001,
              "SELECT write");
static_assert(request(false,
                      true,
                      0xC)
                == 0b1011'1101,
              "RDBUFF read");
static_assert(request(true,
                      true,
                      0xC)
                == 0b1001'1111,
              "AP read at 0xC: four bits set, parity 0");
static_assert(request(true,
                      false,
                      0x4)
                == 0b1000'1011,
              "AP write at 0x4");
static_assert(!parityBit(0) && parityBit(1) && !parityBit(3) && parityBit(0x8000'0000U)
                && !parityBit(0xFFFF'FFFFU),
              "the parity bit is set for an odd number of ones (B4.1.6)");

static_assert(SwdDriverProgram<2,
                               1>::instructions.size()
                  + SwdSamplerProgram<3>::instructions.size()
                <= 32,
              "both programs in one PIO block");
static_assert(SwdDriverProgram<2,
                               1>::sidesetCount
                  == 1
                && !SwdDriverProgram<2,
                                     1>::sidesetOptional,
              "one side-set bit, SWCLK");
static_assert(SwdSamplerProgram<3>::sidesetCount == 0,
              "the sampler drives nothing");
static_assert(
  (SwdSamplerProgram<3>::sampleDelay(0) & 0x1F00U) == 0
    && (SwdSamplerProgram<3>::sampleDelay(21) & 0x1F00U) == (21U << 8U)
    && (SwdSamplerProgram<3>::sampleDelay(21) & 0xE0FFU)
         == (SwdSamplerProgram<3>::instructions[0] & 0xE0FFU),
  "the sample delay is the delay field of the sampler's first word, the instruction untouched");

// 46 samples in two words: 32, then 14 in the top of the second (shift right)
static_assert(samples(0x8000'0001U,
                      0x0004'0000U)
                  == 0x0000'0001'8000'0001ULL
                && samples(0,
                           0x8000'0000U)
                     == (1ULL << 45U),
              "sample k is bit k");
static_assert(swdLastAckSample == 10,
              "ACK, 32 data bits and the parity need 36 samples of the 46");

int failures = 0;

void check(bool        ok,
           char const* what,
           char const* shape,
           unsigned    roundTrip) {
    if(!ok) {
        std::printf("  [FAIL] %s, round trip %u: %s\n", shape, roundTrip, what);
        ++failures;
    }
}

using SwdTest::Bench;

constexpr std::uint32_t ctrlStatWanted
  = 1U | (1U << 28U) | (1U << 30U);   // ORUNDETECT, both power-up requests
constexpr std::uint32_t ctrlStatUp = 1U | (3U << 28U) | (3U << 30U);   // and their acknowledges
constexpr std::uint32_t abortAll   = 0x1EU;   // every sticky flag's clear bit (B2.2.1)

struct SamplePoint {
    unsigned delay{};
    unsigned first{};
    unsigned width{};    // delays in a row that read right with this `first`
    unsigned lowest{};   // the first of them
};

// What a host does once per attach: every sampler delay, a few DPIDR reads each, and for each place the ACK can have
// in the samples whether all of them came back whole. The widest run of delays wins, its middle is the sample point;
// of equal runs the one with the shortest delays: the sampler is back for the next transfer sooner.
template<unsigned Low,
         unsigned High>
std::optional<SamplePoint> train(unsigned    roundTrip,
                                 char const* shape) {
    using B = Bench<Low, High>;
    std::array<std::array<bool, 32>, swdLastAckSample + 1> good{};
    for(unsigned delay = 0; delay <= B::Sampler::maxSampleDelay; ++delay) {
        B bench{roundTrip};
        bench.sampleDelay(delay);
        bench.wakeUp();
        for(unsigned i = 0; i < 4; ++i) { bench.read(request(false, true, 0x0)); }
        if(!bench.run()) {
            check(false, "the training burst does not come to rest", shape, roundTrip);
            return std::nullopt;
        }
        check(bench.sink.size() == 8, "two words of samples per transfer", shape, roundTrip);
        for(unsigned first = 0; first <= swdLastAckSample; ++first) {
            bool all = bench.sink.size() == 8;
            for(auto const& a : bench.answers(first)) {
                all = all && a.ok() && a.parityOk && a.data == bench.port.dpidr;
            }
            good[first][delay] = all;
        }
    }
    SamplePoint best{};
    for(unsigned first = 0; first <= swdLastAckSample; ++first) {
        unsigned run = 0;
        for(unsigned delay = 0; delay <= 32; ++delay) {
            if(delay < 32 && good[first][delay]) {
                ++run;
                continue;
            }
            if(run > best.width || (run == best.width && run != 0 && delay - run < best.lowest)) {
                best = {delay - run + (run - 1) / 2, first, run, delay - run};
            }
            run = 0;
        }
    }
    if(best.width == 0) { return std::nullopt; }
    return best;
}

template<unsigned Low,
         unsigned High>
void testShape(char const* shape) {
    using B                   = Bench<Low, High>;
    constexpr unsigned period = B::period;
    static_assert(B::Driver::cyclesPerBit == period && B::Sampler::cyclesPerSample == period);

    std::optional<unsigned> lowestBefore{};
    std::optional<unsigned> firstBefore{};
    for(unsigned roundTrip = 0; roundTrip <= B::Driver::maxRoundTripCycles + 1; ++roundTrip) {
        // ---- a round trip longer than the turnaround: the target still holds a read's last bit when the host takes
        //      the line back. The limit is exact.
        if(roundTrip > B::Driver::maxRoundTripCycles) {
            auto const point = train<Low, High>(roundTrip, shape);
            if(!point) { continue; }
            B late{roundTrip};
            late.sampleDelay(point->delay);
            late.wakeUp();
            late.read(request(false, true, 0x0));
            late.read(request(false, true, 0x0));
            static_cast<void>(late.run());
            check(late.contention != 0,
                  "one cycle past the longest round trip both ends drive the line",
                  shape,
                  roundTrip);
            continue;
        }
        // ---- the sample point
        auto const point = train<Low, High>(roundTrip, shape);
        check(point.has_value(), "some sampler delay reads a DPIDR", shape, roundTrip);
        if(!point) { continue; }
        // The target holds a bit for a whole period, so a whole period of delays reads it. (A run cut at delay 0 or 31
        // is narrower; another place of the ACK in the samples has the whole of it.)
        check(point->width == period,
              "the delays that read right are a clock period wide",
              shape,
              roundTrip);
        // one cycle more round trip moves the window one cycle (or one period back and the ACK one sample on)
        if(lowestBefore && firstBefore && *firstBefore == point->first) {
            check(point->lowest == *lowestBefore + 1U,
                  "the window follows the round trip cycle for cycle",
                  shape,
                  roundTrip);
        }
        lowestBefore = point->lowest;
        firstBefore  = point->first;

        // ---- one attach and everything a host does behind it, at that sample point
        B bench{roundTrip};
        bench.sampleDelay(point->delay);
        bench.wakeUp();
        bench.read(request(false, true, 0x0));               // DPIDR: leaves the reset state
        bench.write(request(false, false, 0x0), abortAll);   // ABORT
        bench.write(request(false, false, 0x4), ctrlStatWanted);
        bench.read(request(false, true, 0x4));
        check(bench.run(), "the attach comes to rest", shape, roundTrip);
        check(bench.port.wakeUps == 1 && bench.port.lineResets == 1 && !bench.port.locked(),
              "the dormant wake-up and its line reset are taken",
              shape,
              roundTrip);
        auto attach = bench.answers(point->first);
        check(attach.size() == 4 && attach[0].ok() && attach[0].parityOk
                && attach[0].data == bench.port.dpidr,
              "DPIDR behind the wake-up",
              shape,
              roundTrip);
        check(attach.size() == 4 && attach[1].ok() && attach[2].ok() && attach[3].ok()
                && attach[3].parityOk && attach[3].data == ctrlStatUp,
              "overrun detection and the power-up requests are in CTRL/STAT",
              shape,
              roundTrip);
        check(bench.port.orunDetect, "ORUNDETECT set in the port", shape, roundTrip);
        check(((bench.block.levels >> B::clockPin) & 1U) != 0
                && ((bench.block.dirs >> B::dataPin) & 1U) != 0,
              "at rest the clock is high and the host drives the line",
              shape,
              roundTrip);

        // ---- the wire of one read and one write
        bench.clearTrace();
        bench.read(request(false, true, 0x4));
        check(bench.run(), "a read comes to rest", shape, roundTrip);
        {
            bool shapeOk = bench.falls.size() == swdTransferPeriods
                        && bench.rises.size() == swdTransferPeriods;
            for(unsigned k = 0; shapeOk && k < swdTransferPeriods; ++k) {
                shapeOk
                  = bench.rises[k] == bench.falls[k] + Low
                 && (k + 1 == swdTransferPeriods || bench.falls[k + 1] == bench.rises[k] + High);
            }
            check(shapeOk,
                  "a read: 46 periods, each Low cycles low and High cycles high",
                  shape,
                  roundTrip);
            bool atFalls = true;
            for(auto const change : bench.hostChanges) {
                bool found
                  = change > bench.rises.back();   // taking the line back after the last period
                for(unsigned k = 0; !found && k < 9 && k < bench.falls.size(); ++k) {
                    found = change == bench.falls[k];
                }
                atFalls = atFalls && found;
            }
            check(atFalls,
                  "a read: the host's bits change at falling edges of periods 1..9 only",
                  shape,
                  roundTrip);
            check(bench.released.size() == 1 && bench.falls.size() > 8
                    && bench.released[0] == bench.falls[8],
                  "a read: the line is released at the falling edge of period 9",
                  shape,
                  roundTrip);
            check(bench.taken.size() == 1 && !bench.rises.empty()
                    && bench.taken[0] > bench.rises.back(),
                  "a read: the line is taken back after the rising edge of period 46",
                  shape,
                  roundTrip);
        }
        bench.clearTrace();
        bench.write(request(false, false, 0x8),
                    0xA5A5'5A5AU);   // SELECT: its bank is 0xA here, set again below
        check(bench.run(), "a write comes to rest", shape, roundTrip);
        {
            bool shapeOk = bench.falls.size() == swdTransferPeriods
                        && bench.rises.size() == swdTransferPeriods;
            for(unsigned k = 0; shapeOk && k < swdTransferPeriods; ++k) {
                shapeOk = bench.rises[k] == bench.falls[k] + Low;
                // period 13's high phase is longer by the four cycles that branch, keep the parity, fetch the data
                // word and take the line
                unsigned const high = k == 12 ? High + 4U : High;
                shapeOk
                  = shapeOk
                 && (k + 1 == swdTransferPeriods || bench.falls[k + 1] == bench.rises[k] + high);
            }
            check(shapeOk,
                  "a write: 46 periods, the clock resting 4 cycles longer once, before the data",
                  shape,
                  roundTrip);
            check(bench.released.size() == 1 && bench.falls.size() > 13
                    && bench.released[0] == bench.falls[8] && bench.taken.size() == 1
                    && bench.taken[0] > bench.rises[12] && bench.taken[0] <= bench.falls[13],
                  "a write: released at period 9, taken back in the high phase of period 13",
                  shape,
                  roundTrip);
            check(bench.port.select == 0xA5A5'5A5AU,
                  "a write: all 32 bits and the parity arrive",
                  shape,
                  roundTrip);
        }

        // ---- a burst through the MEM-AP: write a block, read it back (posted reads, B4.2.2)
        constexpr unsigned words = 96;
        bench.clearTrace();
        bench.write(request(false, false, 0x8),
                    bench.port.apBase + 0xD00U);         // SELECT: the bank of CSW, TAR, DRW
        bench.write(request(true, false, 0x0), 0x12U);   // CSW: AddrInc single, 32 bits
        bench.write(request(true, false, 0x4), bench.port.memoryBase);   // TAR
        for(unsigned i = 0; i < words; ++i) {
            bench.write(request(true, false, 0xC), 0x9E37'79B9U * (i + 1U));   // DRW
        }
        bench.write(request(true, false, 0x4), bench.port.memoryBase);
        for(unsigned i = 0; i < words; ++i) { bench.read(request(true, true, 0xC)); }
        bench.read(request(false, true, 0xC));   // RDBUFF: the last word
        bench.read(request(false, true, 0x4));   // CTRL/STAT: nothing sticky
        check(bench.run(), "the block burst comes to rest", shape, roundTrip);
        {
            auto const all = bench.answers(point->first);
            bool       ok  = all.size() == 2U * words + 6U;
            for(auto const& a : all) { ok = ok && a.ok(); }
            check(ok, "every transfer of the burst is acknowledged OK", shape, roundTrip);
            bool data = ok;
            for(unsigned i = 0; data && i < words; ++i) {
                auto const& a
                  = all[words + 4U + i + 1U];   // posted: word i comes with the next read
                data = a.parityOk && a.data == 0x9E37'79B9U * (i + 1U)
                    && bench.port.memory[i] == 0x9E37'79B9U * (i + 1U);
            }
            check(data, "the block reads back as written, parity right", shape, roundTrip);
            check(ok && all.back().data == ctrlStatUp,
                  "no sticky flag after the burst",
                  shape,
                  roundTrip);
        }

        // ---- a busy target: WAIT, the sticky overrun, FAULT for the rest; ABORT, idle cycles, the replay
        bench.clearTrace();
        bench.port.apBusyEdges = 60;   // an AP access is not over when the next request is in
        bench.write(request(true, false, 0x4), bench.port.memoryBase);
        bench.read(request(true, true, 0xC));
        bench.read(request(true, true, 0xC));
        bench.read(request(false, true, 0xC));
        check(bench.run(), "the burst into a busy target comes to rest", shape, roundTrip);
        {
            auto const all = bench.answers(point->first);
            using Kvasir::Swd::Detail::Ack;
            check(all.size() == 4 && all[0].ok()
                    && all[1].ack == static_cast<std::uint8_t>(Ack::wait)
                    && all[2].ack == static_cast<std::uint8_t>(Ack::fault)
                    && all[3].ack == static_cast<std::uint8_t>(Ack::fault),
                  "a busy target: OK, WAIT, then FAULT",
                  shape,
                  roundTrip);
            check(bench.port.stickyOrun && !bench.port.locked() && bench.port.protocolErrors == 0,
                  "a busy target: the sticky overrun is set and the port still in step",
                  shape,
                  roundTrip);
        }
        bench.clearTrace();
        bench.write(request(false, false, 0x0), 1U << 4U);   // ABORT.ORUNERRCLR
        bench.idle(66);
        bench.read(request(true, true, 0xC));
        bench.idle(66);
        bench.read(request(true, true, 0xC));
        bench.idle(66);
        bench.read(request(false, true, 0xC));
        check(bench.run(), "the replay comes to rest", shape, roundTrip);
        {
            auto const all = bench.answers(point->first);
            bool       ok  = all.size() == 4;
            for(auto const& a : all) { ok = ok && a.ok(); }
            check(ok && all[2].data == bench.port.memory[0] && all[3].data == bench.port.memory[1]
                    && all[2].parityOk && all[3].parityOk,
                  "the replay with idle cycles reads the two words the first try did not",
                  shape,
                  roundTrip);
        }
        bench.port.apBusyEdges = 0;
        check(bench.contention == 0,
              "host and target never drive the line together",
              shape,
              roundTrip);
        check(!bench.block.machines[B::samplerSm].rxStall,
              "no sample lost: the RX FIFO never stalled",
              shape,
              roundTrip);
        check(bench.port.protocolErrors == 0 && bench.port.wdataErrors == 0,
              "the port saw no protocol error and no write parity error",
              shape,
              roundTrip);

        if(roundTrip != 0) { continue; }

        // ---- why overrun detection comes first: without it a WAIT has no data phase, and the data of the write
        //      the host sends anyway is taken for requests (B4.2.3)
        {
            B bare{roundTrip};
            bare.sampleDelay(point->delay);
            bare.wakeUp();
            bare.read(request(false, true, 0x0));
            bare.write(request(false, false, 0x0), abortAll);
            bare.port.apBusyEdges = 60;
            bare.write(request(true, false, 0x4), 0);   // an AP write: the port is busy behind it
            bare.write(request(true, false, 0xC),
                       0xFFFF'FFFFU);   // WAIT, no data phase - and 33 ones follow
            check(bare.run(),
                  "the burst without overrun detection comes to rest",
                  shape,
                  roundTrip);
            check(bare.port.waits == 1 && bare.port.protocolErrors == 1 && bare.port.locked(),
                  "without overrun detection a WAIT on a write ends in a protocol error",
                  shape,
                  roundTrip);
            bare.clearTrace();
            bare.port.apBusyEdges = 0;
            bare.lineReset();
            bare.read(request(false, true, 0x0));
            check(bare.run(), "the line reset comes to rest", shape, roundTrip);
            auto const again = bare.answers(point->first);
            check(again.size() == 1 && again[0].ok() && again[0].data == bare.port.dpidr
                    && !bare.port.locked(),
                  "a line reset and a DPIDR read bring the port back",
                  shape,
                  roundTrip);
        }

        // ---- an RX FIFO nobody empties: the stall is flagged
        {
            B stuck{roundTrip};
            stuck.sampleDelay(point->delay);
            stuck.wakeUp();
            stuck.drainEvery = 0;
            for(unsigned i = 0; i < 4; ++i) { stuck.read(request(false, true, 0x0)); }
            static_cast<void>(stuck.run());
            check(stuck.block.machines[B::samplerSm].rxStall,
                  "samples nobody takes: the sampler's RX stall flag is set",
                  shape,
                  roundTrip);
        }

        // ---- what a transfer costs
        {
            constexpr unsigned count = 512;
            B                  fast{roundTrip};
            fast.sampleDelay(point->delay);
            fast.wakeUp();
            fast.read(request(false, true, 0x0));
            check(fast.run(), "the attach comes to rest", shape, roundTrip);
            fast.clearTrace();
            for(unsigned i = 0; i < count; ++i) { fast.read(request(false, true, 0x4)); }
            check(fast.run(), "512 reads come to rest", shape, roundTrip);
            std::uint64_t const readCycles
              = fast.falls.size() == std::size_t{count} * swdTransferPeriods
                ? (fast.falls[(count - 1U) * swdTransferPeriods] - fast.falls[0]) / (count - 1U)
                : 0;
            fast.clearTrace();
            for(unsigned i = 0; i < count; ++i) { fast.write(request(false, false, 0x8), i); }
            check(fast.run(), "512 writes come to rest", shape, roundTrip);
            std::uint64_t const writeCycles
              = fast.falls.size() == std::size_t{count} * swdTransferPeriods
                ? (fast.falls[(count - 1U) * swdTransferPeriods] - fast.falls[0]) / (count - 1U)
                : 0;
            // the records' own cycles and the two the hand-over to the sampler takes; with a delay the sampler is
            // not back in time for, the driver waits for it - still in step
            check(readCycles >= swdTransferPeriods * period + B::Driver::readOverhead + 2U
                    && readCycles
                         <= swdTransferPeriods * period + B::Driver::readOverhead + 2U + period,
                  "a read costs its 46 periods, the record's overhead and the hand-over",
                  shape,
                  roundTrip);
            check(writeCycles >= swdTransferPeriods * period + B::Driver::writeOverhead + 2U
                    && writeCycles
                         <= swdTransferPeriods * period + B::Driver::writeOverhead + 2U + period,
                  "a write costs its 46 periods, the record's overhead and the hand-over",
                  shape,
                  roundTrip);
            std::printf(
              "  %s: sample delay %2u (ACK at sample %u, %u delays wide); a read %3llu cycles, a "
              "write "
              "%3llu: at 150 MHz %7.0f reads/s = %.2f MB/s, SWCLK %.1f MHz\n",
              shape,
              point->delay,
              point->first,
              point->width,
              static_cast<unsigned long long>(readCycles),
              static_cast<unsigned long long>(writeCycles),
              readCycles != 0 ? 150e6 / static_cast<double>(readCycles) : 0.0,
              readCycles != 0 ? 4.0 * 150e6 / static_cast<double>(readCycles) / 1e6 : 0.0,
              150.0 / static_cast<double>(period));
        }
    }
}

// ---- the driver of a data phase after an OK only (SwdAfterOkDriverProgram) -------------------------------------
static_assert(SwdDriverProgram<2,
                               1>::instructions.size()
                  <= Kvasir::Swd::Detail::SwdAfterOkDriverProgram<2,
                                                                  1>::instructions.size()
                && Kvasir::Swd::Detail::SwdAfterOkDriverProgram<2,
                                                                1>::instructions.size()
                       + SwdSamplerProgram<3>::instructions.size()
                     <= 32,
              "the second driver and the sampler in one PIO block");
static_assert(Kvasir::Swd::Detail::SwdAfterOkDriverProgram<2,
                                                           1>::instructions[1]
                  == SwdDriverProgram<2,
                                      1>::instructions[1]
                && Kvasir::Swd::Detail::SwdAfterOkDriverProgram<2,
                                                                1>::wrap
                     == SwdDriverProgram<2,
                                         1>::wrap
                && Kvasir::Swd::Detail::SwdAfterOkDriverProgram<2,
                                                                1>::wrapTarget
                     == SwdDriverProgram<2,
                                         1>::wrapTarget,
              "the word the resting driver runs and the wrap are the first driver's");

// The sampler's point for the second driver: the trained cycle, `stretchCycles` later.
template<unsigned Low,
         unsigned High>
std::optional<SamplePoint> afterOkPoint(SamplePoint const& p) {
    using A                   = Kvasir::Swd::Detail::SwdAfterOkDriverProgram<Low, High>;
    constexpr unsigned period = Low + High;
    unsigned const     at     = p.delay + p.first * period + A::stretchCycles;
    unsigned const     first  = std::min(at / period, swdLastAckSample);
    if(at - first * period > SwdSamplerProgram<period>::maxSampleDelay) { return std::nullopt; }
    return SamplePoint{at - first * period, first, p.width, p.lowest};
}

constexpr std::uint32_t powerUpOnly  = (1U << 28U) | (1U << 30U);   // CTRL/STAT without ORUNDETECT
constexpr std::uint32_t powerUpAcked = (3U << 28U) | (3U << 30U);
constexpr std::uint32_t stickyErrBit = 1U << 5U;   // CTRL/STAT.STICKYERR (B2.2.3)
constexpr std::uint32_t stkErrClrBit = 1U << 2U;   // ABORT.STKERRCLR (B2.2.1)
constexpr unsigned      shortPeriods = Kvasir::Swd::Detail::swdShortTransferPeriods;

template<unsigned Low,
         unsigned High>
void testAfterOk(char const* shape,
                 bool        everyPoint) {
    using B = Bench<Low, High>;
    using A = typename B::AfterOk;
    using Kvasir::Swd::Detail::Ack;
    constexpr unsigned period = B::period;
    static_assert(A::ackSampleCycles
                    > (period - 1) + A::maxRoundTripCycles + Kvasir::Swd::Detail::swdAnswerLag,
                  "the ACK is taken behind the latest cycle a sample point can be trained at");
    static_assert(A::stretchCycles == A::ackSampleCycles + 3 - High);

    auto const isAck
      = [](SwdTest::Answer const& a, Ack ack) { return a.ack == static_cast<std::uint8_t>(ack); };

    // every round trip the first driver works at (behind it a read's last turnaround collides: testShape); that the
    // ACK is taken behind the window's slack as well is measured in swd_phy_core_test ("where the window lies")
    unsigned unreached = 0;
    for(unsigned roundTrip = 0; roundTrip <= A::maxRoundTripCycles; ++roundTrip) {
        auto const trained = train<Low, High>(roundTrip, shape);
        check(trained.has_value(), "a sample point for the first driver", shape, roundTrip);
        if(!trained) { continue; }
        auto const point = afterOkPoint<Low, High>(*trained);
        if(!point) {
            ++unreached;
            continue;
        }
        B b{roundTrip};
        b.pullUpCycles
          = period;   // a released line nobody drives reads high: every slip is a protocol error
        b.loadDriver(true);
        b.sampleDelay(point->delay);

        // ---- an attach that leaves overrun detection off, as a CMSIS-DAP host's does
        b.wakeUp();
        b.read(request(false, true, 0x0));
        b.write(request(false, false, 0x0), abortAll);
        b.write(request(false, false, 0x4), powerUpOnly);
        b.read(request(false, true, 0x4));
        check(b.run(), "second driver: the attach comes to rest", shape, roundTrip);
        {
            auto const all = b.answers(point->first);
            check(all.size() == 4 && all[0].ok() && all[0].parityOk && all[0].data == b.port.dpidr
                    && all[1].ok() && all[2].ok() && all[3].ok() && all[3].parityOk
                    && all[3].data == powerUpAcked && !b.port.orunDetect,
                  "second driver: DPIDR, CTRL/STAT without ORUNDETECT, read back",
                  shape,
                  roundTrip);
        }

        // ---- the wire of an OK read and an OK write: 46 periods, the turnaround's high phase held for the ACK
        b.clearTrace();
        b.read(request(false, true, 0x4));
        check(b.run(), "second driver: a read comes to rest", shape, roundTrip);
        {
            bool shapeOk
              = b.falls.size() == swdTransferPeriods && b.rises.size() == swdTransferPeriods;
            for(unsigned k = 0; shapeOk && k < swdTransferPeriods; ++k) {
                unsigned const high = k == 8 ? High + A::stretchCycles : High;
                shapeOk             = b.rises[k] == b.falls[k] + Low
                                   && (k + 1 == swdTransferPeriods || b.falls[k + 1] == b.rises[k] + high);
            }
            check(shapeOk,
                  "second driver, an OK read: 46 periods, period 9's high phase longer by the rest",
                  shape,
                  roundTrip);
            check(b.released.size() == 1 && b.taken.size() == 1 && b.released[0] == b.falls[8]
                    && b.taken[0] > b.rises.back(),
                  "second driver, an OK read: released at period 9, taken back behind period 46",
                  shape,
                  roundTrip);
            auto const a = b.answers(point->first);
            check(a.size() == 1 && a[0].ok() && a[0].parityOk && a[0].data == powerUpAcked,
                  "second driver, an OK read: its data, behind the rest",
                  shape,
                  roundTrip);
        }
        b.clearTrace();
        b.write(request(false, false, 0x8), 0x5A5A'A5A5U);   // SELECT
        check(b.run(), "second driver: a write comes to rest", shape, roundTrip);
        {
            bool shapeOk
              = b.falls.size() == swdTransferPeriods && b.rises.size() == swdTransferPeriods;
            for(unsigned k = 0; shapeOk && k < swdTransferPeriods; ++k) {
                // the rest; and period 13 one cycle longer than the first driver's (the jump to the data's pull)
                unsigned const high = k == 8 ? High + A::stretchCycles : k == 12 ? High + 5U : High;
                shapeOk             = b.rises[k] == b.falls[k] + Low
                                   && (k + 1 == swdTransferPeriods || b.falls[k + 1] == b.rises[k] + high);
            }
            check(shapeOk,
                  "second driver, an OK write: 46 periods, the rest, period 13's high phase 5 "
                  "cycles longer",
                  shape,
                  roundTrip);
            check(b.port.select == 0x5A5A'A5A5U && b.answers(point->first).size() == 1
                    && b.answers(point->first)[0].ok(),
                  "second driver, an OK write: acknowledged, all 32 bits and the parity arrive",
                  shape,
                  roundTrip);
        }
        b.write(request(false, false, 0x8), b.port.apBase + 0xD00U);   // the MEM-AP's bank
        b.write(request(true, false, 0x0), 0x12U);                     // CSW
        check(b.run(), "second driver: SELECT and CSW", shape, roundTrip);

        // ---- WAIT: 13 periods, no data phase, for a read and a write; the port stays in step
        b.port.apBusyEdges = 200;
        b.write(request(true, false, 0x4), b.port.memoryBase);   // TAR: busy behind it
        check(b.run(), "second driver: an AP write the port is busy behind", shape, roundTrip);
        auto const shortOk = [&](char const* what) {
            bool const periods = b.falls.size() == shortPeriods && b.rises.size() == shortPeriods;
            bool const back
              = b.taken.size() == 1 && !b.rises.empty() && b.taken[0] > b.rises.back();
            check(periods && back, what, shape, roundTrip);
        };
        b.clearTrace();
        b.read(request(true, true, 0xC));   // DRW
        check(b.run(), "second driver: a WAIT read comes to rest", shape, roundTrip);
        shortOk("second driver, WAIT to a read: 13 periods, the host drives again behind the last");
        check(b.answers(point->first).size() == 1 && isAck(b.answers(point->first)[0], Ack::wait),
              "second driver: the read's ACK is WAIT",
              shape,
              roundTrip);
        b.clearTrace();
        auto const before = b.port.memory[0];
        b.write(request(true, false, 0xC), 0xFFFF'FFFFU);   // DRW: 33 ones that must not go out
        check(b.run(), "second driver: a WAIT write comes to rest", shape, roundTrip);
        shortOk(
          "second driver, WAIT to a write: 13 periods, the data word taken from the FIFO, not "
          "driven");
        check(b.answers(point->first).size() == 1 && isAck(b.answers(point->first)[0], Ack::wait)
                && b.port.memory[0] == before,
              "second driver: the write's ACK is WAIT, the write not carried out",
              shape,
              roundTrip);
        check(!b.port.locked() && b.port.protocolErrors == 0 && b.port.waits == 2
                && !b.port.stickyOrun,
              "second driver: two WAITs and the port in step, no sticky overrun",
              shape,
              roundTrip);
        b.clearTrace();
        b.idle(220);
        b.port.apBusyEdges = 0;              // the access the retry starts is over at once
        b.read(request(true, true, 0xC));    // DRW: posted
        b.read(request(false, true, 0xC));   // RDBUFF
        b.read(request(false, true, 0x4));   // CTRL/STAT
        check(b.run(), "second driver: the retry comes to rest", shape, roundTrip);
        {
            auto const all = b.answers(point->first);
            check(all.size() == 3 && all[0].ok() && all[1].ok() && all[1].parityOk
                    && all[1].data == b.port.memory[0] && all[2].ok()
                    && all[2].data == powerUpAcked,
                  "second driver: the retry behind idle cycles reads the word, nothing sticky",
                  shape,
                  roundTrip);
        }

        // ---- FAULT: the same for a read and a write
        b.port.stickyErr = true;
        b.clearTrace();
        b.read(request(true, true, 0x0));   // CSW
        check(b.run(), "second driver: a FAULT read comes to rest", shape, roundTrip);
        shortOk("second driver, FAULT to a read: 13 periods");
        check(b.answers(point->first).size() == 1 && isAck(b.answers(point->first)[0], Ack::fault),
              "second driver: the read's ACK is FAULT",
              shape,
              roundTrip);
        b.clearTrace();
        b.write(request(true, false, 0x0), 0xFFFF'FFFFU);
        check(b.run(), "second driver: a FAULT write comes to rest", shape, roundTrip);
        shortOk("second driver, FAULT to a write: 13 periods");
        check(b.answers(point->first).size() == 1 && isAck(b.answers(point->first)[0], Ack::fault)
                && b.port.csw == 0x12U,
              "second driver: the write's ACK is FAULT, CSW as it was",
              shape,
              roundTrip);
        b.clearTrace();
        b.read(request(false, true, 0x4));                   // CTRL/STAT: STICKYERR
        b.write(request(false, false, 0x0), stkErrClrBit);   // ABORT.STKERRCLR
        b.read(request(true, true, 0x0));                    // CSW
        b.read(request(false, true, 0xC));                   // RDBUFF
        check(b.run(), "second driver: the recovery comes to rest", shape, roundTrip);
        {
            auto const all = b.answers(point->first);
            check(all.size() == 4 && all[0].ok() && all[0].data == (powerUpAcked | stickyErrBit)
                    && all[1].ok() && all[2].ok() && all[3].ok() && all[3].data == 0x12U,
                  "second driver: STICKYERR read, cleared by ABORT, CSW read again",
                  shape,
                  roundTrip);
        }
        check(!b.port.locked() && b.port.protocolErrors == 0 && b.port.faults == 2
                && b.port.wdataErrors == 0,
              "second driver: two FAULTs and the port in step",
              shape,
              roundTrip);
        check(b.contention == 0,
              "second driver: host and target never drive together",
              shape,
              roundTrip);
        check(!b.block.machines[B::samplerSm].rxStall,
              "second driver: no sample lost",
              shape,
              roundTrip);

        // ---- the first driver back in its place: the ORUNDETECT path as before
        b.loadDriver(false);
        b.sampleDelay(trained->delay);
        b.clearTrace();
        b.write(request(false, false, 0x4), ctrlStatWanted);
        b.read(request(false, true, 0x4));
        check(b.run(), "the first driver again: comes to rest", shape, roundTrip);
        {
            auto const all = b.answers(trained->first);
            check(all.size() == 2 && all[1].ok() && all[1].data == ctrlStatUp
                    && b.falls.size() == 2 * swdTransferPeriods,
                  "the first driver again: overrun detection on, 46 periods a transfer",
                  shape,
                  roundTrip);
        }

        if(roundTrip != 0) { continue; }

        // ---- why: the first driver without overrun detection clocks a FAULT read's data phase - 33 released
        //      periods, which the pull-up makes a start bit and a request of ones (B4.2.5)
        {
            B bare{roundTrip};
            bare.pullUpCycles = period;
            bare.sampleDelay(trained->delay);
            bare.wakeUp();
            bare.read(request(false, true, 0x0));
            bare.write(request(false, false, 0x0), abortAll);
            bare.write(request(false, false, 0x4), powerUpOnly);
            check(bare.run(),
                  "the first driver, overrun detection off: attached",
                  shape,
                  roundTrip);
            bare.port.stickyErr = true;
            bare.read(request(true, true, 0x0));
            check(bare.run(), "the first driver: a FAULT read comes to rest", shape, roundTrip);
            check(
              bare.port.faults == 1 && bare.port.protocolErrors == 1 && bare.port.locked(),
              "the first driver without overrun detection: a FAULT read ends in a protocol error",
              shape,
              roundTrip);
        }

        // ---- what a transfer costs
        {
            constexpr unsigned count = 256;
            b.loadDriver(true);
            b.sampleDelay(point->delay);
            b.clearTrace();
            for(unsigned i = 0; i < count; ++i) { b.read(request(false, true, 0x4)); }
            check(b.run(), "second driver: 256 reads come to rest", shape, roundTrip);
            std::uint64_t const readCycles
              = b.falls.size() == std::size_t{count} * swdTransferPeriods
                ? (b.falls[(count - 1U) * swdTransferPeriods] - b.falls[0]) / (count - 1U)
                : 0;
            check(readCycles
                      >= swdTransferPeriods * period + A::stretchCycles + A::readOverhead + 2U
                    && readCycles <= swdTransferPeriods * period + A::stretchCycles
                                       + A::readOverhead + 2U + period,
                  "second driver: a read costs its 46 periods, the rest, the record's overhead and "
                  "the hand-over",
                  shape,
                  roundTrip);
            std::printf(
              "  %s, second driver: ACK taken %u cycles behind the turnaround's rising edge, a "
              "rest of %u cycles; a read %3llu cycles\n",
              shape,
              A::ackSampleCycles,
              A::stretchCycles,
              static_cast<unsigned long long>(readCycles));
        }
    }
    check(!everyPoint || unreached == 0,
          "second driver: the sampler reaches the moved point of every trained one",
          shape,
          unreached);
}

// `jmp pin` through the same two-flop synchroniser as `in pins` (RP2350 datasheet 11.5.6.3: INPUT_SYNC_BYPASS is per
// GPIO for the whole block): bypassed it sees the pad of the cycle it runs, otherwise the pad of two cycles before.
void testJmpPinSync() {
    constexpr unsigned pin = 5;
    for(bool const bypass : {true, false}) {
        PioSim::Block block{};
        block.memory[0]    = static_cast<std::uint16_t>((6U << 5U) | 2U);   // jmp pin 2
        block.memory[1]    = 0;                                             // jmp 0
        block.memory[2]    = 2;                                             // jmp 2
        auto& sm           = block.machines[0];
        sm.enabled         = true;
        sm.jmpPin          = pin;
        sm.inputSyncBypass = bypass;
        block.step(1U << pin);
        bool const first = sm.pc == 2;
        block.step(1U << pin);
        block.step(1U << pin);
        check(first == bypass,
              "jmp pin reads the pad of its own cycle only with the synchroniser bypassed",
              bypass ? "jmp pin, bypassed" : "jmp pin, synchronised",
              0);
        check(sm.pc == 2,
              "jmp pin sees the pad two cycles later through the synchroniser",
              bypass ? "jmp pin, bypassed" : "jmp pin, synchronised",
              0);
    }
}

// decodeReadRun(): a run's samples in one loop say what decode() says of each transfer - the words when every one is
// OK, and "not all" for an ACK that is not OK or a parity that is wrong at any place, for every place the ACK's first
// bit can have.
void testDecodeReadRun() {
    using namespace Kvasir::Swd::Detail;
    constexpr std::size_t count = 1000;
    std::uint32_t         seed  = 0x1234'5678U;
    auto const            next  = [&] {
        seed = (seed * 1664525U) + 1013904223U;
        return seed;
    };
    // a transfer's two words: the ACK at sample `first`, then the data and its parity bit; anything in the samples
    // around them and in the second word's bits that are no samples
    auto const put = [&](std::vector<std::uint32_t>& words,
                         std::size_t                 i,
                         unsigned                    first,
                         std::uint8_t                ack,
                         std::uint32_t               data,
                         bool                        parity) {
        std::uint64_t all = (std::uint64_t{next()} << 32U) | next();
        all &= ~(((std::uint64_t{1} << 36U) - 1U) << first);
        all |= (std::uint64_t{ack} | (std::uint64_t{data} << 3U)
                | (std::uint64_t{parity ? 1U : 0U} << 35U))
            << first;
        all &= (std::uint64_t{1} << swdTransferSamples) - 1U;
        words[2 * i]       = static_cast<std::uint32_t>(all);
        words[(2 * i) + 1] = (static_cast<std::uint32_t>(all >> 32U) << (64U - swdTransferSamples))
                           | (next() & ((1U << (64U - swdTransferSamples)) - 1U));
    };
    auto const firstBad = [](std::vector<std::uint32_t> const& words, unsigned first) {
        for(std::size_t i = 0; i != count; ++i) {
            auto const a = decode(samples(words[2 * i], words[(2 * i) + 1]), first);
            if(a.ack != 1 || !a.parityOk) { return i; }
        }
        return count;
    };
    for(unsigned first = 0; first <= swdLastAckSample; ++first) {
        std::vector<std::uint32_t> words(2 * count);
        std::vector<std::uint32_t> wanted(count);
        for(std::size_t i = 0; i != count; ++i) {
            wanted[i] = i < 4 ? std::array{0U, ~0U, 1U, 0x8000'0000U}[i] : next();
            put(words, i, first, 1, wanted[i], parityBit(wanted[i]));
        }
        std::vector<std::uint32_t> out(count);
        check(firstBad(words, first) == count,
              "decode(): every transfer of the run is OK",
              "run decode",
              first);
        check(decodeReadRun(words, first, out),
              "decodeReadRun(): every transfer OK",
              "run decode",
              first);
        check(out == wanted, "decodeReadRun(): the words decode() gives", "run decode", first);
        check(decodeReadRun(std::span{words}.first(0), first, std::span{out}.first(0)),
              "decodeReadRun(): an empty run is OK",
              "run decode",
              first);
        bool told = true;
        for(std::size_t const at : {std::size_t{0}, std::size_t{1}, std::size_t{499}, count - 1}) {
            for(unsigned kind = 0; kind != 7; ++kind) {
                auto bad = words;
                switch(kind) {
                case 0: put(bad, at, first, 2, wanted[at], parityBit(wanted[at])); break;   // WAIT
                case 1: put(bad, at, first, 4, wanted[at], parityBit(wanted[at])); break;   // FAULT
                case 2:
                    put(bad, at, first, 0, wanted[at], parityBit(wanted[at]));
                    break;   // nothing
                case 3:
                    put(bad, at, first, 7, wanted[at], parityBit(wanted[at]));
                    break;   // nobody
                case 4: put(bad, at, first, 1, wanted[at], !parityBit(wanted[at])); break;
                case 5:
                    put(bad, at, first, 5, wanted[at], parityBit(wanted[at]));
                    break;   // OK's bit and FAULT's
                default:
                    put(bad, at, first, 1, wanted[at] ^ (1U << (at % 32U)), parityBit(wanted[at]));
                    break;
                }
                told = told && firstBad(bad, first) == at && !decodeReadRun(bad, first, out);
                // one transfer shorter it is OK again unless the bad one is inside
                told = told
                    && decodeReadRun(std::span{bad}.first(2 * at), first, std::span{out}.first(at));
            }
        }
        check(told,
              "decodeReadRun(): one ACK or parity wrong anywhere is not all OK",
              "run decode",
              first);
    }
}

// decode() in shifts of 32 bits: every field what the 46 samples as one 64-bit number say, for every place the ACK's
// first bit can have and samples of any value - the ACK's three bits, the 32 data bits across the two words, the parity
// bit in the second word.
void testDecodeIn32Bits() {
    using namespace Kvasir::Swd::Detail;
    std::uint32_t seed = 0x9E37'79B9U;
    auto const    next = [&] {
        seed = (seed * 1664525U) + 1013904223U;
        return seed;
    };
    bool same = true;
    for(unsigned first = 0; first <= swdLastAckSample; ++first) {
        for(unsigned i = 0; i != 4000; ++i) {
            std::uint32_t const low  = i == 0 ? 0U : (i == 1 ? ~0U : next());
            std::uint32_t const rest = i == 0 ? 0U : (i == 1 ? ~0U : next());
            std::uint64_t const all  = samples(low, rest);
            auto const          a    = decode(all, first);
            auto const          data = static_cast<std::uint32_t>(all >> (first + 3U));
            same = same && a.ack == static_cast<std::uint8_t>((all >> first) & 7U) && a.data == data
                && a.parityOk == ((((all >> (first + 35U)) & 1U) != 0) == parityBit(data));
        }
    }
    check(same,
          "decode(): ACK, data and parity as the 64 bits say, at every first sample",
          "decode",
          0);
}

}   // namespace

// SwdBurstBudget (PioSwdLink::budget): a word's share rounded up once where the divider is set, against the bound it
// replaced - the whole product in 64 bits, cast down, and a tick - at every divider up to 1 024 and some to the most a
// clock divider holds, every burst length the Phy makes, three tick lengths and three clock shapes: never below it,
// at most a tick a word above, and the divider kept with it.
template<typename Duration>
void testBurstBudgetIn(char const* ticks) {
    using namespace Kvasir::Swd::Detail;
    bool     below = false;
    bool     far   = false;
    bool     kept  = true;
    unsigned cases = 0;
    for(std::chrono::nanoseconds const cycleTime :
        {std::chrono::nanoseconds{5}, std::chrono::nanoseconds{7}, std::chrono::nanoseconds{8}})
    {
        for(unsigned const cyclesPerBit : {3U, 4U, 10U}) {
            auto const one = [&](std::uint16_t divider) {
                auto const budget = SwdBurstBudget<Duration>::at(cycleTime, cyclesPerBit, divider);
                kept              = kept && budget.divider() == divider;
                for(std::size_t words = 1; words <= 256; ++words) {
                    std::uint64_t const cycles
                      = std::uint64_t{words} * (swdTransferPeriods + 6U) * cyclesPerBit * divider;
                    auto const old = std::chrono::duration_cast<Duration>(
                                       (cycleTime * static_cast<std::int64_t>(2U * cycles))
                                       + std::chrono::microseconds{200})
                                   + Duration{1};
                    auto const now = budget.of(words);
                    below          = below || now < old;
                    far = far || now - old > Duration{static_cast<typename Duration::rep>(words)};
                    ++cases;
                }
            };
            for(unsigned divider = 1; divider <= 1024; ++divider) {
                one(static_cast<std::uint16_t>(divider));
            }
            for(std::uint16_t const divider :
                {std::uint16_t{4096}, std::uint16_t{32768}, std::uint16_t{65535}})
            {
                one(divider);
            }
        }
    }
    check(!below, "never below the 64-bit bound", ticks, 0);
    check(!far, "at most a tick a word above it", ticks, 0);
    check(kept, "the divider kept with it", ticks, 0);
    check(cases == 3U * 3U * 1027U * 256U, "every case", ticks, 0);
}

static void testBurstBudget() {
    testBurstBudgetIn<std::chrono::microseconds>("burst budget in us");
    testBurstBudgetIn<std::chrono::nanoseconds>("burst budget in ns");
    testBurstBudgetIn<std::chrono::duration<std::int64_t, std::ratio<1, 150'000'000>>>(
      "burst budget in 150 MHz ticks");
}

int main() {
    testJmpPinSync();
    testDecodeReadRun();
    testDecodeIn32Bits();
    testBurstBudget();
    testShape<2, 1>("2 low + 1 high");
    testShape<1, 2>("1 low + 2 high");
    testShape<2, 2>("2 low + 2 high");
    testShape<3, 3>("3 low + 3 high");
    testShape<5, 5>("5 low + 5 high");
    testAfterOk<2, 1>("2 low + 1 high", true);
    testAfterOk<1, 2>("1 low + 2 high", true);
    testAfterOk<2, 2>("2 low + 2 high", true);
    testAfterOk<3, 3>("3 low + 3 high", true);
    testAfterOk<5, 5>("5 low + 5 high", false);
    if(failures != 0) {
        std::printf("swd_program_test: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("swd_program_test: ok\n");
    return 0;
}
