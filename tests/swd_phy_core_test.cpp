// The Serial Wire Debug host's Phy core (pio/SwdPhyCore.hpp), on the host.
//
// The core's Link here is the bench of swd_program_test.cpp (SwdBench.hpp): the two PIO programs cycle by cycle against
// a debug port that sees only the two pins, a chosen round trip behind the clock edge. On top of the core run the layers
// that use a Phy on a board - kvasir_devices' debug port (kvasir/Swd/Dap.hpp) and memory access port (MemAp.hpp) - so
// what is checked is what a probe does, for several clock shapes and every round trip the programs allow:
//   - an attach out of the dormant state: the wake-up and the line reset through drive(), and the first DPIDR read,
//     in front of which the core finds its sample point by itself - a run of cycles a clock period wide, inside the
//     window a target can answer in, whose place the core has from the two programs and which is measured here;
//   - identification registers whose bits, and the request's own in front of them, read as an answer at another
//     place: the sample point is the answer's all the same;
//   - words written to and read from the target's memory in runs, the data and both parities right, nobody driving
//     against the other, no sample lost;
//   - runs longer than a burst (a core with room for 8 transfers);
//   - a target that is busy: the run stops at the WAIT, the layers above slow the clock, the core finds the sample
//     point of the slower clock, and the run is made again;
//   - a line nothing answers on (it keeps the request's last bit, high, as a pulled-up line does): no sample point
//     is taken from the request's own bits, the attach says so;
//   - a Link that fails a burst (samples lost, a timeout): passed up as it is, nothing invented.
// And the training alone on a wire written out bit by bit (WireLink): which of two places that read right is the
// answer's, an eye whose edge reads wrong now and then, the first and the last cycle of the window, a wrong parity,
// reads that differ, a burst that fails in the middle.
#include "PioSim.hpp"
#include "SwdBench.hpp"
#include "SwdTargetModel.hpp"
#include "kvasir/Swd/Dap.hpp"
#include "kvasir/Swd/MemAp.hpp"
#include "kvasir/Swd/Phy.hpp"
#include "pio/SwdPhyCore.hpp"
#include "pio/SwdProgram.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <expected>
#include <optional>
#include <span>

namespace {

using Kvasir::Swd::PhyFault;
using Kvasir::Swd::Detail::SwdPhyCore;

// The second driver exists where its point is in reach at every clock: a core without it is a Phy, not a
// DataPhasePhy.
using CoreBench21 = SwdTest::Bench<2, 1>;
static_assert(Kvasir::Swd::Detail::swdAfterOkReaches<CoreBench21::Driver,
                                                     CoreBench21::Sampler,
                                                     Kvasir::Swd::Detail::SwdAfterOkShape<2,
                                                                                          1>>
                && Kvasir::Swd::Detail::swdAfterOkReaches<SwdTest::Bench<1,
                                                                         2>::Driver,
                                                          SwdTest::Bench<1,
                                                                         2>::Sampler,
                                                          Kvasir::Swd::Detail::SwdAfterOkShape<1,
                                                                                               2>>
                && Kvasir::Swd::Detail::swdAfterOkReaches<SwdTest::Bench<3,
                                                                         3>::Driver,
                                                          SwdTest::Bench<3,
                                                                         3>::Sampler,
                                                          Kvasir::Swd::Detail::SwdAfterOkShape<3,
                                                                                               3>>
                && !Kvasir::Swd::Detail::swdAfterOkReaches<SwdTest::Bench<5,
                                                                          5>::Driver,
                                                           SwdTest::Bench<5,
                                                                          5>::Sampler,
                                                           Kvasir::Swd::Detail::SwdAfterOkShape<5,
                                                                                                5>>,
              "2+1 to 3+3 cycles a bit have the second driver; 5+5 not (its moved point lies past "
              "the sampler's "
              "31 cycles of delay)");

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

// The core's Link on the bench: a burst is the records into the driver's FIFO, the simulation until both machines
// rest, and the sampler's words. A slower clock is a round trip of fewer cycles, and a busy time of fewer clock edges.
template<unsigned Low, unsigned High>
struct SimLink {
    using B = SwdTest::Bench<Low, High>;

    B&                      bench;
    unsigned                slowerSteps{};   // steps slower() can take
    unsigned                stepsTaken{};
    std::optional<PhyFault> fault{};   // what the next burst fails with
    unsigned                bursts{};
    unsigned                delaysSet{};
    unsigned                wordsWritten{};

    std::expected<void,
                  PhyFault>
    run(std::span<std::uint32_t const> records,
        std::span<std::uint32_t>       samples) {
        for(auto const w : records) { bench.source.push_back(w); }
        return finish(samples);
    }

    std::expected<void,
                  PhyFault>
    repeat(std::uint32_t            record,
           std::size_t              count,
           std::span<std::uint32_t> samples) {
        bench.source.insert(bench.source.end(), count, record);
        return finish(samples);
    }

    void sampleDelay(unsigned delay) {
        bench.sampleDelay(delay);
        ++delaysSet;
    }

    // the word as it is, relocated by the core: what the chip's INSTR_MEM gets
    void driverWord(unsigned      index,
                    std::uint16_t word) {
        bench.block.memory[B::driverAt + index] = word;
        ++wordsWritten;
    }

    bool slower() {
        if(stepsTaken == slowerSteps) { return false; }
        ++stepsTaken;
        bench.roundTrip /= 2;
        bench.port.apBusyEdges /= 2;
        return true;
    }

    std::expected<void,
                  PhyFault>
    finish(std::span<std::uint32_t> samples) {
        ++bursts;
        bench.sink.clear();
        if(fault) {
            auto const f = *fault;
            fault.reset();
            bench.source.clear();
            return std::unexpected{f};
        }
        if(!bench.run()) { return std::unexpected{PhyFault::timeout}; }
        if(bench.block.machines[B::samplerSm].rxStall || bench.sink.size() != samples.size()) {
            return std::unexpected{PhyFault::samplesLost};
        }
        std::ranges::copy(bench.sink, samples.begin());
        return {};
    }
};

// A wire by the cycle instead of the simulated block: the answer to a DPIDR read whose first bit can be sampled from
// cycle `answerAt` on, each bit for a clock period (sample k of a transfer is taken at cycle delay + k periods); in
// front of it the line reads high. The answer is an OK, the value 1 and its parity, then the released line: with that
// value it reads as a whole answer three periods late too (its bits 0 to 2 are an OK's, and the parity of what
// follows fits) - the place a training must not take. `flickers`: cycles at which a burst's second read samples the
// wrong level, as at the edge of an eye.
template<unsigned Period>
struct WireLink {
    unsigned              answerAt{};
    bool                  parityRight{true};
    std::array<bool, 512> flickers{};
    unsigned              delay{};
    unsigned              bursts{};
    unsigned              failAt{~0U};   // the burst, counted from 0, that fails

    [[nodiscard]] bool level(unsigned cycle,
                             bool     second) const {
        if(cycle < answerAt) { return true; }
        auto const bit = (cycle - answerAt) / Period;
        // ACK: bit 0 set (OK); RDATA 1: bit 3; its parity: bit 35; behind it the line is let go
        bool const value = bit == 0 || bit == 3 || (bit == 35 && parityRight) || bit > 35;
        return value != (second && cycle < flickers.size() && flickers[cycle]);
    }

    static std::expected<void,
                         PhyFault>
    run(std::span<std::uint32_t const>,
        std::span<std::uint32_t>) {
        return {};
    }

    std::expected<void,
                  PhyFault>
    repeat(std::uint32_t,
           std::size_t              count,
           std::span<std::uint32_t> samples) {
        if(bursts++ == failAt) { return std::unexpected{PhyFault::timeout}; }
        for(std::size_t i = 0; i != count; ++i) {
            std::uint64_t all = 0;
            for(unsigned k = 0; k != Kvasir::Swd::Detail::swdTransferSamples; ++k) {
                if(level(delay + k * Period, i == 1)) { all |= std::uint64_t{1} << k; }
            }
            samples[2 * i]     = static_cast<std::uint32_t>(all);
            samples[2 * i + 1] = static_cast<std::uint32_t>(all >> 32U)
                              << (64U - Kvasir::Swd::Detail::swdTransferSamples);
        }
        return {};
    }

    void sampleDelay(unsigned d) { delay = d; }

    static void driverWord(unsigned,
                           std::uint16_t) {}

    static bool slower() { return false; }
};

// words with every bit used and both parities
constexpr std::uint32_t pattern(std::size_t i) {
    return static_cast<std::uint32_t>(i + 1U) * 0x9E37'79B9U ^ static_cast<std::uint32_t>(i);
}

template<unsigned Low, unsigned High, std::size_t MaxRun>
struct Stack {
    using B    = SwdTest::Bench<Low, High>;
    using Link = SimLink<Low, High>;
    using Core
      = SwdPhyCore<typename B::Driver, typename B::AfterOk, typename B::Sampler, Link, MaxRun>;
    using Dap = Kvasir::Swd::Dap<Core>;

    B                       bench;
    Link                    link{bench};
    Core                    core{link, B::driverAt, {}};
    Dap                     dap{core};
    Kvasir::Swd::MemAp<Dap> memory{dap, bench.port.apBase};

    explicit Stack(unsigned roundTrip) : bench{roundTrip} {}

    [[nodiscard]] bool wireClean() const {
        return bench.contention == 0 && !bench.block.machines[B::samplerSm].rxStall
            && bench.port.protocolErrors == 0 && bench.port.wdataErrors == 0;
    }

    // `count` words written to the start of the target's memory and read back: whether both ends hold them
    bool memoryRoundTrip(std::size_t count) {
        std::array<std::uint32_t, 200> out{};
        std::array<std::uint32_t, 200> in{};
        for(std::size_t i = 0; i != count; ++i) { out[i] = pattern(i); }
        auto const written = std::span{out}.first(count);
        auto const read    = std::span{in}.first(count);
        if(!memory.write(bench.port.memoryBase, written)) { return false; }
        if(!std::ranges::equal(written, std::span{bench.port.memory}.first(count))) {
            return false;
        }
        if(!memory.read(bench.port.memoryBase, read)) { return false; }
        return std::ranges::equal(written, read);
    }
};

static_assert(Kvasir::Swd::DataPhasePhy<Stack<2,
                                              1,
                                              8>::Core>,
              "a core with the second driver can leave out the data phase of a WAIT or FAULT");
static_assert(Kvasir::Swd::Phy<SwdPhyCore<CoreBench21::Driver,
                                          void,
                                          CoreBench21::Sampler,
                                          SimLink<2,
                                                  1>,
                                          8>>
                && !Kvasir::Swd::DataPhasePhy<SwdPhyCore<CoreBench21::Driver,
                                                         void,
                                                         CoreBench21::Sampler,
                                                         SimLink<2,
                                                                 1>,
                                                         8>>,
              "one without it is a Phy only");

template<unsigned Low,
         unsigned High>
void testShape(char const* shape) {
    using B                   = SwdTest::Bench<Low, High>;
    constexpr unsigned period = B::period;

    for(unsigned roundTrip = 0; roundTrip <= B::Driver::maxRoundTripCycles; ++roundTrip) {
        // ---- attach, the sample point, memory
        {
            Stack<Low, High, 256> s{roundTrip};
            auto const            id = s.dap.attach(true);
            check(id.has_value() && *id == s.bench.port.dpidr,
                  "the debug port is attached out of the dormant state, DPIDR read",
                  shape,
                  roundTrip);
            check(s.bench.port.wakeUps == 1 && s.bench.port.orunDetect,
                  "one wake-up; overrun detection is on",
                  shape,
                  roundTrip);
            check(s.core.trained() && s.core.trainings() == 1,
                  "the first DPIDR read found the sample point, once",
                  shape,
                  roundTrip);
            using Core       = typename Stack<Low, High, 256>::Core;
            auto const point = s.core.samplePoint();
            check(point.width == period,
                  "the cycles that read right are a clock period wide",
                  shape,
                  roundTrip);
            check(point.delay + point.first * period == point.from + (point.width - 1) / 2,
                  "the sample point is the middle of them",
                  shape,
                  roundTrip);
            check(point.first == Kvasir::Swd::Detail::swdLastAckSample || point.delay < period,
                  "reached with the least delay",
                  shape,
                  roundTrip);
            auto const window = s.core.sampleWindow();
            check(window && window->cyclesPerBit == period && window->width == point.width
                    && static_cast<unsigned>(window->delay) + Core::ackEdge
                         == point.delay + point.first * period,
                  "told as the cycles behind the edge the target drives at, and their width",
                  shape,
                  roundTrip);
            check(window && window->margin() == (period - 1) / 2 && !window->narrow(),
                  "a whole period's eye: good cycles on both sides, not narrow",
                  shape,
                  roundTrip);
            check(point.from >= Core::ackEdge
                    && point.from + point.width - 1 <= Core::ackEdge + (period - 1)
                                                         + B::Driver::maxRoundTripCycles
                                                         + Core::answerLag,
                  "they lie where a target can answer, the window's slack unused",
                  shape,
                  roundTrip);
            check(s.memoryRoundTrip(200),
                  "200 words written and read back: the target's memory and the host's agree",
                  shape,
                  roundTrip);
            check(
              s.wireClean(),
              "nobody drives against the other, no sample is lost, no request or parity is refused",
              shape,
              roundTrip);
            auto const& counters = s.dap.counters();
            check(counters.waits == 0 && counters.parityErrors == 0 && counters.noAnswers == 0
                    && counters.reattaches == 0 && counters.slowerSteps == 0,
                  "and the debug port layer met nothing to recover from",
                  shape,
                  roundTrip);
            check(s.core.trainings() == 1,
                  "nothing trained again: no line sequence, no clock step",
                  shape,
                  roundTrip);
        }
        // ---- runs longer than a burst
        {
            Stack<Low, High, 8> s{roundTrip};
            auto const          id     = s.dap.attach(true);
            auto const          bursts = s.link.bursts;
            check(id.has_value() && s.memoryRoundTrip(100),
                  "a core with room for 8 transfers: 100 words written and read back",
                  shape,
                  roundTrip);
            // a write is one run of 100, a read one of 100 or 101: at least 13 bursts each
            check(s.link.bursts - bursts >= 26, "in bursts of at most 8", shape, roundTrip);
            check(s.wireClean(), "the wire is clean across the bursts", shape, roundTrip);
        }
        // ---- a busy target: a WAIT in a run, a slower clock, the sample point of that clock
        {
            Stack<Low, High, 256> s{roundTrip};
            s.link.slowerSteps = 4;
            auto const id      = s.dap.attach(true);
            // busy for longer than a transfer after every access: the second transfer of a run meets it
            s.bench.port.apBusyEdges = 60;
            check(id.has_value() && s.memoryRoundTrip(64),
                  "a target busy for 60 clock edges an access: 64 words written and read back",
                  shape,
                  roundTrip);
            check(s.bench.port.waits != 0 && s.dap.counters().waits != 0,
                  "it answered WAIT, and the debug port layer saw it",
                  shape,
                  roundTrip);
            check(s.link.stepsTaken != 0 && s.dap.counters().slowerSteps == s.link.stepsTaken,
                  "the clock was slowed",
                  shape,
                  roundTrip);
            check(s.core.trainings() == 1 + s.link.stepsTaken && s.core.trained(),
                  "and the sample point found again at each step",
                  shape,
                  roundTrip);
            check(s.core.samplePoint().width == period,
                  "a period wide at the slower clock too",
                  shape,
                  roundTrip);
            check(s.bench.contention == 0 && s.bench.port.protocolErrors == 0
                    && s.bench.port.wdataErrors == 0,
                  "the wire stays clean through the WAITs",
                  shape,
                  roundTrip);
        }
    }

    // ---- where the window lies: what the core has of the two programs, measured on the block
    {
        using Core = typename Stack<Low, High, 256>::Core;
        Stack<Low, High, 256> s{0};
        auto const            id = s.dap.attach(true);
        check(id.has_value(), "attached", shape, 0);
        s.bench.clearTrace();
        s.bench.sampleDelay(0);
        s.bench.read(Kvasir::Swd::Detail::request(false, true, 0x0));
        auto const&   sampler = s.bench.block.machines[B::samplerSm];
        std::uint64_t sampled = 0;
        for(unsigned n = 0; n != 4096; ++n) {
            s.bench.cycle();
            if(sampled == 0 && sampler.isrCount == 1) { sampled = s.bench.block.cycle; }
            if(s.bench.atRest()) { break; }
        }
        check(sampled != 0 && s.bench.falls.size() >= 9 && s.bench.rises.size() >= 9,
              "a read of DPIDR at delay 0: its first sample and its clock edges seen",
              shape,
              0);
        if(sampled != 0 && s.bench.falls.size() >= 9 && s.bench.rises.size() >= 9) {
            if(s.bench.falls[0] - sampled != Core::firstSampleBeforeFall
               || s.bench.rises[8] - sampled != Core::ackEdge)
            {
                std::printf(
                  "    first sample %lld cycles in front of the first falling edge (the core: %u), "
                  "the "
                  "ninth rising edge %lld behind the sample (the core: %u)\n",
                  static_cast<long long>(s.bench.falls[0]) - static_cast<long long>(sampled),
                  Core::firstSampleBeforeFall,
                  static_cast<long long>(s.bench.rises[8]) - static_cast<long long>(sampled),
                  Core::ackEdge);
            }
            check(
              s.bench.falls[0] - sampled == Core::firstSampleBeforeFall,
              "the first sample lies in front of the first falling clock edge as the core has it",
              shape,
              0);
            check(s.bench.rises[8] - sampled == Core::ackEdge,
                  "and the turnaround's rising edge behind that sample as the core has it",
                  shape,
                  0);
        }
        s.bench.sampleDelay(s.core.samplePoint().delay);
    }
    // ---- where the second driver takes the ACK: behind the last cycle of the window, measured on the block
    {
        using Core = typename Stack<Low, High, 256>::Core;
        using A    = typename B::AfterOk;
        Stack<Low, High, 256> s{0};
        auto const            id = s.dap.attach(true);
        check(id.has_value() && s.core.dataPhase(Kvasir::Swd::DataPhase::afterOk),
              "attached; the data phase after an OK only",
              shape,
              0);
        std::array<Kvasir::Swd::Transfer, 1> const status{
          Kvasir::Swd::Transfer{Kvasir::Swd::request(Kvasir::Swd::Port::debug, true, 0x4), 0}
        };
        std::array<Kvasir::Swd::Answer, 1> answer{};
        check(s.core.transfer(status, answer).has_value() && answer[0].ok()
                && s.link.wordsWritten != 0,
              "a transfer behind it loads the second driver",
              shape,
              0);
        s.bench.afterOk = true;   // its records, which the core made
        s.bench.clearTrace();
        s.bench.sampleDelay(0);
        s.bench.read(Kvasir::Swd::Detail::request(false, true, 0x0));
        auto const&   sampler = s.bench.block.machines[B::samplerSm];
        auto const&   driver  = s.bench.block.machines[B::driverSm];
        std::uint64_t sampled = 0;   // the cycle of the first sample
        std::uint64_t taken   = 0;   // the cycle of the `jmp pin`
        for(unsigned n = 0; n != 4096; ++n) {
            if(taken == 0 && driver.delayLeft == 0 && driver.pc == B::driverAt + A::offset("ack")) {
                taken = s.bench.block.cycle;
            }
            s.bench.cycle();
            if(sampled == 0 && sampler.isrCount == 1) { sampled = s.bench.block.cycle - 1U; }
            if(s.bench.atRest()) { break; }
        }
        check(sampled != 0 && taken > sampled
                && taken - sampled == Core::ackEdge + A::ackSampleCycles,
              "the second driver takes the ACK ackSampleCycles behind the turnaround's rising edge",
              shape,
              0);
        check(taken - sampled > Core::ackUntil,
              "which is behind the last cycle a training takes a sample point at",
              shape,
              0);
        if(sampled != 0 && taken > sampled) {
            std::printf(
              "  %s: the second driver takes the ACK at cycle %llu, the window ends at %u\n",
              shape,
              static_cast<unsigned long long>(taken - sampled),
              Core::ackUntil);
        }
    }

    // ---- the data phase after an OK only: a port with overrun detection off, through the core
    for(unsigned roundTrip = 0; roundTrip <= B::Driver::maxRoundTripCycles; ++roundTrip) {
        using Kvasir::Swd::Ack;
        using Kvasir::Swd::DataPhase;
        using Kvasir::Swd::Port;
        using Kvasir::Swd::request;
        using Kvasir::Swd::Transfer;
        using Answers = std::array<Kvasir::Swd::Answer, 8>;
        Stack<Low, High, 256> s{roundTrip};
        s.bench.pullUpCycles
          = period;   // a released line reads high: a data phase too many is a protocol error
        auto const id = s.dap.attach(true);
        check(id.has_value() && s.core.dataPhase() == DataPhase::always,
              "afterOk: attached with the first driver",
              shape,
              roundTrip);
        check(s.core.dataPhase(DataPhase::afterOk) && s.core.dataPhase() == DataPhase::afterOk,
              "afterOk: switched",
              shape,
              roundTrip);
        auto const bank = s.bench.port.apBase + 0xD00U;   // CSW, TAR, DRW
        auto const run  = [&](std::span<Transfer const> list, Answers& answers) {
            return s.core.transfer(list, std::span{answers}.first(list.size())).has_value();
        };
        Answers                       a{};
        std::array<Transfer, 4> const setup{
          Transfer{ request(Port::debug, false, 0x4),
                   (1U << 28U) | (1U << 30U)               }, // CTRL/STAT: no ORUNDETECT
          Transfer{ request(Port::debug, false, 0x8),  bank}, // SELECT
          Transfer{request(Port::access, false, 0x0), 0x12U}, // CSW
          Transfer{ request(Port::debug,  true, 0x4),     0}
        };
        check(run(setup, a) && a[0].ok() && a[1].ok() && a[2].ok() && a[3].ok()
                && a[3].data == ((3U << 28U) | (3U << 30U)) && !s.bench.port.orunDetect,
              "afterOk: overrun detection off, the MEM-AP's bank, CSW",
              shape,
              roundTrip);
        bool programOk = true;
        for(unsigned i = 0; i != B::AfterOk::instructions.size(); ++i) {
            auto word = B::AfterOk::instructions[i];
            if((word >> 13U) == 0) {
                word = static_cast<std::uint16_t>((word & 0xFFE0U)
                                                  | (((word & 0x1FU) + B::driverAt) & 0x1FU));
            }
            programOk = programOk && s.bench.block.memory[B::driverAt + i] == word;
        }
        check(programOk,
              "afterOk: the second driver in the first's place, its jumps relocated",
              shape,
              roundTrip);

        // WAIT to a read and a write in one list: no data phase, the port in step, what follows carried out
        s.bench.port.apBusyEdges             = 200;
        auto const                    before = s.bench.port.memory[0];
        std::array<Transfer, 4> const busy{
          Transfer{request(Port::access, false, 0x4),
                   s.bench.port.memoryBase             }, // TAR: busy behind it
          Transfer{request(Port::access,  true, 0xC), 0}, // DRW: WAIT
          Transfer{request(Port::access, false, 0xC),
                   0xFFFF'FFFFU                        }, // DRW: WAIT, 33 ones not sent
          Transfer{ request(Port::debug,  true, 0x4), 0}  // CTRL/STAT: never WAIT
        };
        check(run(busy, a) && a[0].ok() && a[1].is(Ack::wait) && a[2].is(Ack::wait) && a[3].ok()
                && a[3].data == ((3U << 28U) | (3U << 30U)),
              "afterOk: OK, WAIT, WAIT, then CTRL/STAT with nothing sticky",
              shape,
              roundTrip);
        check(!s.bench.port.locked() && s.bench.port.protocolErrors == 0
                && s.bench.port.memory[0] == before,
              "afterOk: the port in step, the WAITed write not carried out",
              shape,
              roundTrip);
        std::array<std::uint32_t, 8> const idle{};
        check(s.core.drive(idle, 220).has_value(), "afterOk: idle cycles", shape, roundTrip);
        s.bench.port.apBusyEdges = 0;
        std::array<Transfer, 2> const retry{
          Transfer{request(Port::access, true, 0xC), 0}, // DRW, posted
          Transfer{ request(Port::debug, true, 0xC), 0}  // RDBUFF
        };
        check(run(retry, a) && a[0].ok() && a[1].ok() && a[1].parityOk
                && a[1].data == s.bench.port.memory[0],
              "afterOk: the retry reads the word",
              shape,
              roundTrip);

        // FAULT to a read and a write, the sticky flag cleared, the access again
        s.bench.port.stickyErr = true;
        std::array<Transfer, 5> const faulty{
          Transfer{request(Port::access,  true, 0x0),            0}, // CSW: FAULT
          Transfer{request(Port::access, false, 0x0), 0xFFFF'FFFFU}, // CSW: FAULT
          Transfer{ request(Port::debug,  true, 0x4),            0}, // CTRL/STAT: STICKYERR
          Transfer{ request(Port::debug, false, 0x0),     1U << 2U}, // ABORT.STKERRCLR
          Transfer{request(Port::access,  true, 0x0),            0}  // CSW
        };
        check(run(faulty, a) && a[0].is(Ack::fault) && a[1].is(Ack::fault) && a[2].ok()
                && (a[2].data & (1U << 5U)) != 0 && a[3].ok() && a[4].ok()
                && s.bench.port.csw == 0x12U,
              "afterOk: FAULT, FAULT, STICKYERR read and cleared, the access again",
              shape,
              roundTrip);
        check(s.wireClean() && !s.bench.port.locked() && s.bench.port.waits == 2
                && s.bench.port.faults == 2,
              "afterOk: two WAITs, two FAULTs, the wire clean",
              shape,
              roundTrip);

        // a line reset: the training runs on the first driver, the second is back behind it
        auto const                         trainings = s.core.trainings();
        std::array<std::uint32_t, 2> const reset{0xFFFF'FFFFU, 0x0007'FFFFU};
        std::array<Transfer, 1> const      dpidr{
          Transfer{request(Port::debug, true, 0x0), 0}
        };
        check(s.core.drive(reset, 53).has_value() && !s.core.trained() && run(dpidr, a) && a[0].ok()
                && a[0].data == s.bench.port.dpidr,
              "afterOk: a line reset and DPIDR",
              shape,
              roundTrip);
        check(s.core.trained() && s.core.trainings() == trainings + 1
                && s.core.dataPhase() == DataPhase::afterOk
                && s.core.activeSamplePoint().delay
                     == Stack<Low, High, 256>::Core::afterOkPointOf(s.core.samplePoint()).delay,
              "afterOk: trained again, on the first driver, and the second's point behind it",
              shape,
              roundTrip);
        programOk = true;
        for(unsigned i = 0; i != B::AfterOk::instructions.size(); ++i) {
            auto word = B::AfterOk::instructions[i];
            if((word >> 13U) == 0) {
                word = static_cast<std::uint16_t>((word & 0xFFE0U)
                                                  | (((word & 0x1FU) + B::driverAt) & 0x1FU));
            }
            programOk = programOk && s.bench.block.memory[B::driverAt + i] == word;
        }
        check(programOk,
              "afterOk: the second driver back in place after the training",
              shape,
              roundTrip);

        // and back: the first driver, the debug port layer with overrun detection
        check(s.core.dataPhase(DataPhase::always) && s.dap.attach(false).has_value()
                && s.memoryRoundTrip(16),
              "always again: the first driver, attached, memory written and read back",
              shape,
              roundTrip);
        programOk = true;
        for(unsigned i = 0; i != B::Driver::instructions.size(); ++i) {
            auto word = B::Driver::instructions[i];
            if((word >> 13U) == 0) {
                word = static_cast<std::uint16_t>((word & 0xFFE0U)
                                                  | (((word & 0x1FU) + B::driverAt) & 0x1FU));
            }
            programOk = programOk && s.bench.block.memory[B::driverAt + i] == word;
        }
        // (a line reset from a port in step is a request of ones first, which the model counts as a protocol error)
        check(programOk && s.bench.port.orunDetect && !s.bench.port.locked()
                && s.bench.contention == 0 && !s.bench.block.machines[B::samplerSm].rxStall
                && s.bench.port.wdataErrors == 0,
              "always again: the first driver's words, overrun detection on, the wire clean",
              shape,
              roundTrip);
    }

    // ---- identification registers that read as an answer elsewhere
    // Bit 0 is 1 and VERSION 3 in all of them (IHI 0074E B2.2.6; the attach refuses another version). The rest: both
    // parities of the bits the request's own OK takes for data, bits 0..2 = 1, 0, 0 (an OK three periods late), few
    // ones, many.
    for(unsigned roundTrip = 0; roundTrip <= B::Driver::maxRoundTripCycles; ++roundTrip) {
        for(std::uint32_t const dpidr : {0x4C01'3477U,
                                         0x4C01'3471U,
                                         0x0C01'3477U,
                                         0xCC01'3471U,
                                         0x4C01'3479U,
                                         0x0000'3001U,
                                         0xFFFF'3FFFU,
                                         0x5555'3555U,
                                         0xAAAA'3AABU})
        {
            Stack<Low, High, 256> s{roundTrip};
            s.bench.port.dpidr = dpidr;
            auto const id      = s.dap.attach(true);
            if(!id.has_value() || *id != dpidr) {
                std::printf("    DPIDR %08lx read as %08lx\n",
                            static_cast<unsigned long>(dpidr),
                            static_cast<unsigned long>(id.value_or(0)));
            }
            check(id.has_value() && *id == dpidr && s.core.samplePoint().width == period,
                  "another DPIDR: read as it is, from a run a period wide",
                  shape,
                  roundTrip);
            check(s.memoryRoundTrip(8) && s.wireClean(),
                  "and memory read through that sample point",
                  shape,
                  roundTrip);
        }
    }

    // ---- nothing answers: a port left dormant
    {
        Stack<Low, High, 256> s{1};
        auto const            id = s.dap.attach(false);
        check(!id.has_value() && id.error() == Kvasir::Swd::Error::noAnswer,
              "a dormant port without the wake-up: the attach finds no answer",
              shape,
              1);
        check(!s.core.trained() && s.core.trainings() == 0 && s.core.samplePoint().width == 0,
              "and no sample point is taken from a line nobody drives: the request's own bits are "
              "no answer",
              shape,
              1);
        check(!s.core.sampleWindow(), "and no window is told", shape, 1);
        check(s.link.delaysSet != 0, "though every delay was tried", shape, 1);
        check(!s.core.retrain() && s.core.trainings() == 0,
              "nor when it is looked for again",
              shape,
              1);
        // the same stack, woken up: the next attach trains
        auto const again = s.dap.attach(true);
        check(again.has_value() && s.core.trained() && s.memoryRoundTrip(16),
              "the same core on the port woken up: attached, trained, memory read",
              shape,
              1);
    }
    // ---- the Link fails a burst
    for(auto const fault : {PhyFault::samplesLost, PhyFault::timeout}) {
        Stack<Low, High, 256> s{1};
        auto const            id = s.dap.attach(true);
        check(id.has_value(), "attached", shape, 1);
        s.link.fault = fault;
        std::array<std::uint32_t, 4>               out{};
        std::array<std::uint32_t, 4>               words{1, 2, 3, 4};
        std::array<Kvasir::Swd::Transfer, 2> const transfers{
          Kvasir::Swd::Transfer{Kvasir::Swd::request(Kvasir::Swd::Port::debug, true, 0x0), 0},
          Kvasir::Swd::Transfer{Kvasir::Swd::request(Kvasir::Swd::Port::debug, true, 0x4), 0}
        };
        std::array<Kvasir::Swd::Answer, 2> answers{};
        auto const                         a = s.core.transfer(transfers, answers);
        check(!a.has_value() && a.error() == fault, "transfer() passes the fault up", shape, 1);
        s.link.fault = fault;
        auto const r = s.core.read(Kvasir::Swd::request(Kvasir::Swd::Port::debug, true, 0x4), out);
        check(!r.has_value() && r.error() == fault, "read() passes it up", shape, 1);
        s.link.fault = fault;
        auto const w
          = s.core.write(Kvasir::Swd::request(Kvasir::Swd::Port::debug, false, 0x8), words);
        check(!w.has_value() && w.error() == fault, "write() passes it up", shape, 1);
        s.link.fault = fault;
        std::array<std::uint32_t, 1> const idle{};
        auto const                         d = s.core.drive(idle, 8);
        check(!d.has_value() && d.error() == fault, "drive() passes it up", shape, 1);
        // and the next burst is served again
        auto const status = s.core.transfer(transfers, answers);
        check(status.has_value() && answers[0].ok() && answers[0].data == s.bench.port.dpidr,
              "the burst after it runs",
              shape,
              1);
    }
    // ---- idle cycles are no connection's beginning: the sample point stays
    {
        Stack<Low, High, 256>              s{1};
        auto const                         id = s.dap.attach(true);
        std::array<std::uint32_t, 1> const idle{};
        auto const                         d = s.core.drive(idle, 16);
        check(id.has_value() && d.has_value() && s.core.trained(),
              "idle cycles driven: the sample point is still the trained one",
              shape,
              1);
        std::array<std::uint32_t, 2> const reset{0xFFFF'FFFFU, 0x0007'FFFFU};
        auto const                         l = s.core.drive(reset, 53);
        check(l.has_value() && !s.core.trained(),
              "a line reset: the next DPIDR read trains again",
              shape,
              1);
        check(s.dap.readDp(Kvasir::Swd::Dp::dpidr).has_value() && s.core.trained()
                && s.core.trainings() == 2,
              "and does",
              shape,
              1);
    }
    std::printf("  %s: done\n", shape);
}

}   // namespace

// The training on the written-out wire: what it takes for the answer, and what not.
// A list's transfers with idle cycles in front (Transfer::idleBefore): the port sees them in front of that request,
// in the same call of the link, and nowhere else.
template<unsigned Low,
         unsigned High>
void testIdleInAList(char const* shape) {
    using Kvasir::Swd::Port;
    using Kvasir::Swd::request;
    using Kvasir::Swd::Transfer;
    Stack<Low, High, 256> s{0};
    check(s.dap.attach(true).has_value(), "idle in a list: attached", shape, 0);
    auto const              dpidr = request(Port::debug, true, 0x0);
    std::array<Transfer, 5> list{
      Transfer{dpidr, 0},
      Transfer{dpidr, 0},
      Transfer{dpidr, 0},
      Transfer{dpidr, 0},
      Transfer{dpidr, 0}
    };
    list[1].idleBefore = 1;
    list[2].idleBefore = 33;
    list[3].idleBefore = 34;
    std::array<Kvasir::Swd::Answer, 5> answers{};
    auto const                         seen  = s.bench.port.idleBefore.size();
    auto const                         calls = s.link.bursts;
    check(s.core.transfer(list, answers).has_value(), "idle in a list: carried out", shape, 0);
    bool ok = true;
    for(auto const& a : answers) { ok = ok && a.ok() && a.data == s.bench.port.dpidr; }
    check(ok, "idle in a list: every transfer answered, the data right", shape, 0);
    check(s.link.bursts == calls + 1, "idle in a list: one burst of the line", shape, 0);
    auto const& idle = s.bench.port.idleBefore;
    check(idle.size() == seen + 5, "idle in a list: five requests", shape, 0);
    if(idle.size() == seen + 5) {
        // a record is 33 clock periods: what a transfer asks for is given in whole records
        check(idle[seen + 1] >= 33 && idle[seen + 1] < 66,
              "idle in a list: 1 asked for, a record given",
              shape,
              0);
        check(idle[seen + 2] >= 33 && idle[seen + 2] < 66,
              "idle in a list: 33 asked for, a record given",
              shape,
              0);
        check(idle[seen + 3] >= 66 && idle[seen + 3] < 99,
              "idle in a list: 34 asked for, two records given",
              shape,
              0);
        check(idle[seen + 4] < 33, "idle in a list: none asked for, no record given", shape, 0);
    }
}

template<unsigned Low,
         unsigned High>
void testTraining(char const* shape) {
    using B    = SwdTest::Bench<Low, High>;
    using Link = WireLink<Low + High>;
    using Core = SwdPhyCore<typename B::Driver, typename B::AfterOk, typename B::Sampler, Link, 8>;
    static constexpr unsigned period = Core::period;
    static_assert(Core::ackFrom + 4 * period - 1 <= Core::ackUntil,
                  "the answer read three periods late lies inside the window when the answer comes "
                  "at its start");
    // The window in the wire's own terms: "the window's ends" below are asked at what the core calls its ends, and
    // would follow them wherever they went.
    static_assert(Core::ackFrom == Core::ackEdge - Low - 1,
                  "the window begins a cycle in front of the falling edge the host lets go at");
    static_assert(Core::ackUntil
                    == Core::ackEdge + (period - 1) + B::Driver::maxRoundTripCycles
                         + Core::answerLag + 1,
                  "the window ends a cycle behind the last one at which a bit that came the "
                  "longest round trip late is still there");

    struct Rig {
        Link link{};
        Core core{link, B::driverAt, {}};
    };

    auto const pointIs = [](Core const& core, unsigned from, unsigned width) {
        auto const point = core.samplePoint();
        return core.trained() && point.from == from && point.width == width
            && point.delay + point.first * period == from + (width - 1) / 2;
    };

    {   // a clean wire: the answer's period, though the same bits read right three periods behind it as well
        Rig r;
        r.link.answerAt = Core::ackFrom + 1;
        check(r.core.retrain() && pointIs(r.core, Core::ackFrom + 1, period)
                && r.core.trainings() == 1,
              "a written-out wire: the cycles of the answer's first bit, their middle",
              shape,
              0);
        check(r.link.delay == r.core.samplePoint().delay,
              "and the link is left at that delay",
              shape,
              0);

        // a burst that fails while the delays are tried: no new point, and the link back at the one it had
        auto const before = r.core.samplePoint();
        r.link.failAt     = r.link.bursts + (before.delay == 1 ? 2U : 1U);
        check(!r.core.retrain() && !r.core.trained() && r.core.trainings() == 1,
              "a burst that fails in the middle of a training: none found",
              shape,
              0);
        check(r.link.delay == before.delay && r.core.samplePoint().delay == before.delay
                && r.core.samplePoint().from == before.from,
              "the sample point and the link's delay are what they were",
              shape,
              0);
        check(r.core.retrain() && r.core.trained(), "the next training finds it again", shape, 0);
        r.core.untrain();
        check(!r.core.sampleWindow(), "no window told of a clock that is over", shape, 0);
        check(!r.core.trained() && r.core.samplePoint().from == before.from,
              "told that the clock is another: not trained, the point kept until the next read",
              shape,
              0);
    }
    {   // the first cycle of the answer's eye reads wrong in one read: a cycle narrower than the place three periods
        // behind it, which reads clean - the first place is the answer's all the same
        Rig r;
        r.link.answerAt                = Core::ackFrom;
        r.link.flickers[Core::ackFrom] = true;
        check(r.core.retrain() && pointIs(r.core, Core::ackFrom + 1, period - 1),
              "an eye whose first cycle flickers, a clean one three periods behind it: the first "
              "is taken",
              shape,
              0);
    }
    {   // a cycle inside the eye reads wrong: two runs within a period - the wider, of equal ones the first
        Rig r;
        r.link.answerAt                    = Core::ackFrom;
        r.link.flickers[Core::ackFrom + 1] = true;
        auto const from                    = period == 3 ? Core::ackFrom : Core::ackFrom + 2;
        auto const width                   = period == 3 ? 1U : period - 2;
        check(r.core.retrain() && pointIs(r.core, from, width),
              "an eye split by a cycle that flickers: its wider part, of equal parts the first",
              shape,
              0);
        // in front of the edge: an answer that comes before it can is still looked for there
        auto const window = r.core.sampleWindow();
        check(window && window->width == width
                && window->delay
                     == static_cast<int>(from + (width - 1) / 2) - static_cast<int>(Core::ackEdge),
              "its point and width told, in front of the edge a number below 0",
              shape,
              0);
        check(window && window->narrow() == (width < 3),
              "narrow: a cycle beside the point read wrong",
              shape,
              0);
    }
    {   // the window's ends
        Rig first;
        first.link.answerAt = Core::ackFrom - (period - 1);
        check(first.core.retrain() && pointIs(first.core, Core::ackFrom, 1),
              "an answer whose last cycle is the window's first: that cycle",
              shape,
              0);
        Rig last;
        last.link.answerAt = Core::ackUntil;
        check(last.core.retrain() && pointIs(last.core, Core::ackUntil, 1),
              "an answer whose first cycle is the window's last: that cycle",
              shape,
              0);
        Rig late;
        late.link.answerAt = Core::ackUntil + 1;
        check(!late.core.retrain() && !late.core.trained() && late.core.trainings() == 0,
              "an answer a cycle behind the window: none",
              shape,
              0);
    }
    {   // what does not count as a read that came whole
        Rig parity;
        parity.link.answerAt    = Core::ackFrom + 1;
        parity.link.parityRight = false;
        check(!parity.core.retrain() && !parity.core.trained(),
              "an OK with the wrong parity: none",
              shape,
              0);
        // two data bits wrong in the second read: its parity fits, the value is another
        Rig differ;
        differ.link.answerAt = Core::ackFrom + 1;
        for(unsigned bit : {3U + 7U, 3U + 8U}) {
            for(unsigned c = 0; c != period; ++c) {
                differ.link.flickers[differ.link.answerAt + bit * period + c] = true;
            }
        }
        check(!differ.core.retrain() && !differ.core.trained(),
              "reads whose values differ, each with a parity that fits: none",
              shape,
              0);
    }
    std::printf("  %s: the training on a written-out wire: done\n", shape);
}

int main() {
    std::printf("swd_phy_core_test\n");
    testShape<2, 1>("2+1 cycles a bit (50 MHz at 150 MHz)");
    testShape<2, 2>("2+2 cycles a bit (37.5 MHz)");
    testShape<3, 3>("3+3 cycles a bit (25 MHz)");
    testIdleInAList<2, 1>("2+1 cycles a bit");
    testIdleInAList<3, 3>("3+3 cycles a bit");
    testTraining<2, 1>("2+1 cycles a bit");
    testTraining<2, 2>("2+2 cycles a bit");
    testTraining<3, 3>("3+3 cycles a bit");
    if(failures != 0) {
        std::printf("%d FAILURES\n", failures);
        return 1;
    }
    std::printf("ALL OK\n");
    return 0;
}
