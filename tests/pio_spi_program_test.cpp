// PioSpiQueued's program and sample-cycle choice (pio/PioSpiProgram.hpp), on the host.
//
// A board's SPI timing claims are only as good as the program's cycle count, so the program runs here, cycle by cycle,
// on the block simulator (PioSim.hpp: autopull, autopush, side-set, `wait irq rel`, the bypassed input synchroniser)
// against a slave that sees nothing but the pins: an SPI mode 3 device with a CH390's timing (CH390DS1 V1.8, 9.4.1
// Table 9-5: MISO valid 2 .. 6.5 ns after a falling SCK edge (T6), MOSI set up 3 ns before a rising edge (T4) and held
// 2 ns after it (T5), CS falling before the first SCK edge (T2 >= 0) and rising after the last one (T3 >= 0), SCK at
// most 72 MHz (T1); SCK idles high in mode 3 (8.1); a CS window that is no whole number of bytes is an align error
// (5.34, ALNCR)). The board's leads add a delay both ways, folded into the round trip MISO takes as the machine sees
// it. The test drives what the driver does: CS low, the bit count and the frames into the TX FIFO (as the DMA would,
// or the polled path's frames of at most four bytes), the go on the machine's IRQ flag, the RX FIFO emptied, CS high
// after the last byte came. For each clock, cycle count a bit and board delay it checks:
//   - SCK idles high, a transfer has 8 falling and 8 rising edges a byte, one bit every `cyclesPerBit` cycles inside a
//     machine frame, `lowCycles` of them low; T2, T3, T4, T5 at the slave's pins; whole bytes in every CS window;
//   - MOSI changes with the falling edges only; every sample taken while MISO is stable; MSB first both ways: what the
//     slave sent is what the RX FIFO holds, what the TX FIFO held is what the slave took;
//   - no stall flag, the machine back at `idle` with SCK high; a DMA that falls behind (TX or RX) flagged as a stall
//     of that side, the transfer still ending at `idle`;
//   - the sample cycle chosen from the round trip reads every transfer right; at a delay the chooser refuses, no sample
//     cycle of the program reads it right (the refusal is not given too early).
// The program words at four cycles a bit are pinned to those of its first version (its users run them unchanged).
#include "PioSim.hpp"
#include "pio/PioSpiProgram.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <utility>
#include <vector>

namespace {

using Kvasir::SPI::Detail::PioSpiPicoseconds;
using Kvasir::SPI::Detail::PioSpiProgram;
using Kvasir::SPI::Detail::pioSpiSampleLag;
using Kvasir::SPI::Detail::PioSpiShift;
using std::chrono::nanoseconds;

// ---- the words of the first version (four cycles a bit), recorded before the cycle count became a parameter -------
constexpr std::array<std::uint16_t, 10>
  wordsLag5{0x30d0, 0x7020, 0x6101, 0x1144, 0x6001, 0x4001, 0xb042, 0x1044, 0xb142, 0x5001};
constexpr std::array<std::uint16_t, 9>
  wordsLag6{0x30d0, 0x7020, 0x6101, 0x1144, 0x6101, 0x5001, 0x1044, 0xb242, 0x5001};

template<typename P,
         std::size_t N>
constexpr bool sameWords(std::array<std::uint16_t,
                                    N> const& want) {
    if(P::instructions.size() != N) { return false; }
    for(std::size_t i = 0; i < N; ++i) {
        if(P::instructions[i] != want[i]) { return false; }
    }
    return true;
}

static_assert(sameWords<PioSpiProgram<4,
                                      5>>(wordsLag5),
              "four cycles, lag 5: the first version's words");
static_assert(sameWords<PioSpiProgram<4,
                                      6>>(wordsLag6),
              "four cycles, lag 6: the first version's words");
static_assert(PioSpiProgram<4,
                            5>::wrap
                  == 9
                && PioSpiProgram<4,
                                 6>::wrap
                     == 8
                && PioSpiProgram<4,
                                 5>::wrapTarget
                     == 0,
              "the first version's wrap");
static_assert(PioSpiProgram<3,
                            4>::sidesetCount
                  == 1
                && !PioSpiProgram<3,
                                  4>::sidesetOptional,
              "one side-set bit, SCK");
static_assert(PioSpiProgram<3,
                            4>::lowCycles
                  == 1
                && PioSpiProgram<5,
                                 7>::lowCycles
                     == 2
                && PioSpiProgram<6,
                                 8>::lowCycles
                     == 3,
              "SCK low for the shorter half of an odd count");

// ---- the sample-cycle choice ---------------------------------------------------------------------------------------
// window: [longest round trip + 2 ns, shortest + one bit - 2 ns]; the cycle inside it nearest its middle
static_assert(pioSpiSampleLag(250'000'000,
                              4,
                              nanoseconds{14},
                              nanoseconds{18})
                == 6,
              "250 MHz, 4 cycles: 24 ns, the middle of [20, 28]");
static_assert(pioSpiSampleLag(150'000'000,
                              4,
                              nanoseconds{14},
                              nanoseconds{18})
                == 5,
              "150 MHz, 4 cycles: 33.3 ns in [20, 38.7]; 40 ns is past the bit");
static_assert(pioSpiSampleLag(125'000'000,
                              4,
                              nanoseconds{14},
                              nanoseconds{18})
                == 5,
              "125 MHz, 4 cycles: 40 ns in [20, 44]; 48 ns is past it");
static_assert(pioSpiSampleLag(200'000'000,
                              4,
                              nanoseconds{14},
                              nanoseconds{18})
                == 5,
              "200 MHz, 4 cycles: 25 ns nearer the middle of [20, 32] than 30");
static_assert(pioSpiSampleLag(250'000'000,
                              4,
                              nanoseconds{13},
                              nanoseconds{15})
                == 5,
              "a tie goes to the earlier cycle: the window [17, 27] ns has cycles 5 and 6 (20, 24 "
              "ns) 2 ns from its middle");
static_assert(pioSpiSampleLag(250'000'000,
                              4,
                              nanoseconds{4},
                              nanoseconds{8})
                == 0,
              "a round trip this short: the window [10, 18] ns ends before cycle 5 (20 ns)");
static_assert(pioSpiSampleLag(250'000'000,
                              4,
                              nanoseconds{20},
                              nanoseconds{26})
                == 0,
              "a round trip this long: the window [28, 34] ns starts after cycle 6 (24 ns)");
static_assert(pioSpiSampleLag(250'000'000,
                              5,
                              nanoseconds{11},
                              nanoseconds{20})
                == 6,
              "250 MHz, 5 cycles (50 MHz): 24 ns in [22, 29], nearer its middle than 28");
static_assert(pioSpiSampleLag(250'000'000,
                              5,
                              nanoseconds{14},
                              nanoseconds{24})
                == 7,
              "250 MHz, 5 cycles: 28 ns in [26, 32]; 24 ns is before it");
static_assert(pioSpiSampleLag(250'000'000,
                              5,
                              nanoseconds{18},
                              nanoseconds{28})
                == 8,
              "250 MHz, 5 cycles: 32 ns in [30, 36], the last sample cycle of the bit");
static_assert(pioSpiSampleLag(250'000'000,
                              6,
                              nanoseconds{11},
                              nanoseconds{20})
                == 7,
              "250 MHz, 6 cycles (41.7 MHz): 28 ns in [22, 33]");
static_assert(pioSpiSampleLag(150'000'000,
                              3,
                              nanoseconds{11},
                              nanoseconds{20})
                == 4,
              "150 MHz, 3 cycles (50 MHz): the one sample cycle, 26.7 ns in [22, 29]");
static_assert(pioSpiSampleLag(150'000'000,
                              3,
                              nanoseconds{8},
                              nanoseconds{16})
                == 0,
              "150 MHz, 3 cycles: 26.7 ns past [18, 26]");
static_assert(pioSpiSampleLag(150'000'000,
                              2,
                              nanoseconds{11},
                              nanoseconds{20})
                  == 0
                && pioSpiSampleLag(150'000'000,
                                   4,
                                   nanoseconds{20},
                                   nanoseconds{11})
                     == 0,
              "two cycles a bit, or a round trip given the wrong way round: no choice");

// ---- the CH390's SPI timing, mode 3 (CH390DS1 V1.8, 9.4.1, Table 9-5) -----------------------------------------------
constexpr PioSpiPicoseconds misoDelayMin{2'000};   // T6 min
// T6 max is 6.5 ns; a board config states whole nanoseconds, so the bench takes the 7 the config would say - and the
// chooser and the bench then agree on every edge of the window
constexpr PioSpiPicoseconds misoDelayMax{7'000};
constexpr PioSpiPicoseconds mosiSetup{3'000};   // T4
constexpr PioSpiPicoseconds mosiHold{2'000};    // T5
constexpr PioSpiPicoseconds sckPeriodMin{
  13'889};   // T1: 72 MHz at most at VDDIO 3.3 V (typical 50 MHz)
// the machine's own input: what it samples within 2 ns of a change is taken as unknown (the chooser's margin)
constexpr PioSpiPicoseconds inputMargin{2'000};

int failures = 0;

struct Case {
    std::uint64_t clockHz;
    unsigned      cyclesPerBit;
    unsigned      lag;
    nanoseconds   boardDelay;   // the leads and pads, both ways together
};

void check(bool        ok,
           char const* what,
           Case const& c,
           std::size_t bytes) {
    if(!ok) {
        std::printf("  [FAIL] %u MHz, %u cycles a bit, lag %u, board %u ns, %zu byte(s): %s\n",
                    static_cast<unsigned>(c.clockHz / 1'000'000U),
                    c.cyclesPerBit,
                    c.lag,
                    static_cast<unsigned>(c.boardDelay.count()),
                    bytes,
                    what);
        ++failures;
    }
}

// pins: MISO GPIO16, SCK 18, MOSI 19 (any would do)
constexpr unsigned misoPin = 16;
constexpr unsigned sckPin  = 18;
constexpr unsigned mosiPin = 19;
// a machine other than 0 at an offset other than 0: `wait 1 irq 0 rel` waits on flag 1, the jumps are relocated
constexpr unsigned machine = 1;
constexpr unsigned offset  = 3;

/// The slave: its pins and what it saw, cycle by cycle.
struct Slave {
    // the round trip MISO takes as the machine sees it: T6 plus the board's delay
    PioSpiPicoseconds roundTripMin{};
    PioSpiPicoseconds roundTripMax{};
    PioSpiPicoseconds cycle{};

    bool                   selected{};
    std::vector<std::byte> reply;   // shifted out MSB first, one bit a falling edge
    std::vector<std::byte> taken;   // MOSI at the rising edges
    std::size_t            outBit{};
    unsigned               inBits{};
    std::uint8_t           inByte{};

    struct Change {
        std::uint64_t at;   // the cycle of the falling edge's side-set
        bool          level;
    };

    std::deque<Change> pending;   // MISO changes not settled yet
    bool               miso{true};
    bool               misoUnknown{};

    bool          sck{true};
    std::uint64_t lastMosiWrite{};   // the cycle the last `out pins` showed at the pin
    bool          mosiWritten{};
    std::uint64_t lastRise{};
    bool          risePending{};   // a rising edge whose hold time is still open
    std::uint64_t csFellAt{};
    unsigned      risesInWindow{};

    // findings
    bool setupShort{};
    bool holdShort{};
    bool edgeAtCs{};
    bool sckLowAtCs{};
    bool alignError{};
    bool edgeUnselected{};

    void select(std::uint64_t now) {
        if(!sck) { sckLowAtCs = true; }
        selected      = true;
        csFellAt      = now;
        risesInWindow = 0;
    }

    void deselect() {
        if(!sck) { sckLowAtCs = true; }
        if(risesInWindow % 8 != 0) { alignError = true; }
        selected = false;
    }

    /// The pins in cycle `now`: SCK and MOSI as the machine drives them, and whether its `out pins` wrote MOSI.
    void pins(std::uint64_t now,
              bool          sckLevel,
              bool          mosi,
              bool          mosiWrite) {
        if(mosiWrite) {
            if(risePending && (now - lastRise) * cycle < mosiHold) { holdShort = true; }
            risePending   = false;
            lastMosiWrite = now;
            mosiWritten   = true;
        }
        if(sckLevel != sck) {
            if(!selected) { edgeUnselected = true; }
            if(selected && now == csFellAt) { edgeAtCs = true; }
            if(sckLevel) {   // rising: MOSI is taken
                if(mosiWritten && (now - lastMosiWrite) * cycle < mosiSetup) { setupShort = true; }
                lastRise    = now;
                risePending = true;
                ++risesInWindow;
                inByte = static_cast<std::uint8_t>((unsigned{inByte} << 1U) | (mosi ? 1U : 0U));
                if(++inBits == 8) {
                    taken.push_back(static_cast<std::byte>(inByte));
                    inBits = 0;
                }
            } else if(selected) {   // falling: the next bit goes out
                bool const level
                  = outBit < reply.size() * 8
                 && ((std::to_integer<unsigned>(reply[outBit / 8]) >> (7U - outBit % 8U)) & 1U)
                      != 0;
                ++outBit;
                // the round trip counts from the cycle whose side-set made the edge, the cycle before it shows at the
                // pin: as the machine's sample cycles count (and as a board's round trip is measured)
                pending.push_back({now - 1, level});
            }
        }
        sck = sckLevel;
        // MISO at the pad this cycle: a change has settled roundTripMax + margin after its edge, and is unknown from
        // roundTripMin - margin on
        while(!pending.empty() && (now - pending.front().at) * cycle >= roundTripMax + inputMargin)
        {
            miso = pending.front().level;
            pending.pop_front();
        }
        misoUnknown = false;
        for(auto const& p : pending) {
            if((now - p.at) * cycle + inputMargin > roundTripMin) { misoUnknown = true; }
        }
    }
};

struct Run {
    std::vector<std::byte>     rx;
    bool                       unknownSampled{};
    bool                       stalls{};
    bool                       finished{};
    bool                       idleAtEnd{};
    bool                       sckHighAtEnd{};
    std::vector<std::uint64_t> falls;
    std::vector<std::uint64_t> rises;
    std::vector<std::uint64_t> mosiWrites;
    std::vector<std::uint64_t> samples;   // the cycles of `in pins`
};

template<typename P>
struct Bench {
    Case          c;
    PioSim::Block block{};
    Slave         slave{};
    Run           run{};
    std::uint64_t now{};
    bool          sckBefore{true};
    // a DMA that falls behind: no frame fed once `txHoldAt` of them went in, or the RX FIFO left unread once `rxHoldAt`
    // replies came, for `holdCycles` cycles from then
    static constexpr std::uint64_t never = ~std::uint64_t{0};
    std::size_t                    txHoldAt{~std::size_t{0}};
    std::size_t                    rxHoldAt{~std::size_t{0}};
    std::uint64_t                  holdCycles{};
    std::uint64_t                  txHeldSince{never};
    std::uint64_t                  rxHeldSince{never};

    explicit Bench(Case const& cs) : c{cs} {
        PioSim::load<P>(block, machine, offset);
        auto& sm           = block.machines[machine];
        sm.sidesetBase     = sckPin;
        sm.outBase         = mosiPin;
        sm.outCount        = 1;
        sm.inBase          = misoPin;
        sm.outRight        = PioSpiShift::outShiftRight;
        sm.inRight         = PioSpiShift::inShiftRight;
        sm.autoPull        = PioSpiShift::autopull;
        sm.pullThreshold   = PioSpiShift::pullThreshold;
        sm.autoPush        = PioSpiShift::autopush;
        sm.pushThreshold   = PioSpiShift::pushThreshold;
        sm.inputSyncBypass = true;   // PioSpiQueued bypasses MISO's synchroniser
        sm.enabled         = true;
        block.levels       = 1U << sckPin;   // pinsInitialHigh: SCK
        slave.cycle        = PioSpiPicoseconds{1'000'000'000'000ULL / c.clockHz};
        slave.roundTripMin = misoDelayMin + PioSpiPicoseconds{c.boardDelay};
        slave.roundTripMax = misoDelayMax + PioSpiPicoseconds{c.boardDelay};
    }

    PioSim::Machine& sm() { return block.machines[machine]; }

    /// Whether a late DMA holds back now: for holdCycles cycles from the first time `reached` held.
    bool held(bool           reached,
              std::uint64_t& since) {
        if(reached && since == never) { since = now; }
        return since != never && now - since < holdCycles;
    }

    /// One cycle: the pins to the slave, the slave's MISO to the block, what the machine executed recorded.
    void step() {
        auto&          m     = sm();
        bool const     sck   = ((block.levels >> sckPin) & 1U) != 0;
        bool const     mosi  = ((block.levels >> mosiPin) & 1U) != 0;
        bool const     fresh = m.delayLeft == 0;
        unsigned const word  = block.memory[m.pc];
        unsigned const op    = (word >> 13U) & 7U;
        unsigned const dest  = (word >> 5U) & 7U;
        if(sck != sckBefore) { (sck ? run.rises : run.falls).push_back(now); }
        sckBefore = sck;
        slave.pins(now, sck, mosi, !run.mosiWrites.empty() && run.mosiWrites.back() + 1 == now);
        block.step(slave.miso ? 1U << misoPin : 0U);
        if(fresh && !m.stalledNow) {
            if(op == 2 && dest == 0) {
                run.samples.push_back(now);
                if(slave.misoUnknown) { run.unknownSampled = true; }
            }
            if(op == 3 && dest == 0) { run.mosiWrites.push_back(now); }
        }
        if(!held(run.rx.size() >= rxHoldAt, rxHeldSince)) {
            while(!m.rx.empty()) { run.rx.push_back(static_cast<std::byte>(m.rx.pop() & 0xFFU)); }
        }
        ++now;
    }

    void go() {
        block.irq = static_cast<std::uint8_t>(block.irq | (1U << machine));   // IRQ_FORCE bit<sm>
    }

    static std::uint32_t frameWord(std::byte b) {
        return std::to_integer<std::uint32_t>(b) * 0x01010101U;
    }

    /// A DMA transfer: the count, the frames as the FIFO takes them, the go once the FIFO is full.
    void dma(std::vector<std::byte> const& tx) {
        auto& m = sm();
        m.tx.push(static_cast<std::uint32_t>(tx.size() * 8 - 1));
        std::size_t fed  = 0;
        auto const  feed = [&] {
            while(fed < tx.size() && !m.tx.full() && !held(fed >= txHoldAt, txHeldSince)) {
                m.tx.push(frameWord(tx[fed++]));
            }
        };
        feed();
        step();
        feed();
        go();
        std::size_t const want = run.rx.size() + tx.size();
        for(std::uint64_t spins = 0;
            run.rx.size() < want && spins < 200U * tx.size() * c.cyclesPerBit;
            ++spins)
        {
            feed();
            step();
        }
    }

    /// The polled path: machine frames of at most four bytes, the count taken before the frames go in, each frame's
    /// replies popped before the next count.
    void polled(std::vector<std::byte> const& tx) {
        auto& m = sm();
        for(std::size_t done = 0; done < tx.size();) {
            auto const n = std::min<std::size_t>(tx.size() - done, 4);
            m.tx.push(static_cast<std::uint32_t>(n * 8 - 1));
            for(unsigned spins = 0; !m.tx.empty() && spins < 100; ++spins) { step(); }
            for(std::size_t i = 0; i < n; ++i) { m.tx.push(frameWord(tx[done + i])); }
            go();
            std::size_t const want = run.rx.size() + n;
            for(std::uint64_t spins = 0; run.rx.size() < want && spins < 200U * n * c.cyclesPerBit;
                ++spins)
            {
                step();
            }
            done += n;
        }
    }

    /// CS low, the transfer, CS high the cycle after the last reply came (the RX completion).
    Run transfer(std::vector<std::byte> const& tx,
                 std::vector<std::byte> const& reply,
                 bool                          viaDma) {
        slave.reply = reply;
        for(unsigned i = 0; i < 3; ++i) { step(); }   // SCK at its rest level before CS falls
        slave.select(now);
        step();
        viaDma ? dma(tx) : polled(tx);
        step();
        slave.deselect();
        for(unsigned i = 0; i < 2 * c.cyclesPerBit; ++i) { step(); }
        run.finished     = run.rx.size() == tx.size();
        run.idleAtEnd    = sm().pc == offset + static_cast<unsigned>(P::offset("idle"));
        run.sckHighAtEnd = ((block.levels >> sckPin) & 1U) != 0;
        run.stalls       = sm().txStall || sm().rxStall;
        return run;
    }
};

std::vector<std::byte> pattern(std::size_t n,
                               unsigned    seed) {
    std::vector<std::byte> v(n);
    for(std::size_t i = 0; i < n; ++i) {
        v[i] = static_cast<std::byte>((i * 167U + std::size_t{seed} * 59U) ^ (i >> 3U) ^ 0xA5U);
    }
    v[0] = std::byte{0x80};                 // MSB alone: bit order
    if(n > 1) { v[1] = std::byte{0x01}; }   // LSB alone
    return v;
}

/// One transfer through the bench, with every check of the header when `report`. True when the data came back right.
template<typename P>
bool wire(Case const& c,
          std::size_t bytes,
          bool        viaDma,
          bool        report) {
    Bench<P>   b{c};
    auto const tx    = pattern(bytes, 1);
    auto const reply = pattern(bytes, 2);
    auto const r     = b.transfer(tx, reply, viaDma);
    bool const right = r.finished && r.rx == reply && b.slave.taken == tx && !r.unknownSampled;
    if(!report) { return right; }
    check(r.finished, "every reply came", c, bytes);
    check(r.rx == reply, "the RX FIFO holds what the slave sent, MSB first", c, bytes);
    check(b.slave.taken == tx, "the slave took what the TX FIFO held, MSB first", c, bytes);
    check(!r.unknownSampled, "no sample while MISO changes", c, bytes);
    check(!r.stalls, "no stall flag", c, bytes);
    check(r.idleAtEnd && r.sckHighAtEnd, "back at idle, SCK high", c, bytes);
    check(r.falls.size() == 8 * bytes && r.rises.size() == 8 * bytes,
          "8 falling and 8 rising edges a byte",
          c,
          bytes);
    check(r.mosiWrites.size() == 8 * bytes && r.samples.size() == 8 * bytes,
          "one MOSI write and one sample a bit",
          c,
          bytes);
    check(!b.slave.setupShort, "MOSI set up T4 = 3 ns before every rising edge", c, bytes);
    check(!b.slave.holdShort, "MOSI held T5 = 2 ns after every rising edge", c, bytes);
    check(!b.slave.sckLowAtCs && !b.slave.edgeAtCs && !b.slave.edgeUnselected,
          "SCK high at both CS edges, no SCK edge outside the CS window or with its falling edge "
          "(T2, T3)",
          c,
          bytes);
    check(!b.slave.alignError, "a whole number of bytes in the CS window (ALNCR)", c, bytes);
    if(r.falls.size() == 8 * bytes && r.rises.size() == 8 * bytes
       && r.mosiWrites.size() == 8 * bytes && r.samples.size() == 8 * bytes)
    {
        bool period      = true;
        bool low         = true;
        bool onFall      = true;
        bool samplePoint = true;
        for(std::size_t k = 0; k < 8 * bytes; ++k) {
            bool const frameStart = viaDma ? k == 0 : k % 32 == 0;   // a polled frame is <= 4 bytes
            if(!frameStart && r.falls[k] - r.falls[k - 1] != c.cyclesPerBit) { period = false; }
            if(r.rises[k] - r.falls[k] != c.cyclesPerBit / 2) {
                low = false;
            }   // the shorter half of an odd count
            if(r.mosiWrites[k] + 1 != r.falls[k]) {
                onFall = false;
            }   // a write shows at the pin a cycle later
            // bit k sampled `lag` cycles after the side-set of its falling edge (a cycle before the pin shows it),
            // the last one a cycle later: it has no next bit
            bool const lastOfFrame = k + 1 == 8 * bytes || (!viaDma && (k + 1) % 32 == 0);
            if(r.samples[k] != r.falls[k] - 1 + c.lag + (lastOfFrame ? 1U : 0U)) {
                samplePoint = false;
            }
        }
        check(period, "one bit every cyclesPerBit cycles inside a machine frame", c, bytes);
        check(low, "SCK low cyclesPerBit / 2 cycles a bit", c, bytes);
        check(onFall, "MOSI changes with the falling edge", c, bytes);
        check(samplePoint,
              "bit k sampled lag cycles after its falling edge, a frame's last bit lag + 1",
              c,
              bytes);
    }
    return right;
}

/// A DMA that falls behind: the machine stalls - an `out` on an empty OSR with SCK already low (its side-set), an `in`
/// on a full RX FIFO sampling late - and flags it (FDEBUG TXSTALL / RXSTALL), the flag PioSpiQueued's RX completion
/// turns into a failed request (the bytes around a stall are not to be trusted). Then it goes on: every reply comes,
/// the machine back at idle with SCK high.
template<typename P>
void lateDma(Case const& c) {
    constexpr std::size_t bytes = 16;
    for(bool const txSide : {true, false}) {
        Bench<P> b{c};
        (txSide ? b.txHoldAt : b.rxHoldAt) = 6;
        b.holdCycles = 100U * c.cyclesPerBit;   // longer than the FIFO's four frames take
        auto const r = b.transfer(pattern(bytes, 3), pattern(bytes, 4), true);
        check(txSide ? b.sm().txStall && !b.sm().rxStall : b.sm().rxStall && !b.sm().txStall,
              txSide ? "a late TX DMA: TXSTALL flagged, RXSTALL not"
                     : "a late RX DMA: RXSTALL flagged, TXSTALL not",
              c,
              bytes);
        check(r.finished && r.idleAtEnd && r.sckHighAtEnd,
              "after a late DMA every reply came, back at idle, SCK high",
              c,
              bytes);
    }
}

/// Every board delay 0..24 ns: the chosen sample cycle reads every transfer right; where the chooser refuses, no
/// sample cycle of the program reads one right.
template<std::uint64_t ClockHz,
         unsigned      C>
void testClock() {
    constexpr PioSpiPicoseconds cycle{1'000'000'000'000ULL / ClockHz};
    static_assert(C * cycle >= sckPeriodMin, "the CH390 takes 72 MHz at most (T1)");
    constexpr unsigned maxDelayNs = 24;
    // the chooser at every board delay, as a config states it (whole nanoseconds: T6 plus the delay)
    constexpr auto picks = [] {
        std::array<unsigned, maxDelayNs + 1> p{};
        for(unsigned d = 0; d <= maxDelayNs; ++d) {
            p[d] = pioSpiSampleLag(
              ClockHz,
              C,
              std::chrono::duration_cast<nanoseconds>(misoDelayMin) + nanoseconds{d},
              std::chrono::duration_cast<nanoseconds>(misoDelayMax) + nanoseconds{d});
        }
        return p;
    }();
    static_assert(
      std::ranges::all_of(picks, [](unsigned l) { return l == 0 || (l > C && l + 2 <= 2 * C); }),
      "the chooser picks only a sample cycle the program has");
    unsigned chosen  = 0;
    unsigned refused = 0;
    [&]<unsigned... Is>(std::integer_sequence<unsigned, Is...>) {
        (
          [&] {
              constexpr unsigned lag = C + 1 + Is;
              using P                = PioSpiProgram<C, lag>;
              for(unsigned d = 0; d <= maxDelayNs; ++d) {
                  Case const     cs{ClockHz, C, lag, nanoseconds{d}};
                  unsigned const pick = picks[d];
                  if(pick == lag) {
                      ++chosen;
                      for(std::size_t const bytes : {1U, 2U, 3U, 4U, 5U, 9U, 64U}) {
                          wire<P>(cs, bytes, true, true);
                          wire<P>(cs, bytes, false, true);
                      }
                      if(d % 8 == 0) {
                          wire<P>(cs, 1514, true, true);
                          lateDma<P>(cs);
                      }
                  } else if(pick == 0) {
                      ++refused;
                      if(wire<P>(cs, 4, true, false) && wire<P>(cs, 64, true, false)) {
                          check(false, "read right at a delay the chooser refused", cs, 64);
                      }
                  }
              }
          }(),
          ...);
    }(std::make_integer_sequence<unsigned, C - 2>{});
    unsigned first = maxDelayNs + 1;
    unsigned last  = 0;
    for(unsigned d = 0; d <= maxDelayNs; ++d) {
        if(picks[d] != 0) {
            first = std::min(first, d);
            last  = d;
        }
    }
    std::printf(
      "  %3u MHz, %2u cycles a bit (%u kHz): board delays %u..%u ns read (%u of 0..%u), %u "
      "refused\n",
      static_cast<unsigned>(ClockHz / 1'000'000U),
      C,
      static_cast<unsigned>(ClockHz / C / 1000U),
      first,
      last,
      chosen,
      maxDelayNs,
      refused / (C - 2));
    check(chosen != 0, "some board delay is readable", Case{ClockHz, C, 0, nanoseconds{0}}, 0);
}

}   // namespace

int main() {
    // 50 MHz (the CH390's typical SCK) is 3 cycles a bit at 150 MHz, 5 at 250 MHz
    testClock<150'000'000, 3>();
    testClock<150'000'000, 4>();
    testClock<250'000'000, 4>();
    testClock<250'000'000, 5>();
    testClock<250'000'000, 6>();
    testClock<125'000'000, 3>();
    testClock<200'000'000, 4>();
    if(failures != 0) {
        std::printf("pio_spi_program_test: %d failure(s)\n", failures);
        return 1;
    }
    std::printf("pio_spi_program_test: ok\n");
    return 0;
}
