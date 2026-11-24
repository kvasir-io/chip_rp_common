// The SBPI burn of an OTP row (OtpSbpi.hpp): the instructions and tables against the boot ROM's (static_assert), then
// Sbpi::Burn on a simulated bridge that records every register access, against the sequence the ROM programs a row
// with (pico-bootrom-rp2350 varm_otp.c s_varm_otp_program_prepare / _blocking / _cleanup), spelled out here access by
// access: the order of the instructions, the DPCR in the DAP's table, START, the busy polls, STOP, the DAP's boot
// table and USR. And what a failure does: an instruction MISSed or never done ends the burn, STOP and the cleanup are
// still sent (the windows read again), nothing after the failure is. The PMC's busy wait ends by the bridge's clock
// (Sbpi::programTimeout) or, the clock standing still, after Sbpi::programPolls: the simulated clock advances a fixed
// step at every status read, so the time is the test's, not the machine's. The words those instructions are on the chip -
// the generated SBPI_INSTR fields against varm_otp.c's - are OtpAccess.hpp's static_asserts.
#include "OtpSbpi.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

namespace {
namespace S = Kvasir::Otp::Sbpi;
using Kvasir::Otp::SbpiDpcr;
using S::Instruction;

// ---- the instructions, by hand from varm_otp.c / bootrom_otp.h
static_assert(static_cast<std::uint8_t>(SbpiDpcr::rom) == 0x01U,
              "ECCDIS");
static_assert(static_cast<std::uint8_t>(SbpiDpcr::bitRepairOff) == 0x09U,
              "ECCDIS | BRPDIS");
// a write with payload: the DAP, REG_WRITE | CQ0, the row's low byte (the ROM masks the data to 8 bits)
static_assert(S::writeByteInstr(0x02U,
                                0x3CU,
                                0x1234U)
              == Instruction{.isWrite    = true,
                             .hasPayload = true,
                             .target     = 0x02U,
                             .cmd        = 0xFCU,
                             .shortWdata = 0x34U});
// the DPCR into the DAP's RQ10
static_assert(S::writeByteInstr(S::targetDap,
                                S::dapRq0 + S::dpcrIndex,
                                0x09U)
              == Instruction{.isWrite    = true,
                             .hasPayload = true,
                             .target     = 0x02U,
                             .cmd        = 0xFAU,
                             .shortWdata = 0x09U});
// a read with payload: the PMC, REG_READ | CTRL_STATUS
static_assert(S::readByteInstr(S::targetPmc,
                               S::pmcCtrlStatus)
              == Instruction{.isWrite    = false,
                             .hasPayload = true,
                             .target     = 0x3AU,
                             .cmd        = 0xBFU,
                             .shortWdata = 0U});
// a write without payload: the PMC, START / STOP
static_assert(S::commandInstr(S::targetPmc,
                              S::pmcStart)
              == Instruction{.isWrite    = true,
                             .hasPayload = false,
                             .target     = 0x3AU,
                             .cmd        = 0x01U,
                             .shortWdata = 0U});
static_assert(S::commandInstr(S::targetPmc,
                              S::pmcStop)
              == Instruction{.isWrite    = true,
                             .hasPayload = false,
                             .target     = 0x3AU,
                             .cmd        = 0x02U,
                             .shortWdata = 0U});
static_assert(S::dapProg(SbpiDpcr::rom) == S::dapProgRaw);
static_assert(S::dapProg(SbpiDpcr::bitRepairOff)
              == S::Table{0x01,
                          0x48,
                          0x29,
                          0x04,
                          0x00,
                          0x00,
                          0x1F,
                          0x01,
                          0x08,
                          0x00,
                          0x09,
                          0x00,
                          0x00,
                          0x00});

// ---- a simulated bridge: every access recorded, the status and the PMC's answers scripted
enum class Op : std::uint8_t { instr, status, clear, data, usr };

struct Access {
    Op          op;
    Instruction instruction{};   // instr
    bool        on{};            // usr: DCTRL

    bool operator==(Access const&) const = default;
};

struct Sim {
    // every access of a burn, a PMC busy for good included (four a poll); no destructor: a static the tests share
    static inline std::array<Access, (4 * S::polls) + 1'000> accesses{};
    static inline std::size_t                                size{0};
    // the instruction (counted from 0) the bridge MISSes, and the one it never answers; -1: none
    static inline long missAt{-1};
    static inline long silentAt{-1};
    // reads of PMC CTRL_STATUS that answer busy before the first that does not
    static inline unsigned busyReads{0};
    static inline long     instrs{-1};
    static inline unsigned pmcReads{0};
    static inline bool     lastWasRead{false};
    // the bridge's microsecond counter: a step at every status read (0: it stands still)
    static inline std::uint32_t clockUs{0};
    static inline std::uint32_t usPerStatus{10};

    static void record(Access a) {
        if(size < accesses.size()) { accesses[size] = a; }
        ++size;
    }

    static std::vector<Access> trace() {
        return {accesses.begin(),
                accesses.begin() + static_cast<std::ptrdiff_t>(std::min(size, accesses.size()))};
    }

    static void reset() {
        size        = 0;
        missAt      = -1;
        silentAt    = -1;
        busyReads   = 0;
        instrs      = -1;
        pmcReads    = 0;
        lastWasRead = false;
        clockUs     = 0;
        usPerStatus = 10;
    }

    static void instruct(Instruction instruction) {
        record({.op = Op::instr, .instruction = instruction});
        ++instrs;
        lastWasRead = instruction == S::readByteInstr(S::targetPmc, S::pmcCtrlStatus);
    }

    static S::Status status() {
        record({.op = Op::status});
        clockUs += usPerStatus;
        if(instrs == silentAt) { return {.done = false, .miss = false}; }
        return instrs == missAt ? S::Status{.done = false, .miss = true}
                                : S::Status{.done = true, .miss = false};
    }

    static void clearStatus() { record({.op = Op::clear}); }

    static std::uint8_t readData() {
        record({.op = Op::data});
        std::uint8_t const busy = lastWasRead && pmcReads++ < busyReads ? S::pmcBusy : 0U;
        return static_cast<std::uint8_t>(0x25U
                                         | busy);   // CTRL_STATUS's other bits: not the busy one
    }

    static void userInterface(bool on) { record({.op = Op::usr, .on = on}); }

    static S::Micros now() { return S::Micros{clockUs}; }   // not an access of the trace
};

static_assert(S::Bridge<Sim>);

// ---- the expected accesses, written out
struct Expect {
    std::vector<Access> t{};

    void done() {
        t.push_back({.op = Op::status});
        t.push_back({.op = Op::clear});   // DONE and MISS, both cleared
    }

    void write(std::uint8_t target,
               std::uint8_t addr,
               std::uint8_t data) {
        t.push_back({
          .op          = Op::instr,
          .instruction = {.isWrite    = true,
                          .hasPayload = true,
                          .target     = target,
                          .cmd        = static_cast<std::uint8_t>(0xC0U | addr),
                          .shortWdata = data}
        });
        done();
    }

    void table(std::uint8_t    target,
               S::Table const& v) {
        for(unsigned i = 0; i < 14U; ++i) {
            write(target, static_cast<std::uint8_t>(0x30U + i), v[i]);
        }
    }

    void command(std::uint8_t target,
                 std::uint8_t cmd) {
        t.push_back({
          .op          = Op::instr,
          .instruction = {.isWrite    = true,
                          .hasPayload = false,
                          .target     = target,
                          .cmd        = cmd,
                          .shortWdata = 0U}
        });
        done();
    }

    void pmcRead() {
        t.push_back({
          .op          = Op::instr,
          .instruction = {.isWrite    = false,
                          .hasPayload = true,
                          .target     = 0x3AU,
                          .cmd        = 0xBFU,
                          .shortWdata = 0U}
        });
        done();
        t.push_back({.op = Op::data});
    }
};

int failures = 0;

void check(bool        ok,
           char const* what) {
    if(!ok) {
        ++failures;
        std::printf("FAIL %s\n", what);
    }
}

void checkTrace(Expect const& e,
                char const*   what) {
    std::vector<Access> const trace = Sim::trace();
    check(trace == e.t, what);
    if(trace != e.t) { std::printf("  %zu accesses, %zu expected\n", trace.size(), e.t.size()); }
}

constexpr S::Table
  dapRaw{0x01, 0x48, 0x29, 0x04, 0x00, 0x00, 0x1F, 0x01, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00};
constexpr S::Table
  pmcRaw{0x01, 0x48, 0x13, 0xDB, 0x8F, 0x47, 0x81, 0x4B, 0x12, 0x0E, 0x5D, 0x02, 0x0A, 0x00};
constexpr S::Table
  dapBoot{0x01, 0x6E, 0x09, 0x04, 0x00, 0x00, 0x1F, 0x01, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00};

constexpr Access windowsOn{.op = Op::usr, .on = true};   // USR.DCTRL: the OTP windows read again

void cleanup(Expect& e) {
    e.table(0x02U, dapBoot);
    e.t.push_back(windowsOn);
}

void prepare(Expect&      e,
             std::uint8_t dpcr) {
    e.t.push_back({.op = Op::usr, .on = false});   // USR 0: the bridge on
    S::Table dap = dapRaw;
    dap[10]      = dpcr;
    e.table(0x02U, dap);
    e.table(0x3AU, pmcRaw);
    e.write(0x3AU, 0x3FU, 0x0AU);
}

// a whole burn, the PMC busy for @p busy reads
void burns(SbpiDpcr dpcr,
           unsigned busy) {
    Sim::reset();
    Sim::busyReads           = busy;
    std::uint16_t const row  = 0x0C85U;
    std::uint32_t const word = 0x00A5'5A3CU;
    check(S::Burn<Sim>::run(row, word, dpcr), "a burn the bridge answers is ok");

    Expect e;
    prepare(e, static_cast<std::uint8_t>(dpcr));
    e.write(0x02U, 0x3CU, 0x85U);   // CQ0, CQ1: the row
    e.write(0x02U, 0x3DU, 0x0CU);
    e.write(0x02U, 0x00U, 0x3CU);   // DR0, DR1, ECC: the word's three bytes
    e.write(0x02U, 0x01U, 0x5AU);
    e.write(0x02U, 0x20U, 0xA5U);
    e.command(0x3AU, 0x01U);   // START
    for(unsigned i = 0; i <= busy; ++i) { e.pmcRead(); }
    e.command(0x3AU, 0x02U);   // STOP
    cleanup(e);
    checkTrace(e,
               dpcr == SbpiDpcr::rom ? "the ROM's sequence, DPCR 0x01"
                                     : "the ROM's sequence, DPCR 0x09");
}

// the bridge MISSes the instruction @p at: everything up to it, then (from program on) STOP, and the cleanup
void misses(long at) {
    Sim::reset();
    Sim::missAt = at;
    check(!S::Burn<Sim>::run(0x0C85U, 0x00A5'5A3CU, SbpiDpcr::bitRepairOff),
          "a MISS fails the burn");
    // the instructions sent: prepare's 29, program's 6 writes before START's read loop
    std::vector<Access> sent;
    long                n = -1;
    for(Access const& a : Sim::trace()) {
        if(a.op == Op::instr) { ++n; }
        if(n > at) { break; }
        sent.push_back(a);
    }
    check(sent.back() == Access{.op = Op::clear}, "the MISS is cleared");
    Expect e;
    e.t = std::move(sent);
    if(at >= 29) { e.command(0x3AU, 0x02U); }   // from program on, STOP is sent
    cleanup(e);
    checkTrace(e, "after a MISS: STOP from program on, then the cleanup, nothing else");
}

// the bridge never answers the PMC's first status read: the polls run out, STOP and the cleanup are still sent
void silentPmc() {
    Sim::reset();
    Sim::silentAt = 35;   // prepare 29, program 5 writes + START, then the first read
    check(!S::Burn<Sim>::run(0x0C85U, 0x00A5'5A3CU, SbpiDpcr::rom),
          "an instruction never done fails the burn");
    std::size_t statusReads = 0;
    for(Access const& a : Sim::trace()) {
        if(a.op == Op::status) { ++statusReads; }
    }
    // 35 instructions done before, one status read each; the silent one: every poll; STOP and the 14 of the cleanup
    check(statusReads == 35U + S::polls + 15U, "a silent instruction is polled `polls` times");
    check(Sim::trace().back() == windowsOn, "the windows read again");
}

// the PMC stays busy: the burn fails once programTimeout has passed by the bridge's clock (one 10 us step a poll:
// 100 001 polls), STOP and the cleanup are still sent
void busyPmc() {
    Sim::reset();
    Sim::busyReads = static_cast<unsigned>(S::programPolls) + 1U;
    check(!S::Burn<Sim>::run(0x0C85U, 0x00A5'5A3CU, SbpiDpcr::rom),
          "a PMC busy for good fails the burn");
    check(S::programTimeout == std::chrono::seconds{1}, "the PMC is waited for 1 s");
    check(Sim::pmcReads == 100'001U, "the PMC is read until 1 s has passed by the bridge's clock");
    check(Sim::trace().back() == windowsOn, "the windows read again");
}

// the clock stands still (a TIMER whose tick does not run): programPolls bounds the wait
void stuckClock() {
    Sim::reset();
    Sim::usPerStatus = 0;
    Sim::busyReads   = static_cast<unsigned>(S::programPolls) + 1U;
    check(!S::Burn<Sim>::run(0x0C85U, 0x00A5'5A3CU, SbpiDpcr::rom),
          "a PMC busy for good under a stopped clock fails the burn");
    check(Sim::pmcReads == S::programPolls, "the PMC is read programPolls times");
}

// a PMC busy for a while, well within programTimeout: done
void slowPmc() {
    Sim::reset();
    Sim::busyReads = 50'000;   // 0.5 s by the bridge's clock
    check(S::Burn<Sim>::run(0x0C85U, 0x00A5'5A3CU, SbpiDpcr::rom),
          "a PMC busy for 0.5 s finishes the burn");
    check(Sim::pmcReads == 50'001U, "read until it is no longer busy");
}
}   // namespace

int main() {
    burns(SbpiDpcr::rom, 0);
    burns(SbpiDpcr::rom, 3);
    burns(SbpiDpcr::bitRepairOff, 7);
    for(long at : {0L, 1L, 14L, 28L, 29L, 30L, 33L, 34L, 35L}) { misses(at); }
    silentPmc();
    busyPmc();
    stuckClock();
    slowPmc();
    std::printf("otp_sbpi_test: %d failure(s)\n", failures);
    return failures == 0 ? 0 : 1;
}
