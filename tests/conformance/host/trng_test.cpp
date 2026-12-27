// The TRNG driver (Trng.hpp) against a simulated block: two cores that draw at once, a core 1 that is reset in the
// middle of a draw, a block that gives nothing, and one that needs each step of the driver's restart to work again.
#include "chip/rp_common/Trng.hpp"

#include "RegisterViews.hpp"
#include "chip/rp_common/Multicore.hpp"
#include "harness/PanicCatcher.hpp"
#include "kvasir_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <set>

template<>
struct Kvasir::Panic::PanicReaction<Kvasir::Tag::User> {
    using type = Kvasir::Test::CatchPanic;
};

namespace {
using namespace Kvasir::Test;
using Trng    = Kvasir::Trng::Trng<>;
using Regs    = Trng::Regs;
using Failure = Kvasir::Trng::Failure;
using Resets  = Kvasir::Peripheral::RESETS::Registers<>;
using FrceOff = Kvasir::Peripheral::PSM::Registers<>::FRCE_OFF;
using CpuId   = Kvasir::Peripheral::SIO::Registers<0>::CPUID;

void onCore(unsigned core) { recorder.model(CpuId::Addr::value).value = core; }

// The block as the RP2350 datasheet has it: a run starts with RND_SRC_EN and ends with a fill or a failed check, both
// of which stop the source (12.12.3); the entropy register reads 0 from the read of its last word to the next fill
// (12.12.3); AUTOCORR_ERR goes with SW_RESET alone (12.12.5, RNG_ICR); held in reset (RESETS) it takes no write and
// reads 0, and it comes out a while after RESET is cleared, which RESET_DONE says (7.5).
struct Block {
    static constexpr unsigned never         = std::numeric_limits<unsigned>::max();
    static constexpr unsigned accessesToRun = 20;   // from RESET's clear to RESET_DONE

    std::uint32_t next{1};          // the fills: numbers that never repeat
    unsigned      failedChecks{};   // runs from now on that end in one
    bool          stopped{};        // gives nothing until SW_RESET
    bool          dead{};           // gives nothing, whatever is done to it
    unsigned      polls{};
    void (*midFill)(){};   // called once, after word midFillAt of a fill is read
    std::size_t midFillAt{};

    std::uint32_t resets{};   // RESETS.RESET
    unsigned      outIn{};    // accesses left until it is out of reset
    std::uint32_t sampleCount{};
    std::uint32_t frceOff{};
    bool          enabled{};
    bool          finding{};
    bool          filled{};

    [[nodiscard]] bool out() {
        if((resets & Resets::RESET::trng.mask) != 0U) { return false; }
        if(outIn != 0U) { --outIn; }
        return outIn == 0U;
    }

    void lose() {
        sampleCount = 0;
        enabled = finding = filled = false;
    }

    void writeResets(std::uint32_t w) {
        bool const held = (w & Resets::RESET::trng.mask) != 0U;
        if(!held && (resets & Resets::RESET::trng.mask) != 0U) { outIn = accessesToRun; }
        if(held) { lose(); }
        resets = w;
    }

    [[nodiscard]] bool valid() {
        recorder.actions.clear();   // millions of polls: the record is not looked at
        ++polls;
        if(!out()) { return false; }
        if(enabled && !dead && !stopped && sampleCount == Trng::Config::sampleCount) {
            enabled = false;
            if(failedChecks != 0U) {
                failedChecks -= failedChecks == never ? 0U : 1U;
                finding = true;
            } else {
                filled = true;
            }
        }
        return filled;
    }

    template<typename Read,
             typename Write>
    void word(std::uint32_t address,
              Read          read,
              Write         write) {
        modelViews(
          address,
          [this, read] { return out() ? std::uint32_t{read()} : 0U; },
          [this, write](std::uint32_t w) {
              if(out()) { write(w); }
          });
    }

    // a chip whose startup set the block up and started a first run
    void install() {
        *this = {};
        recorder.reset();
        resets = Resets::RESET::trng.mask;
        modelViews(
          Resets::RESET::Addr::value,
          [this] { return resets; },
          [this](std::uint32_t w) { writeResets(w); });
        recorder.model(Resets::RESET_DONE::Addr::value).onRead
          = [this](unsigned) { return out() ? Resets::RESET_DONE::trng.mask : 0U; };
        modelViews(
          FrceOff::Addr::value,
          [this] { return frceOff; },
          [this](std::uint32_t w) { frceOff = w; });
        auto const none = [] { return 0U; };
        word(Regs::VALID::Addr::value, [this] { return valid() ? 1U : 0U; }, [](std::uint32_t) {});
        word(
          Regs::RNG_ISR::Addr::value,
          [this] { return finding ? Regs::RNG_ISR::autocorr_err.mask : 0U; },
          [](std::uint32_t) {});
        word(
          Regs::SAMPLE_CNT1::Addr::value,
          [this] { return sampleCount; },
          [this](std::uint32_t w) { sampleCount = w; });
        word(
          Regs::RND_SOURCE_ENABLE::Addr::value,
          [this] { return enabled ? 1U : 0U; },
          [this](std::uint32_t w) { enabled = (w & 1U) != 0U && !finding; });
        word(Regs::SW_RESET::Addr::value, none, [this](std::uint32_t w) {
            if((w & 1U) != 0U) {
                lose();
                stopped = false;
            }
        });
        static constexpr std::array<std::uint32_t, Trng::wordsPerFill> words{
          Regs::EHR_DATA0::Addr::value,
          Regs::EHR_DATA1::Addr::value,
          Regs::EHR_DATA2::Addr::value,
          Regs::EHR_DATA3::Addr::value,
          Regs::EHR_DATA4::Addr::value,
          Regs::EHR_DATA5::Addr::value};
        for(std::uint32_t i = 0; i != words.size(); ++i) {
            recorder.model(words[i]).onRead = [this, i](unsigned) {
                std::uint32_t const w = filled ? next + i : 0U;
                if(filled && i == words.size() - 1U) {
                    next += words.size();
                    filled = false;
                }
                if(i == midFillAt && midFill != nullptr) {
                    auto const f = midFill;
                    midFill      = nullptr;
                    f();
                }
                return w;
            };
        }
        onCore(0);
        apply(Trng::powerClockEnable);
        Kvasir::Rp::Block<Regs>::waitResetDone();
        apply(Trng::initStepPeripheryConfig);
        apply(Trng::initStepPeripheryEnable);
        polls = 0;
    }
};

Block                        block;
std::multiset<std::uint32_t> drawn;

void eachWordOnce() {
    CHECK(!drawn.contains(0U));
    CHECK_EQ((std::set<std::uint32_t>{drawn.begin(), drawn.end()}.size()), drawn.size());
}

void twoCores() {
    test("the other core draws in the middle of a fill");
    block.install();
    drawn.clear();
    block.midFill = [] {
        onCore(1);
        auto const word = Trng::tryNext32();
        CHECK(!word && word.error() == Failure::busy);
        if(word) { drawn.insert(*word); }
        onCore(0);
    };
    for(std::size_t i = 0; i != 4 * Trng::wordsPerFill; ++i) { drawn.insert(Trng::next32()); }
    eachWordOnce();
}

// The owner of the lock is gone, not slow: core 1 is reset after it read word `at` of the entropy register. What it would
// have done after that does not count: the case ends there.
void core1Reset(char const* name,
                std::size_t at) {
    test(name);
    block.install();
    drawn.clear();
    // core 0 uses its fill up
    static_cast<void>(Trng::tryNext32());
    while(Trng::left_ != 0U) { static_cast<void>(Trng::tryNext32()); }
    onCore(1);
    block.midFillAt = at;
    block.midFill   = [] {
        onCore(0);
        auto const alive = Trng::tryNext32();
        CHECK(!alive && alive.error() == Failure::busy);
        // half of core 1's fill is stored: a word of it that is not there yet reads 0
        Trng::cache_ = {};
        Trng::left_  = Trng::wordsPerFill;
        Kvasir::Multicore::resetCore1();
        block.polls = 0;
        for(std::size_t i = 0; i != 2 * Trng::wordsPerFill; ++i) {
            auto const word = Trng::tryNext32();
            CHECK(word.has_value());
            if(word) { drawn.insert(*word); }
        }
        CHECK_EQ(drawn.size(), 2 * Trng::wordsPerFill);
        eachWordOnce();
        CHECK(block.polls < 10U);   // a new run at once, not after the old one's runLimit
        // launched again, it draws like before
        onCore(1);
        CHECK(Trng::tryNext32().has_value());
    };
    static_cast<void>(Trng::tryNext32());
}

void restarts() {
    auto const oneRestart = [](char const* name, auto breaks) {
        test(name);
        block.install();
        auto const before = Trng::restarts();
        breaks();
        CHECK(Trng::fill().has_value());
        CHECK_EQ(Trng::restarts(), before + 1U);
    };
    oneRestart("held in reset (RESETS): released, waited for and set up again",
               [] { block.writeResets(Resets::RESET::trng.mask); });
    oneRestart("stopped until its own reset (SW_RESET)", [] { block.stopped = true; });
    oneRestart("one failed entropy check: a new run at once", [] { block.failedChecks = 1; });
    CHECK(block.polls < 10U);
}

void deadBlock() {
    test("a block that never has a fill");
    block.install();
    block.dead    = true;
    auto const no = Trng::fill();
    CHECK(!no && no.error() == Failure::noEntropy);

    test("entropy checks that fail each time");
    block.install();
    block.failedChecks = Block::never;
    auto const none    = Trng::fill();
    CHECK(!none && none.error() == Failure::noEntropy);

    test("the block works again");
    block.install();
    CHECK(Trng::fill().has_value());
    CHECK(Trng::tryNext32().has_value());
}

#ifndef KVASIR_TEST_NO_LONGJMP
// A section of its own, so that the test knows where the function's code begins and ends.
[[gnu::noinline,
  gnu::section("trng_user")]] void
trngUser() {
    for(std::size_t i = 0; i <= Trng::wordsPerFill; ++i) { drawn.insert(Trng::next32()); }
}

extern "C" char const __start_trng_user[];
extern "C" char const __stop_trng_user[];

void noWordToReturn() {
    test("next32 has no word to return: a panic at its caller");
    block.install();
    block.dead       = true;
    auto const panic = panicOf([] { trngUser(); });
    CHECK(panic.has_value());
    if(panic) {
        CHECK(panic->cause == Kvasir::Panic::Cause::timeout);
        CHECK_EQ(panic->detail, Regs::VALID::Addr::value);
        CHECK(panic->pc > Kvasir::Panic::Detail::sitePc(__start_trng_user));
        CHECK(panic->pc <= Kvasir::Panic::Detail::sitePc(__stop_trng_user));
    }
}
#endif
}   // namespace

int main() {
    twoCores();
    core1Reset("core 1 is reset in the middle of a draw", 0);
    // the register is empty then, and nothing has started the next run
    core1Reset("core 1 is reset right after the last word of a fill", Trng::wordsPerFill - 1U);
    restarts();
    deadBlock();
#ifndef KVASIR_TEST_NO_LONGJMP
    noWordToReturn();
#endif
    return report();
}
