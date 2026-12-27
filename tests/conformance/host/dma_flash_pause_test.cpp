// The DMA held off the flash while XIP is off (DmaFlashPause.hpp), on the controller's model (SimDma.hpp): which
// channels are paused, that the others are not touched, and that a paused one goes on as it was.
#include "SimDma.hpp"
#include "chip/rp_common/DmaFlashPause.hpp"
#include "kvasir_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <variant>

namespace {
using namespace Kvasir::Test;
using Ctrl   = SimDma::Ctrl;
using Resets = Kvasir::Peripheral::RESETS::Registers<>;
using Pause  = Kvasir::Flash::Detail::DmaFlashPause;

constexpr std::uint32_t flash    = 0x1000'4000U;
constexpr std::uint32_t uncached = Kvasir::Rp::ChipTraits::xipUncachedBase + 0x4000U;
constexpr std::uint32_t ram      = 0x2000'1000U;
constexpr std::uint32_t uart     = 0x4007'0000U;

SimDma sim;

void fresh() {
    recorder.reset();
    sim = {};
    sim.install();
    recorder.model(Resets::RESET_DONE::Addr::value).value = Resets::RESET_DONE::dma.mask;
}

/// Channel `n` set up from `read` to `write`, chained to `chain`; running if `start`.
void set(std::size_t   n,
         std::uint32_t read,
         std::uint32_t write,
         std::size_t   chain,
         bool          start) {
    auto& c = sim.ch[n];
    c.read  = read;
    c.write = write;
    c.count = c.reload = 64;
    c.ctrl = SimDma::en
           | Kvasir::Register::deposit(Ctrl::chain_to, static_cast<std::uint32_t>(chain))
           | (start ? SimDma::busy : 0U);
}

std::uint32_t ctrlAddress(std::size_t n) {
    using R = SimDma::Regs;
    return std::array<std::uint32_t, SimDma::channels>{R::CH<0>::AL1_CTRL::Addr::value,
                                                       R::CH<1>::AL1_CTRL::Addr::value,
                                                       R::CH<2>::AL1_CTRL::Addr::value,
                                                       R::CH<3>::AL1_CTRL::Addr::value}[n];
}

bool isPaused(std::size_t n) {
    return (sim.ch[n].ctrl & (SimDma::en | SimDma::busy)) == SimDma::busy;
}

bool runs(std::size_t n) {
    return (sim.ch[n].ctrl & (SimDma::en | SimDma::busy)) == (SimDma::en | SimDma::busy);
}

void whichChannels() {
    test("a source or a destination in flash is paused, RAM and peripherals are not");
    fresh();
    set(0, flash, ram, 0, true);
    set(1, ram, uart, 1, true);
    set(2, uncached, ram, 2, true);
    set(3, Kvasir::Rp::ChipTraits::xipStreamFifoAux, ram, 3, true);
    auto const before = sim.ch;
    Pause      p{};
    p.pause();
    CHECK(isPaused(0));
    CHECK(runs(1));
    CHECK(isPaused(2));
    CHECK(runs(3));   // the stream's FIFO is not the XIP window
    p.resume();
    for(std::size_t n = 0; n != SimDma::channels; ++n) {
        CHECK_EQ(sim.ch[n].ctrl, before[n].ctrl);
        CHECK_EQ(sim.ch[n].count, before[n].count);
        CHECK_EQ(sim.ch[n].starts, 0U);
    }

    test("a destination in the XIP window");
    fresh();
    set(0, ram, flash, 0, true);
    p.pause();
    CHECK(isPaused(0));
    p.resume();
    CHECK(runs(0));

    test("an idle channel is left alone");
    fresh();
    set(0, flash, ram, 0, false);
    p.pause();
    p.resume();
    CHECK(!runs(0));
    for(auto const& a : recorder.actions) {
        CHECK(!std::holds_alternative<Recorder::Write>(
          a));   // not even off and on again: a trigger could be missed
    }
}

void chains() {
    test("RAM -> RAM -> flash: the running one is paused");
    fresh();
    set(2, ram, uart, 1, true);
    set(1, ram, uart, 0, false);
    set(0, flash, uart, 0, false);
    Pause p{};
    p.pause();
    CHECK(isPaused(2));
    p.resume();
    CHECK(runs(2));

    test("two that chain to each other, both from RAM: neither");
    fresh();
    set(0, ram, uart, 1, true);
    set(1, ram, uart, 0, false);
    p.pause();
    CHECK(runs(0));
    p.resume();

    test(
      "one that ends while it is paused has started the next: that one is paused, the first can "
      "start again");
    fresh();
    set(3, ram, uart, 0, true);
    set(0, flash, uart, 0, false);
    auto&      m    = recorder.model(SimDma::Regs::CH<3>::AL1_CTRL::Addr::value);
    auto const real = m.onWrite;
    m.onWrite       = [&, real](unsigned a, unsigned w) {
        auto const r = real(a, w);
        if((w & SimDma::en) == 0U && (sim.ch[3].ctrl & SimDma::busy) != 0U) {
            sim.complete(3, 4);
            sim.trigger(0);
        }
        return r;
    };
    p.pause();
    CHECK(isPaused(0));
    p.resume();
    CHECK_EQ(sim.ch[3].ctrl & (SimDma::en | SimDma::busy), SimDma::en);
    CHECK(runs(0));
    CHECK_EQ(sim.ch[0].starts, 1U);
}

/// Time goes by a register read at a time: a running channel ends after `length[n]` of them and starts the one it
/// chains to, in the read that ends it or not at all.
void endsAfter(std::array<unsigned,
                          SimDma::channels> const& length) {
    static std::array<unsigned, SimDma::channels> left;
    left            = length;
    auto const tick = [] {
        std::array<bool, SimDma::channels> ran{};
        for(std::size_t n = 0; n != SimDma::channels; ++n) { ran[n] = runs(n); }
        for(std::size_t n = 0; n != SimDma::channels; ++n) {
            if(ran[n] && --left[n] == 0) {
                sim.complete(n, 4);
                sim.trigger(Kvasir::Register::extract(Ctrl::chain_to, sim.ch[n].ctrl));
            }
        }
    };
    auto const at = [&]<std::size_t N>() {
        using R           = SimDma::Regs::CH<N>;
        auto const before = [&](std::uint32_t address) {
            auto& m  = recorder.model(address);
            m.onRead = [tick, real = m.onRead](unsigned a) {
                tick();
                return real(a);
            };
        };
        before(R::AL1_CTRL::Addr::value);
        before(R::READ_ADDR::Addr::value);
        before(R::WRITE_ADDR::Addr::value);
    };
    [&]<std::size_t... Is>(std::index_sequence<Is...>) {
        (at.template operator()<Is>(), ...);
    }(std::make_index_sequence<SimDma::channels>{});
}

void startedDuringTheLook() {
    test("3 -> 2 -> 1 -> 0, each as long as it likes: 0 does not run with XIP off");
    constexpr unsigned longest = 40;   // reads: more than two looks
    unsigned           missed  = 0;
    unsigned           held    = 0;
    for(unsigned i = 0; i != longest * longest * longest; ++i) {
        fresh();
        set(3, ram, uart, 2, true);
        set(2, ram, uart, 1, false);
        set(1, ram, uart, 0, false);
        set(0, flash, uart, 0, false);
        endsAfter({1000, i % longest + 1, i / longest % longest + 1, i / longest / longest + 1});
        Pause p{};
        p.pause();
        bool any = false;
        for(std::size_t n = 0; n != SimDma::channels; ++n) {
            missed += runs(n) ? 1U : 0U;   // all four lead to flash
            any |= isPaused(n);
        }
        held += any ? 1U : 0U;
        p.resume();
    }
    CHECK_EQ(missed, 0U);
    CHECK_EQ(held, longest * longest * longest);

    test("a paused channel's last transfers end after the look and start the next one");
    fresh();
    set(2, ram, uart, 0, true);
    set(0, flash, uart, 0, false);
    Pause p{};
    bool  done                                                     = false;
    recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [&](unsigned) {
        if(!done) {
            done = true;
            sim.complete(2, 4);
            sim.trigger(0);
        }
        return 0U;
    };
    p.pause();
    CHECK(done);
    CHECK(isPaused(0));
    p.resume();
    CHECK(runs(0));
}

void ring() {
    test("a ring of which one ends whenever it is looked at: none that leads to flash runs");
    fresh();
    set(3, ram, uart, 2, true);
    set(2, ram, uart, 1, false);
    set(1, ram, uart, 0, false);
    set(0, flash, uart, 3, false);
    for(std::size_t n = 0; n != SimDma::channels; ++n) {
        recorder.model(ctrlAddress(n)).onRead = [n](unsigned) {
            if(runs(n)) {
                sim.complete(n, 4);
                sim.trigger(Kvasir::Register::extract(Ctrl::chain_to, sim.ch[n].ctrl));
            }
            return sim.ctrlOf(n);
        };
    }
    Pause p{};
    p.pause();
    for(std::size_t n = 0; n != SimDma::channels; ++n) {
        CHECK_EQ(sim.ch[n].ctrl & SimDma::en, 0U);
    }
    p.resume();
    for(std::size_t n = 0; n != SimDma::channels; ++n) {
        CHECK_EQ(sim.ch[n].ctrl & SimDma::en, SimDma::en);
    }

    test("one that ended when it was paused is started again by the other of the pair: not lost");
    fresh();
    set(3, flash, uart, 0, true);
    set(0, flash, uart, 3, false);
    auto&      c        = recorder.model(ctrlAddress(3));
    auto const realCtrl = c.onWrite;
    c.onWrite           = [&, realCtrl](unsigned a, unsigned w) {
        auto const result = realCtrl(a, w);
        if((w & SimDma::en) == 0U && sim.ch[3].starts == 0 && (sim.ch[3].ctrl & SimDma::busy) != 0U)
        {
            sim.complete(3, 4);
            sim.trigger(0);
        }
        return result;
    };
    recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [](unsigned) {
        if(isPaused(0)) {   // its last transfers
            sim.complete(0, 4);
            sim.trigger(3);
        }
        return 0U;
    };
    p.pause();
    CHECK_EQ(sim.ch[3].starts, 1U);
    CHECK(!runs(0) && !runs(3));
    p.resume();
    CHECK(runs(3));

    for(unsigned const last :
        {1U, 2U, 6U}) {   // reads of this bank: at the end of the wait at the latest
        for(unsigned const length : {1U, 2U, 5U, 30U}) {
            test(
              "a ring whose paused channel ends in the wait and the other soon after: it goes on");
            fresh();
            set(0, flash, uart, 3, true);
            set(3, ram, uart, 0, false);
            unsigned reads                                                 = 0;
            recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [&](unsigned) {
                ++reads;
                if(reads == last) {
                    sim.complete(0, 4);
                    sim.trigger(3);
                } else if(reads == last + length && runs(3)) {
                    sim.complete(3, 4);
                    sim.trigger(0);
                }
                return 0U;
            };
            p.pause();
            CHECK(!runs(0) && !runs(3));
            p.resume();
            CHECK(runs(0) || runs(3));
        }
    }

    test("a running copy of the last step ends in the wait there");
    fresh();
    set(0, flash, uart, 1, true);
    set(1, ram, uart, 1, false);
    unsigned waited                                                = 0;
    recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [&](unsigned) {
        ++waited;
        return 0U;
    };
    p.pause();
    unsigned const both = waited;   // the wait after the find, and the last one
    fresh();
    set(0, flash, uart, 0, true);
    waited                                                         = 0;
    recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [&](unsigned) {
        ++waited;
        return 0U;
    };
    Pause q{};
    q.pause();
    CHECK_EQ(both, 2 * waited);
    q.resume();

    p = {};
    test("going on: one that ends at once can start an idle one behind it");
    fresh();
    set(0, flash, uart, 1, true);
    set(1, flash, uart, 1, true);
    p.pause();
    sim.complete(1, 4);   // its last transfers, while it was paused
    auto&      m    = recorder.model(ctrlAddress(0));
    auto const real = m.onWrite;
    m.onWrite       = [&, real](unsigned a, unsigned w) {
        auto const r = real(a, w);
        if((w & SimDma::en) != 0U && runs(0)) {
            sim.complete(0, 4);
            sim.trigger(1);
        }
        return r;
    };
    p.resume();
    CHECK(runs(1));
}

void busErrors() {
    test("stopped by a bus error, BUSY still 1: its flags stay, and its transfers are waited for");
    fresh();
    set(0, flash, ram, 0, true);
    sim.ch[0].ctrl |= SimDma::readFailed;
    unsigned reads                                                 = 0;
    recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [&](unsigned) {
        ++reads;
        return 0U;
    };
    Pause p{};
    p.pause();
    CHECK_EQ(sim.ch[0].ctrl & SimDma::errorFlags, SimDma::readFailed);
    p.resume();
    CHECK_EQ(sim.ch[0].ctrl & SimDma::errorFlags, SimDma::readFailed);
    CHECK(reads != 0);

    for(std::uint32_t const flags : {SimDma::readFailed, SimDma::writeFailed, SimDma::errorFlags}) {
        for(bool const busyFirst : {false, true}) {
            test(busyFirst
                   ? "an error between the look and EN 0, BUSY 1 for a while: its flags stay"
                   : "an error between the look and EN 0: its flags stay");
            fresh();
            set(0, flash, ram, 0, true);
            auto&      m    = recorder.model(ctrlAddress(0));
            auto const real = m.onWrite;
            m.onWrite       = [&, real](unsigned a, unsigned w) {
                bool const first = (w & SimDma::en) == 0U;
                if(first) { sim.busError(0, flags, 3, 4); }
                auto const r = real(a, w);
                if(first && busyFirst) { sim.ch[0].ctrl |= SimDma::busy; }
                return r;
            };
            p.pause();
            sim.ch[0].ctrl &= ~SimDma::busy;
            p.resume();
            CHECK_EQ(sim.ch[0].ctrl & (SimDma::errorFlags | SimDma::en), flags | SimDma::en);
        }
    }
}

void leftAsFound() {
    test("a bus error of the last transfers is still there afterwards");
    fresh();
    set(0, flash, ram, 0, true);
    Pause p{};
    p.pause();
    sim.busError(0, SimDma::readFailed, 3, 4);
    p.resume();
    CHECK_EQ(sim.ch[0].ctrl & SimDma::errorFlags, SimDma::readFailed);

    test("paused twice: goes on after one resume");
    fresh();
    set(0, flash, ram, 0, true);
    p.pause();
    p.pause();
    CHECK(isPaused(0));
    p.resume();
    CHECK(runs(0));

    test("an error at the look, BUSY gone when it is read again: its flag stays");
    for(std::uint32_t const flags : {SimDma::readFailed, SimDma::writeFailed}) {
        fresh();
        set(0, flash, ram, 0, true);
        sim.ch[0].ctrl |= flags;
        auto&      m    = recorder.model(ctrlAddress(0));
        auto const real = m.onWrite;
        m.onWrite       = [&, real](unsigned a, unsigned w) {
            auto const r = real(a, w);
            sim.ch[0].ctrl &= ~SimDma::busy;
            return r;
        };
        p.pause();
        p.resume();
        CHECK_EQ(sim.ch[0].ctrl & (SimDma::errorFlags | SimDma::en), flags | SimDma::en);
    }

    test("a bus error of the last transfers, in the wait: its flag stays");
    fresh();
    set(0, flash, ram, 0, true);
    bool failed                                                    = false;
    recorder.model(Kvasir::Rp::ChipTraits::xipUncachedBase).onRead = [&](unsigned) {
        if(!failed) {
            failed = true;
            sim.busError(0, SimDma::readFailed, 3, 4);
        }
        return 0U;
    };
    p.pause();
    p.resume();
    CHECK_EQ(sim.ch[0].ctrl & (SimDma::errorFlags | SimDma::en), SimDma::readFailed | SimDma::en);

    test("paused by its owner: stays paused");
    fresh();
    set(0, flash, ram, 0, true);
    sim.ch[0].ctrl &= ~SimDma::en;
    p.pause();
    p.resume();
    CHECK(isPaused(0));

    test("the DMA in reset: its registers are not touched");
    fresh();
    recorder.model(Resets::RESET_DONE::Addr::value).value = 0;
    set(0, flash, ram, 0, true);
    p.pause();
    CHECK(runs(0));
    p.resume();
    CHECK(runs(0));
}
}   // namespace

int main() {
    whichChannels();
    chains();
    startedDuringTheLook();
    ring();
    busErrors();
    leftAsFound();
    return report();
}
