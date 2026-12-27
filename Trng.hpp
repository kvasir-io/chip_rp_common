#pragma once
#ifndef KVASIR_CHIP_RP2350
    #error "the TRNG exists on the RP2350 only"
#endif
#include "chip/Blocks.hpp"   // the chip's block table (Rp::Block)
#include "chip/RpTraits.hpp"
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Wait.hpp"
#include "kvasir/Runtime/Panic.hpp"
#include "kvasir/Util/Config.hpp"
#include "kvasir/Util/Result.hpp"
#include "peripherals/RESETS.hpp"
#include "peripherals/TRNG.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <uc_log/uc_log.hpp>
#ifdef KVASIR_MULTICORE
    #include "Multicore.hpp"
    #include "Sio.hpp"
#endif

// The RP2350's true random number generator as a Startup-list peripheral: a ring oscillator
// sampled into a 192-bit entropy holding register (EHR), six 32-bit words per fill; reading
// the last word starts the next fill.
//
//   using Trng = Kvasir::Trng::Trng<>;                 // in the Startup list
//   std::uint32_t const r = Trng::next32();           // blocks for a fill when the cache is empty
//   std::uint64_t const s = Trng::next64();
//   if(auto const w = Trng::tryNext32()) { use(*w); } // the same, a dead generator is the caller's to handle
//
// Every wait is bounded (runLimit, maxRuns): a generator that gives nothing ends in Trng::Failure from fill() and
// tryNext32(), and in a panic (Cause::timeout) from next32() and next64(), which have no word to return. The next call
// tries again. Both cores may draw: one lock is held over a draw and its fill, so no word goes out twice and none is
// read out of a register the other core has just emptied. A core 1 that is reset in the middle of a draw
// (SecondaryCore::reset(), Multicore::resetCore1()) leaves the lock behind: the next draw sees that its owner is gone,
// takes it over and starts with a new run. Not from an interrupt handler: it would wait for a lock the code below it
// holds, and end in Failure::busy.
//
// Config (all optional):
//   rawSamples (false)  true: bypass the block's statistical checks (von Neumann, continuous,
//                       autocorrelation) as pico_rand does: fast, but the bits are raw ring-
//                       oscillator samples - neighbouring bits correlate, a word is not uniform.
//                       Only for a cryptographic hash. false (the default) keeps the checks:
//                       uniform words, a fill in about 1.3 ms; a rejected run is restarted (it
//                       stops the generator).
//   sampleCount         rng_clk (= clk_sys) cycles between two ring-oscillator samples (SAMPLE_CNT1).
//                       Checked (rawSamples false): 250. The data sheet suggests 20-25 for about 2 ms a
//                       generation (12.12.2), but measured on an RP2350A at 150 MHz the words that pass
//                       the checks are not uniform there: the low 5 bits of 65536 words fell 36..208 % into
//                       32 bins at 25 (and nearly every run failed a check), 87..122 % at 100, 94..106 % at
//                       250 (a fill ~1.3 ms, 1 failed run) - as even as at 500 and 1000. Raw: 25; the
//                       data sheet forbids less than 17 while the von Neumann decorrelator is bypassed
//                       (12.12.5, SAMPLE_CNT1), which rawSamples does.
//   chainLength (0)     which of the four ring-oscillator lengths (CONFIG.RND_SRC_SEL).
namespace Kvasir { namespace Trng {

    enum class Failure : std::uint8_t {
        noEntropy,   // no complete fill in maxRuns runs, each after the first from the block's own reset (SW_RESET)
        busy,   // another draw held the generator for as long as those runs may take
    };

    namespace Detail {
        // The return address is in the function next32() or next64() was inlined into (always_inline): who asked.
        [[noreturn,
          gnu::noinline,
          gnu::cold]] inline void
        drawFailed(Failure failure) {
            KVASIR_DETAIL_FATAL_AT(Kvasir::Panic::Cause::timeout,
                                   KVASIR_DETAIL_CALLER_PC(),
                                   Kvasir::Peripheral::TRNG::Registers<>::VALID::Addr::value,
                                   "no random word from the TRNG: {}",
                                   failure);
        }
    }   // namespace Detail

    template<typename Config_ = void>
    struct Trng {
        struct Config {
            static constexpr bool rawSamples
              = static_cast<bool>(KVASIR_CONFIG_OR(Config_, rawSamples, false));
            static constexpr std::uint32_t sampleCount = static_cast<std::uint32_t>(
              KVASIR_CONFIG_OR(Config_, sampleCount, rawSamples ? 25U : 250U));
            static constexpr std::uint32_t chainLength
              = static_cast<std::uint32_t>(KVASIR_CONFIG_OR(Config_, chainLength, 0U));
        };

        static_assert(Config::chainLength < 4,
                      "the TRNG has four ring-oscillator chain lengths");
        static_assert(!Config::rawSamples || Config::sampleCount >= 17,
                      "with the von Neumann decorrelator bypassed (rawSamples) the sample count "
                      "must not be less "
                      "than 17 (RP2350 datasheet 12.12.5, SAMPLE_CNT1)");

        using Regs = Kvasir::Peripheral::TRNG::Registers<>;

        static constexpr auto powerClockEnable = list(clear(Rp::Block<Regs>::reset));

        static constexpr auto initStepPeripheryConfig = list(
          write(Regs::SAMPLE_CNT1::sample_cntr1, Register::value<Config::sampleCount>()),
          write(Regs::CONFIG::rnd_src_sel, Register::value<Config::chainLength>()),
          write(Regs::DEBUG_CONTROL::vnc_bypass, Register::value<Config::rawSamples ? 1 : 0>()),
          write(Regs::DEBUG_CONTROL::crngt_bypass, Register::value<Config::rawSamples ? 1 : 0>()),
          write(Regs::DEBUG_CONTROL::auto_correlate_bypass,
                Register::value<Config::rawSamples ? 1 : 0>()));

        static constexpr auto initStepPeripheryEnable
          = list(set(Regs::RND_SOURCE_ENABLE::rnd_src_en));

        static constexpr std::size_t wordsPerFill = 6;

        // The longest one run may take. The block "can occasionally take much longer to complete: in excess of 100 times
        // the average" (RP2350 datasheet 12.12.4), and a fill takes 1.3 ms on average at 250 cycles a sample: 200 ms,
        // more in proportion for more cycles, and three runs before the generator counts as dead.
        static constexpr std::chrono::milliseconds runLimit{
          200 * std::max<std::uint32_t>(1U, (Config::sampleCount + 249U) / 250U)};
        static constexpr std::uint32_t maxRuns = 3;
        // runLimit as polls at the chip's fastest clock: a poll is two APB reads of three cycles or more (2.1.4) and
        // four cycles of loop. A slower clock or a slower poll only makes the real time longer.
        static constexpr std::uint32_t cyclesPerPoll = 10;
        static constexpr std::uint64_t runPolls      = Rp::ChipTraits::cpuHzCeiling / 1'000U
                                                     * static_cast<std::uint64_t>(runLimit.count())
                                                     / cyclesPerPoll;
        static_assert(maxRuns * runPolls <= std::numeric_limits<std::uint32_t>::max(),
                      "sampleCount: the longest wait for a fill does not fit a poll count");

        static inline std::uint32_t restarts_{};

        // One draw at a time, from both cores: held over the cache and the fill. Who holds it: 0 nobody, else the core's
        // number + 1 and, for core 1, how often it had been reset by then (Multicore::core1Resets) above that.
        static inline std::atomic<std::uint32_t>              owner_{};
        static inline std::array<std::uint32_t, wordsPerFill> cache_{};
        static inline std::size_t                             left_{};

#ifdef KVASIR_MULTICORE
        static constexpr std::uint32_t ownerBits = 2;

        // core 1's mark now: any other of its marks is that of a core 1 that was reset since
        [[nodiscard]] static std::uint32_t core1Mark_() {
            return 2U | (Multicore::core1Resets.load(std::memory_order_relaxed) << ownerBits);
        }

        [[nodiscard]] static std::uint32_t mark_() {
            return Kvasir::Sio::cpuId() == 0U ? 1U : core1Mark_();
        }
#else
        [[nodiscard]] static std::uint32_t mark_() { return 1U; }
#endif

        [[nodiscard]] static bool tryTake_(std::uint32_t mine) {
            std::uint32_t found = 0;
            if(owner_.compare_exchange_strong(found, mine, std::memory_order_acquire)) {
                return true;
            }
#ifdef KVASIR_MULTICORE
            if(found == 0U || found == 1U || found == core1Mark_()
               || !owner_.compare_exchange_strong(found, mine, std::memory_order_acquire))
            {
                return false;
            }
            // The owner was reset somewhere in its draw: half a cache or half a configuration may be left of it.
            left_ = 0;
            restart();
            return true;
#else
            return false;
#endif
        }

        // The lock with a bound: a fill of the other core is waited for, at most as long as one may take.
        struct Hold {
            bool held{};

            Hold() {
                auto const mine = mark_();
                for(std::uint32_t n = 0; n != maxRuns * runPolls && !held; ++n) {
                    held = tryTake_(mine);
                }
            }

            ~Hold() {
                if(held) { owner_.store(0U, std::memory_order_release); }
            }

            Hold(Hold const&)            = delete;
            Hold& operator=(Hold const&) = delete;
        };

        /// Whether the EHR holds a complete fill.
        [[nodiscard]] static bool ready() { return apply(read(Regs::VALID::ehr_valid)) != 0; }

        /// RNG_ICR: a 1 clears the bit in RNG_ISR (RP2350 datasheet 12.12.5, Table 1375;
        /// AUTOCORR_ERR only by an RNG reset). Every field named, the rest reserved: one store.
        static void clearFindings() {
            apply(set(Regs::RNG_ICR::vn_err,
                      Regs::RNG_ICR::crngt_err,
                      Regs::RNG_ICR::autocorr_err,
                      Regs::RNG_ICR::ehr_valid));
        }

        /// A run that failed an entropy check stops the generator, and AUTOCORR_ERR clears only with
        /// an RNG reset (RP2350 datasheet 12.12.3, 12.12.5 RNG_ICR): soft reset - the two reads after
        /// it are the bootrom's fixed delay (12.12.4.1) - then the configuration again and a new run.
        static void restart() {
            ++restarts_;
            apply(set(Regs::SW_RESET::sw_reset));
            static_cast<void>(apply(read(Regs::SW_RESET::sw_reset)));
            static_cast<void>(apply(read(Regs::SW_RESET::sw_reset)));
            apply(initStepPeripheryConfig);
            clearFindings();
            apply(set(Regs::RND_SOURCE_ENABLE::rnd_src_en));
        }

        /// How many runs failed an entropy check, gave no fill within runLimit or lost their core 1 to a reset, and were
        /// restarted.
        [[nodiscard]] static std::uint32_t restarts() { return restarts_; }

        // Waits for a complete fill, the lock held. A run the block rejected is restarted at once and counts against
        // the same polls. After one that gives nothing for runLimit the block may be held in reset (RESETS): it is
        // released before it is restarted, and RESET_DONE waited for, before which it drops what is written
        // (Rp::Block). Reported, not the image's wait policy: a block that stays in reset gives no fill in this run
        // either, and ends in Failure::noEntropy.
        [[nodiscard]] static bool waitForFill_() {
            for(std::uint32_t run = 0; run != maxRuns; ++run) {
                if(run != 0) {
                    apply(powerClockEnable);
                    static_cast<void>(
                      Register::waitUntil<Chip::ResetDoneBound, Register::OnTimeout::Report>(
                        Register::isSet(Rp::Block<Regs>::resetDone)));
                    restart();
                }
                for(std::uint32_t n = 0; n != runPolls; ++n) {
                    if(ready()) { return true; }
                    if constexpr(!Config::rawSamples) {
                        auto const errors = apply(read(Regs::RNG_ISR::autocorr_err,
                                                       Regs::RNG_ISR::crngt_err,
                                                       Regs::RNG_ISR::vn_err));
                        if(get<0>(errors) || get<1>(errors) || get<2>(errors)) { restart(); }
                    }
                }
            }
            return false;
        }

        // One fill, the lock held.
        [[nodiscard]] static Kvasir::Result<std::array<std::uint32_t,
                                                       wordsPerFill>,
                                            Failure>
        fill_() {
            if(!waitForFill_()) { return std::unexpected{Failure::noEntropy}; }
            std::array<std::uint32_t, wordsPerFill> const words{
              get<0>(apply(read(Regs::EHR_DATA0::ehr_data0))),
              get<0>(apply(read(Regs::EHR_DATA1::ehr_data1))),
              get<0>(apply(read(Regs::EHR_DATA2::ehr_data2))),
              get<0>(apply(read(Regs::EHR_DATA3::ehr_data3))),
              get<0>(apply(read(Regs::EHR_DATA4::ehr_data4))),
              get<0>(apply(read(Regs::EHR_DATA5::ehr_data5)))};   // this read clears the EHR
            clearFindings();
            if constexpr(!Config::rawSamples) {
                // with the checks on, a completed run stops the generator (12.12.3): start the next
                apply(set(Regs::RND_SOURCE_ENABLE::rnd_src_en));
            }
            return words;
        }

        /// One fill of the EHR: six words, 192 bits. Blocks until the fill is complete; with the checks on, a fill
        /// the block rejected is discarded and the wait goes on. Bounded (header comment).
        [[nodiscard]] static Kvasir::Result<std::array<std::uint32_t,
                                                       wordsPerFill>,
                                            Failure>
        fill() {
            Hold const hold;
            if(!hold.held) { return std::unexpected{Failure::busy}; }
            return fill_();
        }

        /// A word from the cached fill, refilling when it is used up.
        [[nodiscard]] static Kvasir::Result<std::uint32_t,
                                            Failure>
        tryNext32() {
            Hold const hold;
            if(!hold.held) { return std::unexpected{Failure::busy}; }
            if(left_ == 0) {
                auto const words = fill_();
                if(!words) { return std::unexpected{words.error()}; }
                cache_ = *words;
                left_  = wordsPerFill;
            }
            return cache_[--left_];
        }

        /// tryNext32() for a caller that cannot go on without the word: a failure panics, at the caller.
        [[nodiscard,
          gnu::always_inline]] static std::uint32_t
        next32() {
            auto const word = tryNext32();
            if(!word) { Detail::drawFailed(word.error()); }
            return *word;
        }

        [[nodiscard,
          gnu::always_inline]] static std::uint64_t
        next64() {
            return (static_cast<std::uint64_t>(next32()) << 32) | next32();
        }
    };

}}   // namespace Kvasir::Trng
