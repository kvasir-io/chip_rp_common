#pragma once
// The RP DMA controller on the register mock's models, as far as a bus error goes: four channels that start, count,
// end, stop on an error and refuse a start until its flags are cleared. The registers are the generated ones, so the
// same file is the RP2040's and the RP2350's controller.
//   RP2350 datasheet 12.6.7.1 (a bus error halts the channel, which "refuses to start again" until the flags are
//   cleared), 12.6.7.2 (READ_ERROR and WRITE_ERROR may both be set: "You must clear both"), 12.6.7.3 (READ_ADDR is up
//   to two transfers past the failed one), Table 1259 (CTRL_TRIG); RP2040 datasheet Table 125.
#include "RegisterViews.hpp"
#include "chip/rp_common/DMA.hpp"
#include "kvasir_test.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>

namespace Kvasir::Test {
struct SimDma {
    using Regs = Kvasir::Peripheral::DMA::Registers<>;
    using Ctrl = Regs::CH<0>::CTRL_TRIG;

    static constexpr std::size_t channels = 4;

    static constexpr std::uint32_t en          = Ctrl::en.mask;
    static constexpr std::uint32_t busy        = Ctrl::busy.mask;
    static constexpr std::uint32_t ahbError    = Ctrl::ahb_error.mask;
    static constexpr std::uint32_t readFailed  = Ctrl::read_error.mask;
    static constexpr std::uint32_t writeFailed = Ctrl::write_error.mask;
    static constexpr std::uint32_t errorFlags  = readFailed | writeFailed;
    static constexpr std::uint32_t readOnly    = busy | ahbError;

    struct Channel {
        std::uint32_t read{};
        std::uint32_t write{};
        std::uint32_t count{};
        std::uint32_t reload{};
        std::uint32_t ctrl{};
        unsigned      starts{};    // transfers that ran
        unsigned      refused{};   // starts the error flags held back
    };

    std::array<Channel, channels> ch{};
    std::uint32_t                 raw{};       // INTR
    std::uint32_t                 enabled{};   // INTE0
    // called for each transfer that starts: for a driver that waits in the call that started it
    std::function<void(std::size_t)> onStart{};

    [[nodiscard]] std::uint32_t ctrlOf(std::size_t n) const {
        auto const c = ch[n].ctrl;
        return (c & errorFlags) != 0U ? c | ahbError : c;
    }

    void trigger(std::size_t n) {
        auto& c = ch[n];
        if((c.ctrl & en) == 0U || (c.ctrl & busy) != 0U) { return; }
        if((c.ctrl & errorFlags) != 0U) {
            ++c.refused;
            return;
        }
        c.count = c.reload;
        c.ctrl |= busy;
        ++c.starts;
        if(onStart) { onStart(n); }
    }

    // The error flags are write 1 to clear, and a 1 in AHB_ERROR clears both, although it is RO in Table 1259: measured
    // on an RP2350, with EN 0 and 1. An alias write of any bit writes the whole word as it reads, AHB_ERROR's 1 with it,
    // and clears them too.
    void writeCtrl(std::size_t   n,
                   View          v,
                   std::uint32_t w,
                   bool          triggers) {
        auto&      c     = ch[n];
        auto const after = viewed(v, ctrlOf(n), w);
        auto const flags = (after & ahbError) != 0U ? 0U : c.ctrl & errorFlags & ~after;
        c.ctrl           = (after & ~(readOnly | errorFlags)) | flags | (c.ctrl & busy);
        if(triggers) { trigger(n); }
    }

    template<std::size_t N>
    void installChannel() {
        using R    = Regs::CH<N>;
        auto& r    = recorder;
        auto  word = [&]<typename Reg>(Reg, std::uint32_t Channel::* member) {
            r.model(Reg::Addr::value).onRead  = [this, member](unsigned) { return ch[N].*member; };
            r.model(Reg::Addr::value).onWrite = [this, member](unsigned, unsigned w) {
                ch[N].*member = w;
                return w;
            };
        };
        word(typename R::READ_ADDR{}, &Channel::read);
        word(typename R::WRITE_ADDR{}, &Channel::write);
        word(typename R::TRANS_COUNT{}, &Channel::reload);
        r.model(R::TRANS_COUNT::Addr::value).onRead = [this](unsigned) { return ch[N].count; };
        r.model(R::AL1_TRANS_COUNT_TRIG::Addr::value).onWrite = [this](unsigned, unsigned w) {
            ch[N].reload = w;
            if(w != 0U) { trigger(N); }
            return w;
        };
        for(auto const v : views) {
            auto ctrl = [&](std::uint32_t address, bool triggers) {
                r.model(address + offset(v)).onRead  = [this](unsigned) { return ctrlOf(N); };
                r.model(address + offset(v)).onWrite = [this, v, triggers](unsigned, unsigned w) {
                    writeCtrl(N, v, w, triggers);
                    return w;
                };
            };
            ctrl(R::CTRL_TRIG::Addr::value, true);
            ctrl(R::AL1_CTRL::Addr::value, false);
        }
    }

    // after recorder.reset(): the models are gone with it
    void install() {
        auto& r = recorder;
        [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            (installChannel<Is>(), ...);
        }(std::make_index_sequence<channels>{});
        auto acknowledge = [this](unsigned, unsigned w) {
            raw &= ~w;
            return w;
        };
        r.model(Regs::INTR::Addr::value).onRead   = [this](unsigned) { return raw; };
        r.model(Regs::INTR::Addr::value).onWrite  = acknowledge;
        r.model(Regs::INTS0::Addr::value).onRead  = [this](unsigned) { return raw & enabled; };
        r.model(Regs::INTS0::Addr::value).onWrite = acknowledge;
        modelViews(
          Regs::INTE0::Addr::value,
          [this] { return enabled; },
          [this](std::uint32_t w) { enabled = w; });
        r.model(Regs::MULTI_CHAN_TRIGGER::Addr::value).onWrite = [this](unsigned, unsigned w) {
            for(std::size_t n = 0; n != channels; ++n) {
                if((w >> n & 1U) != 0U) { trigger(n); }
            }
            return w;
        };
        r.model(Regs::CHAN_ABORT::Addr::value).onRead  = [](unsigned) { return 0U; };
        r.model(Regs::CHAN_ABORT::Addr::value).onWrite = [this](unsigned, unsigned w) {
            for(std::size_t n = 0; n != channels; ++n) {
                if((w >> n & 1U) != 0U) {
                    ch[n].ctrl &= ~busy;
                    ch[n].count = 0;
                }
            }
            return w;
        };
    }

    // The running transfer ends; step: what READ_ADDR moves per transfer (0: a peripheral's register).
    void complete(std::size_t   n,
                  std::uint32_t step) {
        auto& c = ch[n];
        c.read += c.count * step;
        c.count = 0;
        c.ctrl &= ~busy;
        raw |= 1U << n;
    }

    // A bus error (`flags`: of the read, of the write or of both) after `done` transfers, one more read on its way.
    void busError(std::size_t   n,
                  std::uint32_t flags,
                  std::uint32_t done,
                  std::uint32_t step) {
        auto& c = ch[n];
        c.read += (done + 1U) * step;
        c.count -= done;
        c.ctrl = (c.ctrl & ~busy) | flags;
        raw |= 1U << n;
    }
};
}   // namespace Kvasir::Test
