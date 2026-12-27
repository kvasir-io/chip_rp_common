#pragma once
// The DMA held off the flash while XIP is off (XipControl.hpp XipDisabler: every erase, program, direct-mode command
// and boot ROM flash call). In direct mode the XIP window is disconnected and "attempting to access it generates a bus
// fault" (RP2350 datasheet 12.14.5, md l.66203; 5.4.8.10, md l.22289, names the DMA): a channel that reads its source
// from flash halts there, and up to four words of something else have gone to its destination before it does. Under a
// page program it can also leave the QMI in direct mode with BUSY set for good, which only a reset ends. (Both measured
// on an RP2350; the RP2040 has not been measured.) Masked interrupts and a parked core 1 do not hold a channel back.
//
// So the busy channels that can get to the XIP window are paused first: those whose read or write address is in it, and
// those that chain to such a channel, however far. The others go on. A pause is CTRL.EN cleared, "BUSY will stay high
// while paused" (Table 1259), and the channel goes on where it was when EN is set again. What a channel paused for a
// whole erase feeds runs dry: its driver's deadline judges that.
//
// Not seen: a channel whose next addresses come out of a control block that another channel loads
// (DmaBase::startControlBlocks), while neither names the flash yet. So: no control blocks that name flash, or lie in it,
// during a flash operation. Nor the XIP stream (Xip.hpp), which is not a DMA channel. And a trigger that comes to a
// channel while it is paused is ignored: one that triggers itself (TRANS_COUNT.MODE TRIGGER_SELF, RP2350), and a ring
// whose other channel ends within about one flash read, can stand still afterwards.
#include "chip/PinConfig.hpp"
#include "chip/RpTraits.hpp"
#include "core/Barrier.hpp"
#include "peripherals/DMA.hpp"
#include "peripherals/RESETS.hpp"

#include <cstdint>
#include <kvasir/Register/Memory.hpp>
#include <kvasir/Register/Register.hpp>
#include <kvasir/Util/attributes.hpp>

namespace Kvasir { namespace Flash { namespace Detail {
    struct DmaFlashPause {
    private:
        using Regs = Kvasir::Peripheral::DMA::Registers<>;
        template<unsigned N>
        using CtrlOf = typename Regs::template CH<N>::AL1_CTRL;   // CTRL without its trigger
        template<unsigned N>
        using ReadOf = typename Regs::template CH<N>::READ_ADDR;
        template<unsigned N>
        using WriteOf = typename Regs::template CH<N>::WRITE_ADDR;

        static constexpr unsigned channelCount = PinConfig::DmaTraits<Chip::part>::channelCount;

        using Ctrl  = Register::Array<CtrlOf, channelCount>;
        using Read  = Register::Array<ReadOf, channelCount>;
        using Write = Register::Array<WriteOf, channelCount>;
        using Bits  = typename Regs::template CH<0>::CTRL_TRIG;   // whose fields the SVD names

        static constexpr std::uint32_t en   = Bits::en.mask;
        static constexpr std::uint32_t busy = Bits::busy.mask;
        // Written as 0, always: a 1 in any of them clears an error (AHB_ERROR's clears both of the others). A channel's
        // error stays then, one that comes between a read of CTRL and the write behind it too.
        static constexpr std::uint32_t errorFlags
          = Bits::ahb_error.mask | Bits::read_error.mask | Bits::write_error.mask;

        // A channel's transfers that were issued before EN went are not revoked (12.6.8.3), and nothing tells when they
        // are done: BUSY stays. READ_ADDR is at most 3 transfers past a failed one and WRITE_ADDR 5 (Table 1259), so no
        // more than that are on their way. The bus answers a port's reads in turn: each uncached read of the core's own
        // waits for the one in front of it there. Measured on an RP2350: without them wrong words and no bus error at a
        // slow SCK, two for each port are enough at any. The RP2350's cache has two ports, "odd and even cache lines of
        // 8-byte granularity" (4.4, md l.19944).
        static constexpr unsigned drainReads = 6;
        static constexpr unsigned banks      = 2;
        static constexpr unsigned lineBytes  = 8;

        // where an access fails while XIP is off. RP2350: 0x10000000 to 0x1fffffff, all of it XIP (Table 10); RP2040:
        // the four windows up to 0x13ffffff (2.2.2), behind them XIP_CTRL, the cache as SRAM and the SSI
        [[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] static bool inXip(std::uint32_t address) {
#ifdef KVASIR_CHIP_RP2350
            return (address >> 28U) == 1U;
#else
            return (address >> 26U) == 4U;
#endif
        }

        // `n` itself, or a channel it starts when it is done
        [[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] static bool reachesXip(unsigned n) {
            for(unsigned step = 0; step != channelCount && n < channelCount; ++step) {
                if(inXip(Read::readWhole(n)) || inXip(Write::readWhole(n))) { return true; }
                unsigned const next = Register::extract(Bits::chain_to, Ctrl::readWhole(n));
                if(next == n) { return false; }   // chained to itself: to none
                n = next;
            }
            return false;
        }

        // Waits for the transfers on their way (drainReads). `giveBack`: a paused channel that ends meanwhile is enabled
        // again at once, so that the one it chains to can start it; the next look finds it if it runs.
        [[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] void drain(bool giveBack) {
            Kvasir::Core::dsb();
            for(unsigned i = 0; i != drainReads * banks; ++i) {
                (void)Kvasir::Memory::load<std::uint32_t>(Rp::ChipTraits::xipUncachedBase
                                                          + (i % banks) * lineBytes);
                for(unsigned n = 0; giveBack && (paused >> n) != 0U; ++n) {
                    if((paused >> n & 1U) == 0U) { continue; }
                    std::uint32_t const c = Ctrl::readWhole(n);
                    if((c & busy) != 0U) { continue; }
                    Ctrl::writeWhole(n, (c & ~errorFlags) | en);
                    paused &= ~(1U << n);
                }
            }
            Kvasir::Core::dsb();
        }

        std::uint32_t paused{};   // a bit per channel

    public:
        /// Interrupts masked by the caller, core 1 parked since the XipDisabler's construction (Multicore.hpp
        /// Core1Lockout): nobody starts a channel or writes its CTRL between the look here and XIP off. What core 1
        /// started before it was parked is seen.
        /// Twice without a resume() between is once.
        [[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] void pause() {
            // a block in reset has no channel running
            if(get<0>(apply(read(Kvasir::Peripheral::RESETS::Registers<>::RESET_DONE::dma))) == 0)
            {
                return;
            }
            // The channels go on while they are looked at: one seen idle is started by one that ends before its own
            // turn (12.6.3.2; "the chainee becomes active on the next cycle", RP2350-E8), and so is a paused one's
            // chainee when its last transfers are done. So: another look after each find and its transfers, and as
            // many without a find as there are chain links to flash, plus one - each can hide one link.
            // A disabled channel "will ignore triggers" (Table 1259, EN), so one that is started again and again is found
            // once and stays. Channels in a ring can hide for longer, if one of them ends in every look just before its
            // turn: that is what the last step below is for.
            unsigned quiet = 0;
            for(unsigned look = 0; look != 4 * channelCount; ++look) {
                bool     found = false;
                unsigned links = 0;
                for(unsigned n = 0; n != channelCount; ++n) {
                    std::uint32_t const c = Ctrl::readWhole(n);
                    if((c & (busy | en)) == 0U || !reachesXip(n)) { continue; }
                    if(Register::extract(Bits::chain_to, c) != n) { ++links; }
                    // EN 0: paused already, here or by its owner
                    if((c & (busy | en)) != (busy | en)) { continue; }
                    found = true;
                    Ctrl::writeWhole(n, c & ~(errorFlags | en));
                    if(Register::extract(Bits::busy, Ctrl::readWhole(n)) != 0U) {
                        paused |= 1U << n;
                    } else {
                        Ctrl::writeWhole(n, c & ~errorFlags);   // it ended in between
                    }
                }
                if(found) {
                    drain(true);
                    quiet = 0;
                } else if(quiet++ == links) {
                    if(links == 0) { return; }
                    break;
                }
            }
            // With chains, or after so many finds: EN off on every channel that leads to flash, idle ones too. Nothing can
            // start one of them after that; under a page program one that runs can stop the chip. A trigger that comes
            // now is lost: of a ring that hid until here, and of a list of control blocks whose channel ends in this
            // last wait. It stands still then: its driver's deadline sees that. The bound calculated,
            // not measured: about 0.4 ms at 150 MHz, 4 ms with the flash at the boot ROM's divider.
            for(unsigned n = 0; n != channelCount; ++n) {
                std::uint32_t const c = Ctrl::readWhole(n);
                if((c & en) == 0U || !reachesXip(n)) { continue; }
                Ctrl::writeWhole(n, c & ~(errorFlags | en));
                paused |= 1U << n;
            }
            drain(false);
        }

        /// XIP is on again. The idle ones first: one that runs can end at once and start one of them.
        [[KVASIR_RAM_FUNC_INLINE_ATTRIBUTES]] void resume() {
            // no list to iterate over: it would lie in flash
            for(unsigned step = 0; step != 2; ++step) {
                std::uint32_t const skip = step == 0 ? busy : 0U;
                for(unsigned n = 0; (paused >> n) != 0U; ++n) {
                    if((paused >> n & 1U) == 0U) { continue; }
                    std::uint32_t const c = Ctrl::readWhole(n);
                    if((c & skip) != 0U) { continue; }
                    Ctrl::writeWhole(n, (c & ~errorFlags) | en);
                    paused &= ~(1U << n);
                }
            }
        }
    };
}}}   // namespace Kvasir::Flash::Detail
