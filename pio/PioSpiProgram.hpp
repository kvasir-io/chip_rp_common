#pragma once
// The program of chip_rp_common PioSpiQueued.hpp and the choice of its sample cycle, apart from the driver so the host
// tests (tests/pio_spi_program_test.cpp) build them without a chip: SPI mode 3 (SCK idles high; out on the falling
// edge, latched on the rising one), MSB first, CyclesPerBit machine cycles a bit (3 to 16; of an odd count the low
// phase is the shorter half), each bit sampled during the next one.
#include "Asm.hpp"

#include <chrono>
#include <cstdint>
#include <ratio>

namespace Kvasir { namespace SPI { namespace Detail {

    /// The shift setup the program is written for (PioSpiQueued's SmConfig and the host tests take it from here): MSB
    /// first both ways, one 8-bit frame from each TX FIFO word (bits 31..24) and into bits 7..0 of each RX word.
    struct PioSpiShift {
        static constexpr bool     autopull      = true;
        static constexpr unsigned pullThreshold = 8;
        static constexpr bool     outShiftRight = false;
        static constexpr bool     autopush      = true;
        static constexpr unsigned pushThreshold = 8;
        static constexpr bool     inShiftRight  = false;
    };

    /// SCK low for the first `lowCycles` of a bit (MOSI changes with the falling edge, so this is MOSI's setup before
    /// the rising edge), high for the rest: an even count splits evenly, an odd one gives the high phase the extra one.
    consteval unsigned pioSpiLowCycles(unsigned cyclesPerBit) { return cyclesPerBit / 2U; }

    /// SPI mode 3, MSB first, CyclesPerBit cycles a bit. X counts the bits; bit 0 has no sample, bit k samples
    /// bit k - 1 `Lag` cycles after that bit's falling edge, during bit k (Lag - CyclesPerBit = 1 .. CyclesPerBit - 2
    /// cycles after bit k's falling edge: in its low phase, at its rising edge or in its high phase), the tail the last
    /// bit at Lag + 1. At four cycles a bit the words are those of the program's first version (Lag 5 and 6).
    template<unsigned CyclesPerBit, unsigned Lag>
    struct PioSpiProgram : Kvasir::Pio::Program<Kvasir::Pio::assemble([](Kvasir::Pio::Asm& a) {
        using namespace Kvasir::Pio;
        constexpr unsigned low  = pioSpiLowCycles(CyclesPerBit);
        constexpr unsigned high = CyclesPerBit - low;
        constexpr unsigned at   = Lag - CyclesPerBit;   // the sample's cycle within the next bit
        a.sideSet(1);                                   // SCK
        a.wrapTarget();
        a.label("idle");
        // The OSR is empty here (the last frame shifted out, or a restart), so autopull takes the bit count as
        // soon as start() pushes it - an explicit `pull` would be a no-op on the full OSR (with autopull on).
        a.wait(1, Wait::irq, 0, IrqMode::rel).side(1);   // start()'s go
        a.out(Out::x, 32).side(1);   // X = the bit count - 1; the next `out` autopulls a frame
        a.out(Out::pins, 1).side(0).delay(low - 1);   // bit 0: falling edge, MOSI
        a.jmp(Cond::xDec, "loop")
          .side(1)
          .delay(high - 1);   // rising edge (a transfer is >= 8 bits: taken)
        a.label("loop");
        if constexpr(at < low) {
            a.out(Out::pins, 1).side(0).delay(at - 1);       // bit k: falling edge, MOSI
            a.in(In::pins, 1).side(0).delay(low - at - 1);   // MISO of bit k - 1
            a.nop().side(1).delay(high - 2);                 // rising edge
        } else {
            a.out(Out::pins, 1).side(0).delay(low - 1);   // bit k: falling edge, MOSI
            if constexpr(low < at) {                      // (no `>` inside the template argument)
                a.nop().side(1).delay(at - low - 1);      // rising edge
            }
            a.in(In::pins, 1).side(1).delay(CyclesPerBit - at - 2);   // MISO of bit k - 1
        }
        a.jmp(Cond::xDec, "loop").side(1);
        a.nop().side(1).delay(at);   // after the last bit SCK stays high
        a.in(In::pins, 1).side(1);   // MISO of the last bit, Lag + 1 cycles after its falling edge
        a.wrap();
    })> {
        static_assert(
          CyclesPerBit >= 3 && CyclesPerBit <= 16,
          "PioSpiProgram: 3 to 16 machine cycles a bit (a bit needs `out`, `in` and `jmp`; the "
          "delay fields hold 15)");
        static_assert(Lag > CyclesPerBit && Lag + 2 <= 2 * CyclesPerBit,
                      "PioSpiProgram: the sample of bit k - 1 lies in bit k, behind its `out` and "
                      "before its `jmp`");
        static constexpr unsigned cyclesPerBit     = CyclesPerBit;
        static constexpr unsigned lowCycles        = pioSpiLowCycles(CyclesPerBit);
        static constexpr unsigned sampleCycles     = Lag;
        static constexpr unsigned lastSampleCycles = Lag + 1;
    };

    /// A time on the MISO round trip's scale (the round trips are whole nanoseconds, a machine cycle is not).
    using PioSpiPicoseconds = std::chrono::duration<std::uint64_t, std::pico>;

    /// The sample cycle for a board at `clockHz` and `cyclesPerBit` cycles a bit: Lag = cyclesPerBit + 1 ..
    /// 2 * cyclesPerBit - 2 cycles after a bit's falling edge, inside the window its round trip leaves - from the
    /// longest round trip to the next falling edge plus the shortest, 2 ns kept free each side - nearest the window's
    /// middle; 0 when none is inside.
    consteval unsigned pioSpiSampleLag(std::uint64_t            clockHz,
                                       unsigned                 cyclesPerBit,
                                       std::chrono::nanoseconds roundTripMin,
                                       std::chrono::nanoseconds roundTripMax) {
        if(clockHz == 0 || cyclesPerBit < 3 || roundTripMin.count() < 0
           || roundTripMax < roundTripMin)
        {
            return 0;
        }
        auto const cycle  = PioSpiPicoseconds{1'000'000'000'000ULL / clockHz};
        auto const margin = PioSpiPicoseconds{std::chrono::nanoseconds{2}};
        auto const lo     = PioSpiPicoseconds{roundTripMax} + margin;
        auto const hiPlus = PioSpiPicoseconds{roundTripMin} + cyclesPerBit * cycle;   // + one bit
        if(hiPlus < margin) { return 0; }
        auto const hi       = hiPlus - margin;
        unsigned   best     = 0;
        auto       bestDist = PioSpiPicoseconds::max();
        for(unsigned lag = cyclesPerBit + 1; lag + 2 <= 2 * cyclesPerBit; ++lag) {
            auto const t = lag * cycle;
            if(t < lo || t > hi) { continue; }
            auto const twice = 2U * t;
            auto const dist  = twice > lo + hi ? twice - (lo + hi) : (lo + hi) - twice;
            if(dist < bestDist) {
                best     = lag;
                bestDist = dist;
            }
        }
        return best;
    }

}}}   // namespace Kvasir::SPI::Detail
