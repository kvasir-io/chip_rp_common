#pragma once
// A cycle simulator of one PIO block, for host tests of programs whose timing is the point (tests/swd_program_test.cpp).
// It runs the assembled words, several state machines side by side, by the rules of the RP2350 datasheet:
//   - an instruction takes one cycle plus its delay; a stalled one runs again the next cycle and its delay starts only
//     once it got through; its side-set takes place on the first cycle whether it stalls or not (11.2.5, 11.5.1);
//   - what a machine writes to a pin, a direction or an IRQ flag in one cycle is there for everyone from the next;
//     of several machines writing one pin the highest-numbered wins (11.5.6.1);
//   - `in pins`, `wait pin` and `jmp pin` read the pad as it is in the cycle they run (the synchroniser bypassed), or two
//     cycles older (11.5.6.3);
//   - `wait 1 irq` takes the flag it waited for; `irq wait` raises its flag once and stalls until it is down again
//     (11.4.3.2, 11.4.11.2); `jmp x--` branches on X before the decrement (11.4.2.2); `jmp !osre` compares the bits
//     shifted out since the last pull with the pull threshold; `out isr` sets the input count to its bit count
//     (11.4.5.2); `mov isr` / `mov osr` reset theirs (11.4.10.2); a blocking pull or push on an empty or full FIFO
//     stalls and sets the FDEBUG flag (11.4.6.2, 11.4.7.2); autopush as the pseudocode of 11.5.4.1, a stalled `in`
//     sampling again; autopull as that of 11.5.4.2: a refill on every cycle but an `out`'s (delay cycles and stalls
//     included) when the OSR is at its threshold and the TX FIFO holds a word, an `out` on an exhausted OSR a stall
//     (refilling it if it can: never filled and shifted out in one cycle), the refill also in the cycle of the `out`
//     that exhausts it; the stall on an empty FIFO sets FDEBUG TXSTALL (11.7, Table 1040: FDEBUG);
//   - a `wait irq` index `rel` adds the machine's number to its two low bits, modulo 4 (11.4.3.2).
// What the programs under test do not use stops the simulation with a message (`unsupported`): `out exec`,
// `mov exec`, `mov status`, the RX FIFO put/get moves, IRQ flags of another block, `pull` and `mov osr` under
// autopull.
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace PioSim {

[[noreturn]] inline void unsupported(char const* what) {
    std::printf("PioSim: %s is not simulated\n", what);
    std::exit(2);
}

struct Fifo {
    static constexpr unsigned        depth = 4;
    std::array<std::uint32_t, depth> words{};
    unsigned                         count{};

    [[nodiscard]] bool full() const { return count == depth; }

    [[nodiscard]] bool empty() const { return count == 0; }

    void push(std::uint32_t w) { words[count++] = w; }

    std::uint32_t pop() {
        auto const w = words[0];
        for(unsigned i = 1; i < count; ++i) { words[i - 1] = words[i]; }
        --count;
        return w;
    }
};

// What one machine asks of the block in one cycle; applied when every machine has run.
struct Writes {
    std::uint32_t levelMask{};
    std::uint32_t levels{};
    std::uint32_t dirMask{};
    std::uint32_t dirs{};
    std::uint8_t  irqSet{};
    std::uint8_t  irqClear{};
};

struct Machine {
    // ---- configuration (PINCTRL, EXECCTRL, SHIFTCTRL)
    bool     enabled{};
    unsigned wrapTarget{};
    unsigned wrap{31};
    unsigned sidesetBits{};   // with the enable bit of an optional side-set
    bool     sidesetOptional{};
    unsigned sidesetBase{};
    unsigned outBase{};
    unsigned outCount{};
    unsigned setBase{};
    unsigned setCount{};
    unsigned inBase{};
    unsigned jmpPin{};
    bool     outRight{true};
    bool     inRight{true};
    bool     autoPush{};
    bool     autoPull{};
    unsigned pushThreshold{32};
    unsigned pullThreshold{32};
    bool     inputSyncBypass{true};

    // ---- state
    std::uint32_t x{};
    std::uint32_t y{};
    std::uint32_t isr{};
    std::uint32_t osr{};
    unsigned      isrCount{};
    unsigned      osrCount{32};   // empty
    unsigned      pc{};
    unsigned      delayLeft{};
    bool irqRaised{};   // an `irq wait` that has raised its flag and waits for it to go down
    Fifo tx{};
    Fifo rx{};
    bool txStall{};   // FDEBUG, sticky
    bool rxStall{};
    bool stalledNow{};
};

struct Block {
    std::array<std::uint16_t, 32> memory{};
    std::array<Machine, 4>        machines{};
    std::uint32_t                 levels{};   // the output registers
    std::uint32_t                 dirs{};
    std::uint8_t                  irq{};
    std::uint32_t padsOlder{};   // the pads one and two cycles ago, for the synchronisers
    std::uint32_t padsOldest{};
    std::uint64_t cycle{};

    // One cycle of every enabled machine, with `pads` the level of each pad during it.
    void step(std::uint32_t pads) {
        std::array<Writes, 4> writes{};
        for(unsigned m = 0; m < machines.size(); ++m) {
            if(machines[m].enabled) { run(machines[m], m, pads, writes[m]); }
        }
        for(auto const& w : writes) {   // the highest-numbered machine last: its write stays
            levels = (levels & ~w.levelMask) | (w.levels & w.levelMask);
            dirs   = (dirs & ~w.dirMask) | (w.dirs & w.dirMask);
        }
        for(auto const& w : writes) {
            irq = static_cast<std::uint8_t>((irq | w.irqSet) & ~w.irqClear);
        }
        padsOldest = padsOlder;
        padsOlder  = pads;
        ++cycle;
    }

private:
    static std::uint32_t maskOf(unsigned count) {
        return count >= 32 ? 0xFFFF'FFFFU : (1U << count) - 1U;
    }

    static std::uint32_t rotl(std::uint32_t v,
                              unsigned      by) {
        by &= 31U;
        return by == 0 ? v : (v << by) | (v >> (32U - by));
    }

    static void writePins(std::uint32_t& mask,
                          std::uint32_t& values,
                          unsigned       base,
                          unsigned       count,
                          std::uint32_t  value) {
        auto const m = rotl(maskOf(count), base);
        mask |= m;
        values = (values & ~m) | (rotl(value & maskOf(count), base) & m);
    }

    static std::uint32_t reverse(std::uint32_t v) {
        std::uint32_t r = 0;
        for(unsigned i = 0; i < 32; ++i) {
            r = (r << 1U) | (v & 1U);
            v >>= 1U;
        }
        return r;
    }

    /// Autopull on a cycle that is not an `out` (11.5.4.2): an OSR at its threshold takes a waiting TX word.
    static void refill(Machine& sm) {
        if(sm.autoPull && sm.osrCount >= sm.pullThreshold && !sm.tx.empty()) {
            sm.osr      = sm.tx.pop();
            sm.osrCount = 0;
        }
    }

    void run(Machine&      sm,
             unsigned      number,
             std::uint32_t pads,
             Writes&       w) {
        sm.stalledNow = false;
        if(sm.delayLeft != 0) {
            --sm.delayLeft;
            refill(sm);
            return;
        }
        auto const     word      = memory[sm.pc];
        unsigned const op        = (word >> 13U) & 7U;
        unsigned const field     = (word >> 8U) & 0x1FU;
        unsigned const delayBits = 5U - sm.sidesetBits;
        unsigned const delay     = field & ((1U << delayBits) - 1U);
        unsigned const arg       = (word >> 5U) & 7U;
        unsigned const low       = word & 0x1FU;
        unsigned const count     = low == 0 ? 32U : low;

        auto const inputs  = rotl(sm.inputSyncBypass ? pads : padsOldest, 32U - (sm.inBase & 31U));
        unsigned   next    = sm.pc == sm.wrap ? sm.wrapTarget : (sm.pc + 1U) & 31U;
        bool       stalled = false;

        switch(op) {
        case 0:
            {   // JMP
                bool take = false;
                switch(arg) {
                case 0: take = true; break;
                case 1: take = sm.x == 0; break;
                case 2:
                    take = sm.x != 0;
                    --sm.x;
                    break;
                case 3: take = sm.y == 0; break;
                case 4:
                    take = sm.y != 0;
                    --sm.y;
                    break;
                case 5:   take = sm.x != sm.y; break;
                case 6:   // the pin through the same synchroniser as `in` (11.5.6.3)
                    take
                      = (((sm.inputSyncBypass ? pads : padsOldest) >> (sm.jmpPin & 31U)) & 1U) != 0;
                    break;
                default: take = sm.osrCount < sm.pullThreshold; break;
                }
                if(take) { next = low; }
            }
            break;
        case 1:
            {   // WAIT
                bool const     polarity = (arg & 4U) != 0;
                unsigned const source   = arg & 3U;
                if(source == 2) {
                    if((low & 0x18U) != 0 && (low & 0x18U) != 0x10U) {
                        unsupported("wait irq prev/next");
                    }
                    unsigned const flag
                      = (low & 0x10U) != 0 ? (low & 4U) | ((low + number) & 3U) : low & 7U;
                    bool const set = ((irq >> flag) & 1U) != 0;
                    if(set != polarity) {
                        stalled = true;
                    } else if(polarity) {
                        w.irqClear |= static_cast<std::uint8_t>(1U << flag);
                    }
                } else {
                    unsigned const pin = source == 0 ? low
                                       : source == 1 ? (sm.inBase + low) & 31U
                                                     : (sm.jmpPin + low) & 31U;
                    bool const     level
                      = (((sm.inputSyncBypass ? pads : padsOldest) >> pin) & 1U) != 0;
                    stalled = level != polarity;
                }
            }
            break;
        case 2:
            {   // IN
                std::uint32_t source = 0;
                switch(arg) {
                case 0:  source = inputs; break;
                case 1:  source = sm.x; break;
                case 2:  source = sm.y; break;
                case 3:  source = 0; break;
                case 6:  source = sm.isr; break;
                case 7:  source = sm.osr; break;
                default: unsupported("in from a reserved source");
                }
                source &= maskOf(count);
                std::uint32_t const shifted = count == 32 ? source
                                            : sm.inRight
                                              ? (sm.isr >> count) | (source << (32U - count))
                                              : (sm.isr << count) | source;
                unsigned const      total   = sm.isrCount + count > 32 ? 32U : sm.isrCount + count;
                if(sm.autoPush && total >= sm.pushThreshold) {
                    if(sm.rx.full()) {
                        stalled    = true;   // runs again next cycle and samples again
                        sm.rxStall = true;
                    } else {
                        sm.rx.push(shifted);
                        sm.isr      = 0;
                        sm.isrCount = 0;
                    }
                } else {
                    sm.isr      = shifted;
                    sm.isrCount = total;
                }
            }
            break;
        case 3:
            {   // OUT
                if(sm.autoPull && sm.osrCount >= sm.pullThreshold) {
                    if(sm.tx.empty()) {
                        sm.txStall = true;
                    } else {
                        sm.osr      = sm.tx.pop();
                        sm.osrCount = 0;
                    }
                    stalled = true;
                    break;
                }
                std::uint32_t const value = count == 32 ? sm.osr
                                          : sm.outRight ? sm.osr & maskOf(count)
                                                        : sm.osr >> (32U - count);
                sm.osr      = count == 32 ? 0U : sm.outRight ? sm.osr >> count : sm.osr << count;
                sm.osrCount = sm.osrCount + count > 32 ? 32U : sm.osrCount + count;
                switch(arg) {
                case 0: writePins(w.levelMask, w.levels, sm.outBase, sm.outCount, value); break;
                case 1: sm.x = value; break;
                case 2: sm.y = value; break;
                case 3: break;
                case 4: writePins(w.dirMask, w.dirs, sm.outBase, sm.outCount, value); break;
                case 5: next = value & 31U; break;
                case 6:
                    sm.isr      = value;
                    sm.isrCount = count;
                    break;
                default: unsupported("out exec");
                }
                refill(sm);   // the next word as the last bits go (11.5.4.2)
            }
            break;
        case 4:
            {   // PUSH, PULL (the RX FIFO moves of PIO version 1 share the opcode)
                if((word & 0x1FU) != 0) { unsupported("mov to / from the RX FIFO"); }
                bool const pull    = (arg & 4U) != 0;
                bool const ifLevel = (arg & 2U) != 0;
                bool const block   = (arg & 1U) != 0;
                if(pull && sm.autoPull) { unsupported("pull under autopull"); }
                if(pull) {
                    if(ifLevel && sm.osrCount < sm.pullThreshold) { break; }
                    if(sm.tx.empty()) {
                        sm.txStall = true;
                        if(block) {
                            stalled = true;
                        } else {
                            sm.osr      = sm.x;
                            sm.osrCount = 0;
                        }
                    } else {
                        sm.osr      = sm.tx.pop();
                        sm.osrCount = 0;
                    }
                } else {
                    if(ifLevel && sm.isrCount < sm.pushThreshold) { break; }
                    if(sm.rx.full()) {
                        sm.rxStall = true;
                        if(block) {
                            stalled = true;
                            break;
                        }
                    } else {
                        sm.rx.push(sm.isr);
                    }
                    sm.isr      = 0;
                    sm.isrCount = 0;
                }
            }
            break;
        case 5:
            {   // MOV
                unsigned const operation = (word >> 3U) & 3U;
                std::uint32_t  value     = 0;
                switch(low & 7U) {
                case 0:  value = inputs; break;
                case 1:  value = sm.x; break;
                case 2:  value = sm.y; break;
                case 3:  value = 0; break;
                case 6:  value = sm.isr; break;
                case 7:  value = sm.osr; break;
                default: unsupported("mov from status or a reserved source");
                }
                if(operation == 1) { value = ~value; }
                if(operation == 2) { value = reverse(value); }
                if(operation == 3) { unsupported("mov with the reserved operation"); }
                switch(arg) {
                case 0: writePins(w.levelMask, w.levels, sm.outBase, sm.outCount, value); break;
                case 1: sm.x = value; break;
                case 2: sm.y = value; break;
                case 3: writePins(w.dirMask, w.dirs, sm.outBase, sm.outCount, value); break;
                case 5: next = value & 31U; break;
                case 6:
                    sm.isr      = value;
                    sm.isrCount = 0;
                    break;
                case 7:
                    if(sm.autoPull) { unsupported("mov osr under autopull"); }
                    sm.osr      = value;
                    sm.osrCount = 0;
                    break;
                default: unsupported("mov exec");
                }
            }
            break;
        case 6:
            {   // IRQ
                if((low & 0x18U) != 0) { unsupported("irq prev/next/rel"); }
                auto const flag = static_cast<std::uint8_t>(1U << (low & 7U));
                if((arg & 2U) != 0) {
                    w.irqClear |= flag;
                } else if((arg & 1U) != 0) {   // wait: raised once, then until it is down again
                    if(!sm.irqRaised) {
                        w.irqSet |= flag;
                        sm.irqRaised = true;
                        stalled      = true;
                    } else if((irq & flag) != 0) {
                        stalled = true;
                    } else {
                        sm.irqRaised = false;
                    }
                } else {
                    w.irqSet |= flag;
                }
            }
            break;
        default:
            {   // SET
                switch(arg) {
                case 0:  writePins(w.levelMask, w.levels, sm.setBase, sm.setCount, low); break;
                case 1:  sm.x = low; break;
                case 2:  sm.y = low; break;
                case 4:  writePins(w.dirMask, w.dirs, sm.setBase, sm.setCount, low); break;
                default: unsupported("set to a reserved destination");
                }
            }
            break;
        }

        // last, so that it wins over an OUT or SET to the same pin (11.5.1); also on a stalled instruction (11.2.5)
        if(sm.sidesetBits != 0) {
            unsigned side     = field >> delayBits;
            unsigned sidePins = sm.sidesetBits;
            bool     apply    = true;
            if(sm.sidesetOptional) {
                --sidePins;
                apply = ((side >> sidePins) & 1U) != 0;
                side &= (1U << sidePins) - 1U;
            }
            if(apply) { writePins(w.levelMask, w.levels, sm.sidesetBase, sidePins, side); }
        }

        if(op != 3) { refill(sm); }   // an `out` refilled (or stalled) above

        sm.stalledNow = stalled;
        if(!stalled) {
            sm.pc        = next;
            sm.delayLeft = delay;
        }
    }
};

// A program into the block's memory at `offset`, its jumps moved there as a loader does (11.4.2.3: "JMPs need to be
// adjusted based on the program load offset"), and the machine configured from the program's directives.
template<typename Program>
void load(Block&   block,
          unsigned machine,
          unsigned offset) {
    for(unsigned i = 0; i < Program::instructions.size(); ++i) {
        auto word = Program::instructions[i];
        if((word >> 13U) == 0) {
            word
              = static_cast<std::uint16_t>((word & 0xFFE0U) | (((word & 0x1FU) + offset) & 0x1FU));
        }
        block.memory[offset + i] = word;
    }
    if(Program::sidesetPindirs) { unsupported("a side-set of pin directions"); }
    auto& sm      = block.machines[machine];
    sm.wrapTarget = offset + static_cast<unsigned>(Program::wrapTarget);
    sm.wrap       = offset + static_cast<unsigned>(Program::wrap);
    sm.sidesetBits
      = static_cast<unsigned>(Program::sidesetCount) + (Program::sidesetOptional ? 1U : 0U);
    sm.sidesetOptional = Program::sidesetOptional;
    sm.outRight        = Program::outRight;
    sm.inRight         = Program::inRight;
    sm.autoPush        = Program::inAutoP;
    sm.autoPull        = Program::outAutoP;
    sm.pushThreshold   = static_cast<unsigned>(Program::inThreshold);
    sm.pullThreshold   = static_cast<unsigned>(Program::outThreshold);
    sm.pc              = offset;
}

}   // namespace PioSim
