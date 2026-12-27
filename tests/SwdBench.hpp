#pragma once
// The bench of the Serial Wire Debug host's tests (swd_program_test.cpp, swd_phy_core_test.cpp): the two programs of
// pio/SwdProgram.hpp on a simulated PIO block (PioSim.hpp), cycle by cycle, against a debug port that sees nothing but
// the two pins (SwdTargetModel.hpp) and answers a chosen number of cycles after the clock edge - the round trip through
// pads and wire. A test fills `source` with records (read(), write(), drive(), wakeUp(), lineReset()), runs it until
// both machines rest and finds the sampler's words in `sink`, and the wire's edges in the trace.
#include "PioSim.hpp"
#include "SwdTargetModel.hpp"
#include "pio/SwdProgram.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace SwdTest {

using Kvasir::Swd::Detail::Answer;
using Kvasir::Swd::Detail::decode;
using Kvasir::Swd::Detail::Records;
using Kvasir::Swd::Detail::RecordsAfterOk;
using Kvasir::Swd::Detail::samples;
using Kvasir::Swd::Detail::SwdAfterOkDriverProgram;
using Kvasir::Swd::Detail::SwdDriverProgram;
using Kvasir::Swd::Detail::SwdSamplerProgram;
using Kvasir::Swd::Detail::swdTransferSamples;

struct BitStream {
    std::vector<bool> bits;

    void add(std::uint64_t value,
             unsigned      count) {
        for(unsigned i = 0; i < count; ++i) { bits.push_back(((value >> i) & 1U) != 0); }
    }

    void ones(unsigned count) { bits.insert(bits.end(), count, true); }

    void zeros(unsigned count) { bits.insert(bits.end(), count, false); }
};

template<unsigned Low, unsigned High>
struct Bench {
    using Driver  = SwdDriverProgram<Low, High>;
    using AfterOk = SwdAfterOkDriverProgram<Low, High>;   // the data phase after an OK only
    using Sampler = SwdSamplerProgram<Low + High>;

    static constexpr unsigned period    = Low + High;
    static constexpr unsigned clockPin  = 6;
    static constexpr unsigned dataPin   = 9;
    static constexpr unsigned samplerAt = 0;
    static constexpr unsigned driverAt
      = Sampler::instructions.size();   // not at 0: `out pc` needs the base
    static constexpr unsigned driverSm  = 0;
    static constexpr unsigned samplerSm = 1;

    PioSim::Block           block{};
    SwdModel::DebugPort     port{};
    Records<Driver>         records{driverAt};
    RecordsAfterOk<AfterOk> afterOkRecords{driverAt};
    bool     afterOk{};   // the second driver is loaded (loadDriver), its records are made
    unsigned roundTrip{};
    unsigned drainEvery{1};   // the RX FIFO is read every n-th cycle; 0: never
    // A line nobody drives keeps its level (0), or is high from that many cycles on: a pull-up, which makes ones of
    // the periods a host clocks with the line released and no target driving
    unsigned pullUpCycles{};

    std::deque<std::uint32_t>  source{};
    std::vector<std::uint32_t> sink{};

    struct Pending {
        std::uint64_t  at{};
        SwdModel::Line line{};
    };

    std::deque<Pending> pending{};
    SwdModel::Line      target{};
    bool                line{};
    unsigned            undriven{};

    // the trace of the run
    std::vector<std::uint64_t> falls{};
    std::vector<std::uint64_t> rises{};
    std::vector<std::uint64_t>
      hostChanges{};   // cycles from which the host's level or direction is another
    std::vector<std::uint64_t> released{};   // cycles from which the host does not drive
    std::vector<std::uint64_t> taken{};      // ... drives again
    unsigned                   contention{};

    explicit Bench(unsigned roundTripCycles) : roundTrip{roundTripCycles} {
        PioSim::load<Sampler>(block, samplerSm, samplerAt);
        PioSim::load<Driver>(block, driverSm, driverAt);
        auto& driver       = block.machines[driverSm];
        driver.sidesetBase = clockPin;
        driver.outBase     = dataPin;
        driver.outCount    = 1;
        driver.setBase     = dataPin;
        driver.setCount    = 1;
        driver.jmpPin      = dataPin;
        driver.enabled     = true;
        auto& sampler      = block.machines[samplerSm];
        sampler.inBase     = dataPin;
        sampler.y          = swdTransferSamples - 1;   // the host's one-time `out y, 32`
        sampler.enabled    = true;
        block.levels       = 1U << clockPin;   // the clock rests high before the machine drives it
        port.powerOn();
    }

    void sampleDelay(unsigned delay) { block.memory[samplerAt] = Sampler::sampleDelay(delay); }

    // One driver's words in the driver's place (relocated as PioSim::load does), its records from now on. Between
    // bursts only: the driver rests at its `pull`, which both have alike.
    void loadDriver(bool second) {
        auto const put = [this](auto const& words) {
            for(unsigned i = 0; i < words.size(); ++i) {
                auto word = words[i];
                if((word >> 13U) == 0) {
                    word = static_cast<std::uint16_t>((word & 0xFFE0U)
                                                      | (((word & 0x1FU) + driverAt) & 0x1FU));
                }
                block.memory[driverAt + i] = word;
            }
        };
        if(second) {
            put(AfterOk::instructions);
        } else {
            put(Driver::instructions);
        }
        afterOk = second;
    }

    void cycle() {
        while(!pending.empty() && pending.front().at <= block.cycle) {
            target = pending.front().line;
            pending.pop_front();
        }
        bool const hostDrive = ((block.dirs >> dataPin) & 1U) != 0;
        bool const hostLevel = ((block.levels >> dataPin) & 1U) != 0;
        if(hostDrive && target.drive) { ++contention; }
        if(hostDrive) {
            line     = hostLevel;
            undriven = 0;
        } else if(target.drive) {
            line     = target.level;
            undriven = 0;
        } else if(pullUpCycles != 0 && ++undriven >= pullUpCycles) {
            line = true;
        }   // else: the line keeps its level
        bool const clockBefore = ((block.levels >> clockPin) & 1U) != 0;
        block.step((line ? 1U << dataPin : 0U) | (clockBefore ? 1U << clockPin : 0U));

        auto& driver  = block.machines[driverSm];
        auto& sampler = block.machines[samplerSm];
        if(!source.empty() && !driver.tx.full()) {
            driver.tx.push(source.front());
            source.pop_front();
        }
        if(drainEvery != 0 && block.cycle % drainEvery == 0 && !sampler.rx.empty()) {
            sink.push_back(sampler.rx.pop());
        }

        bool const clockAfter = ((block.levels >> clockPin) & 1U) != 0;
        bool const driveAfter = ((block.dirs >> dataPin) & 1U) != 0;
        bool const levelAfter = ((block.levels >> dataPin) & 1U) != 0;
        if(driveAfter != hostDrive) { (driveAfter ? taken : released).push_back(block.cycle); }
        if(driveAfter != hostDrive || (driveAfter && levelAfter != hostLevel)) {
            hostChanges.push_back(block.cycle);
        }
        if(clockBefore && !clockAfter) { falls.push_back(block.cycle); }
        if(!clockBefore && clockAfter) {
            rises.push_back(block.cycle);
            auto const out = port.onRisingEdge(line);
            pending.push_back({block.cycle + roundTrip, out});
        }
    }

    [[nodiscard]] bool atRest() const {
        auto const& driver  = block.machines[driverSm];
        auto const& sampler = block.machines[samplerSm];
        return source.empty() && driver.tx.empty() && driver.stalledNow
            && driver.pc == driverAt + Driver::offset("top") + 1U && sampler.stalledNow
            && sampler.pc == samplerAt && (sampler.rx.empty() || drainEvery == 0)
            && pending.empty();
    }

    // Until both machines rest; false when they do not within the time a burst of that size can take.
    bool run() {
        std::uint64_t const limit = block.cycle + 4096U + (source.size() * 64U * period);
        while(block.cycle < limit) {
            cycle();
            if(atRest()) { return true; }
        }
        return false;
    }

    void clearTrace() {
        falls.clear();
        rises.clear();
        hostChanges.clear();
        released.clear();
        taken.clear();
        sink.clear();
    }

    void read(std::uint8_t requestBits) {
        source.push_back(afterOk ? afterOkRecords.read(requestBits) : records.read(requestBits));
    }

    void write(std::uint8_t  requestBits,
               std::uint32_t data) {
        for(auto const w :
            afterOk ? afterOkRecords.write(requestBits, data) : records.write(requestBits, data))
        {
            source.push_back(w);
        }
    }

    // `stream` in records of 33 bits, the last filled up with idle cycles (the line low, B4.1.4)
    void drive(BitStream stream) {
        while(stream.bits.size() % 33U != 0) { stream.bits.push_back(false); }
        for(std::size_t at = 0; at < stream.bits.size(); at += 33U) {
            std::uint32_t word = 0;
            for(unsigned i = 0; i < 32; ++i) {
                if(stream.bits[at + i]) { word |= 1U << i; }
            }
            auto const last = stream.bits[at + 32U];
            for(auto const w :
                afterOk ? afterOkRecords.drive(word, last) : records.drive(word, last))
            {
                source.push_back(w);
            }
        }
    }

    void idle(unsigned periods) {
        BitStream s;
        s.zeros(periods);
        drive(s);
    }

    // RP2350 datasheet 3.5.1 "Connecting to the SW-DP" = IHI 0074E B5.3.4, then the line reset's two idle cycles (B4.3.3)
    void wakeUp() {
        BitStream s;
        s.ones(8);
        s.add(0x8685'2D95'6209'F392ULL, 64);   // the Selection Alert sequence, its bit 0 first
        s.add(0x19BC'0EA2'E3DD'AFE9ULL, 64);
        s.zeros(4);
        s.add(0x1A, 8);   // the SWD activation code
        s.ones(51);
        s.zeros(2);
        drive(s);
    }

    void lineReset() {
        BitStream s;
        s.ones(51);
        s.zeros(2);
        drive(s);
    }

    [[nodiscard]] std::vector<Answer> answers(unsigned first) const {
        std::vector<Answer> all;
        for(std::size_t i = 0; i + 1 < sink.size(); i += 2) {
            all.push_back(decode(samples(sink[i], sink[i + 1]), first));
        }
        return all;
    }
};

}   // namespace SwdTest
