#pragma once
// The Serial Wire Debug host's Phy (kvasir_devices kvasir/Swd/Phy.hpp) over the two PIO programs of SwdProgram.hpp,
// without the chip: what it sends are records for the driver's FIFO, what comes back are the sampler's words, and a
// Link moves both - the chip's state machines and DMA channels (PioSwd.hpp), or a simulator of them in a host test
// (tests/swd_phy_core_test.cpp).
//
// The sample point. The sampler takes one sample per clock period from a delay the host sets, and a debug port's
// answer comes back a round trip after the clock edge that asks for it - further than a period at tens of MHz. So
// where the ACK's first bit lies in the samples, and at which delay a bit is read in its middle, is found on the wire
// (train()): a few reads of DPIDR - the one register a port answers after a line reset (IHI 0074E B4.3.3), and which
// it never answers WAIT or FAULT (B4.2.3, B4.2.4) - sampled from every machine cycle at which the ACK's first bit can
// be there, and of the cycles in a row that read it whole the middle one.
//
// "Can be there" is half of the search. The sampler samples the host's request as well, and the request of a DPIDR
// read holds an OK of its own: RnW, A2, A3 are 1, 0, 0 on the wire, what follows them on a line that is pulled up and
// that nobody answers on has the right parity, and what follows them in front of a real answer may have it. So a
// sample counts only where a target can be the one driving: from the falling clock edge of the turnaround period, at
// which the host lets go, to a clock period and the longest round trip behind that period's rising edge, at which a
// target begins ("when the target drives SWDIO, or stops driving it, signal changes are performed on the rising edge
// of SWCLK", B4.3.1). Inside that window a read that is taken a period early or late is no OK - the turnaround in front
// of the ACK reads 1 and so does the ACK's first bit, DPIDR's bit 0 behind it reads 1 (RAO, B2.2.6) - but three
// periods late DPIDR's own bits can look like one: of the runs of cycles that read right, only those that begin within
// a period of the first count, and of those the widest. A bit is held a clock period, so that run is a period wide.
//
// The training runs by itself in front of the first DPIDR read after a line sequence - the line driven high: a line
// reset, the wake-up; a connection begins there, and the port, the wires or the clock may be others - and after every
// step of slower() (the round trip is so many cycles of another clock).
//
// The data phase (Phy.hpp DataPhase). With a second driver program (SwdAfterOkDriverProgram) the core is a
// DataPhasePhy: in DataPhase::afterOk it has that program in the driver's place - the words that differ written over
// the first's while both machines rest (SwdLink::driverWord) - and the sampler at the trained point moved by the
// program's rest (afterOkPointOf). A training always runs on the first program: it is loaded for it and the mode's
// program again behind it. Only a clock shape at which the moved point is within the sampler's reach for every point a
// training can find has the second program (swdAfterOkReaches; PioSwd: 2+1 to 3+3 cycles a bit) - so there is no
// clock at which afterOk is refused.
#include "SwdProgram.hpp"
#include "kvasir/Swd/Phy.hpp"

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <type_traits>

namespace Kvasir { namespace Swd { namespace Detail {

    /// Where the sampler takes a transfer's bits.
    struct SwdSamplePoint {
        unsigned delay{};   ///< the sampler's delay (SwdSamplerProgram::sampleDelay)
        unsigned first{};   ///< the sample the ACK's first bit is in (decode())
        /// What a training found: the machine cycles in a row from which a DPIDR read comes whole (0: none was found,
        /// or none was looked for), and the first of them - counted from the sampler's first sample at delay 0, as
        /// the point itself is `delay` + `first` x the samples' period.
        unsigned width{};
        unsigned from{};
    };

    /// Where a target's answer can lie, in machine cycles from the sampler's first sample at delay 0, for the two
    /// programs as they are loaded (the header comment).
    template<typename Driver, typename Sampler>
    struct SwdWindow {
        static constexpr unsigned period = Driver::cyclesPerBit;
        static_assert(Sampler::cyclesPerSample == period,
                      "the sampler takes a sample a clock period");
        /// That first sample is taken this long before the falling clock edge that begins a transfer: the sampler
        /// has the driver's flag, and its `mov` and first `in` behind it, a cycle sooner than the driver its `set` and
        /// first `out` (SwdProgram.hpp; no clock phase lies between). Measured on the simulated block:
        /// swd_phy_core_test, "where the window lies".
        static constexpr unsigned firstSampleBeforeFall = 1;
        /// The rising clock edge of the turnaround period, a transfer's ninth: a target begins to drive there.
        static constexpr unsigned ackEdge = 8 * period + Driver::lowCycles + firstSampleBeforeFall;
        static constexpr unsigned answerLag = swdAnswerLag;
        /// The first and the last cycle the ACK's first bit is looked for at: the host lets go at the falling edge
        /// in front of ackEdge; the bit is there for a period, at most the longest round trip behind ackEdge. A cycle
        /// of slack at both ends: what the hand-over between the two machines may differ by on a chip.
        static constexpr unsigned ackFrom = ackEdge - Driver::lowCycles - 1;
        static constexpr unsigned ackUntil
          = ackEdge + (period - 1) + Driver::maxRoundTripCycles + answerLag + 1;
        static constexpr unsigned ackCycles = ackUntil - ackFrom + 1;
        static_assert(
          ackFrom >= 3 * period,
          "the window begins behind the request's own OK (RnW, A2, A3: the third to fifth period)");
        /// A cycle is reached with the fewest cycles of delay: by a sample as late as there is, then by delay.
        static constexpr unsigned lastDelay
          = std::min<unsigned>(Sampler::maxSampleDelay,
                               std::max(period - 1, ackUntil - swdLastAckSample * period));

        /// The sampler's delay and the ACK's sample for a cycle: by a sample as late as there is.
        static constexpr SwdSamplePoint pointAt(unsigned at,
                                                unsigned width,
                                                unsigned from) {
            auto const first = std::min(at / period, swdLastAckSample);
            return SwdSamplePoint{.delay = at - first * period,
                                  .first = first,
                                  .width = width,
                                  .from  = from};
        }
    };

    /// Whether the driver of `Shape` (SwdAfterOkShape) reads the ACK of every point a training can find, and the
    /// sampler reaches that point moved by its rest: the program is there for this clock shape at all.
    template<typename Driver,
             typename Sampler,
             typename Shape>
    inline constexpr bool swdAfterOkReaches
      = Shape::fits && Shape::period == Driver::cyclesPerBit
     && Shape::ackSampleCycles > SwdWindow<Driver,
                                           Sampler>::ackUntil
                                   - SwdWindow<Driver,
                                               Sampler>::ackEdge&&
                                       SwdWindow<Driver,
                                                 Sampler>::pointAt(SwdWindow<Driver,
                                                                             Sampler>::ackUntil
                                                                     + Shape::stretchCycles,
                                                                   1,
                                                                   0)
                                         .delay
          <= Sampler::maxSampleDelay;

    /// What moves a burst. Every call returns with both machines at rest.
    template<typename L>
    concept SwdLink = requires(L&                             link,
                               std::span<std::uint32_t const> records,
                               std::uint32_t                  record,
                               std::size_t                    count,
                               std::span<std::uint32_t>       samples,
                               unsigned                       delay,
                               unsigned                       index,
                               std::uint16_t                  word) {
        /// `records` into the driver's FIFO, and as many words out of the sampler's as `samples` holds (two for each
        /// transfer among the records).
        { link.run(records, samples) } -> std::same_as<std::expected<void, PhyFault>>;
        /// The one-word `record` `count` times.
        { link.repeat(record, count, samples) } -> std::same_as<std::expected<void, PhyFault>>;
        /// The sampler's delay from now on.
        { link.sampleDelay(delay) } -> std::same_as<void>;
        /// The driver program's word `index` (from its load offset; a JMP's target relocated already) from now on.
        { link.driverWord(index, word) } -> std::same_as<void>;
        /// The clock a step slower from now on. False: there is none.
        { link.slower() } -> std::same_as<bool>;
    };

    /// `Driver`, `Sampler`: the two programs as they are loaded; `AfterOkDriver`: the driver that clocks a data phase
    /// after an OK only (SwdAfterOkDriverProgram of the same clock shape), or void - then there is no dataPhase();
    /// `MaxRun`: the transfers of one burst (the two buffers are four words a transfer together).
    template<typename Driver,
             typename AfterOkDriver,
             typename Sampler,
             SwdLink     Link,
             std::size_t MaxRun = 256>
    class SwdPhyCore {
        using Window = SwdWindow<Driver, Sampler>;

    public:
        static constexpr std::size_t maxRun = MaxRun;
        /// Idle cycles come as records of this many (SwdProgram.hpp, drive): what a transfer asks for is rounded up.
        static constexpr std::size_t idleRecordPeriods = 33;
        /// The most of them in front of one transfer: what a burst holds beside the transfer itself. Every count a
        /// Transfer can ask for (255: eight records) from a core of nine transfers on; a smaller core gives fewer.
        static constexpr std::size_t idleRecordsMost = MaxRun - 1;
        static_assert(MaxRun >= 2,
                      "a burst holds a transfer and a record of idle cycles in front of it");
        /// The reads of DPIDR a training makes at each delay: all of them whole and equal, or the delay is no good.
        static constexpr unsigned trainingReads = 4;
        static_assert(MaxRun >= trainingReads,
                      "a burst holds a training's reads");

        // ---- where a target's answer can lie (SwdWindow)
        static constexpr unsigned period                = Window::period;
        static constexpr unsigned firstSampleBeforeFall = Window::firstSampleBeforeFall;
        static constexpr unsigned ackEdge               = Window::ackEdge;
        static constexpr unsigned answerLag             = Window::answerLag;
        static constexpr unsigned ackFrom               = Window::ackFrom;
        static constexpr unsigned ackUntil              = Window::ackUntil;
        static constexpr unsigned ackCycles             = Window::ackCycles;
        static constexpr unsigned lastDelay             = Window::lastDelay;

        // ---- the second driver
        static constexpr bool hasAfterOk = !std::is_void_v<AfterOkDriver>;

    private:
        // What loading one over the other relies on: the words the resting machine runs next alike, the same wrap and
        // shift configuration, and a sample point for every one a training can find.
        static consteval bool afterOkFits() {
            if constexpr(hasAfterOk) {
                return AfterOkDriver::offset("top") == Driver::offset("top")
                    && Driver::offset("top") + 2U < Driver::instructions.size()
                    && Driver::instructions[Driver::offset("top") + 1U]
                         == AfterOkDriver::instructions[Driver::offset("top") + 1U]
                    && Driver::instructions[Driver::offset("top") + 2U]
                         == AfterOkDriver::instructions[Driver::offset("top") + 2U]
                    && AfterOkDriver::wrapTarget == Driver::wrapTarget
                    && AfterOkDriver::wrap == Driver::wrap
                    && AfterOkDriver::sidesetCount == Driver::sidesetCount
                    && AfterOkDriver::sidesetOptional == Driver::sidesetOptional
                    && AfterOkDriver::outRight == Driver::outRight
                    && AfterOkDriver::outAutoP == Driver::outAutoP
                    && AfterOkDriver::outThreshold == Driver::outThreshold
                    && swdAfterOkReaches<Driver, Sampler, typename AfterOkDriver::Shape>;
            } else {
                return true;
            }
        }

        static_assert(
          afterOkFits(),
          "the second driver is not loadable over the first, or does not read every sample "
          "point a training can find at this clock shape");

    public:
        /// The sample point of the second driver for the trained point `p`: the same cycle of the ACK's first bit,
        /// `stretchCycles` later - where every bit behind the rest is read in its middle, and the first, which the rest
        /// holds as long, too.
        static constexpr SwdSamplePoint afterOkPointOf(SwdSamplePoint p)
            requires hasAfterOk
        {
            return Window::pointAt(p.delay + p.first * period + AfterOkDriver::stretchCycles,
                                   p.width,
                                   p.from);
        }

        /// `driverBase`: the driver program's load offset. `start`: the sample point until a training found one.
        constexpr SwdPhyCore(Link&          link,
                             unsigned       driverBase,
                             SwdSamplePoint start)
          : link_{link}
          , records_{driverBase}
          , afterOkRecords_{driverBase}
          , point_{start}
          , active_{start} {}

        SwdPhyCore(SwdPhyCore const&)            = delete;
        SwdPhyCore& operator=(SwdPhyCore const&) = delete;

        // ---- the Phy (kvasir/Swd/Phy.hpp)
        /// In records of 33 bits, the last filled up with idle cycles (the line low).
        std::expected<void,
                      PhyFault>
        drive(std::span<std::uint32_t const> words,
              std::size_t                    bits) {
            loadProgram();
            for(std::size_t at = 0; at < bits;) {
                std::size_t used = 0;
                for(; at < bits && used + 2 <= out_.size(); at += 33) {
                    auto const low  = wordAt(words, bits, at);
                    auto const last = bitAt(words, bits, at + 32);
                    // the line driven high is a sequence (a line reset, the wake-up): a connection begins. The line
                    // low is idle cycles, which any access may have in front of it.
                    if(low != 0 || last) { trained_ = false; }
                    auto const record
                      = withRecords([&](auto const& r) { return r.drive(low, last); });
                    out_[used++] = record[0];
                    out_[used++] = record[1];
                }
                if(auto const r = link_.run(std::span{out_}.first(used), {}); !r) { return r; }
            }
            return {};
        }

        [[SWD_HOT]] std::expected<void,
                                  PhyFault>
        transfer(std::span<Transfer const> transfers,
                 std::span<Swd::Answer>    answers) {
            if(!trained_ && !transfers.empty() && transfers.front().request == dpidrRead) {
                train();
            }
            prepare();
            for(std::size_t done = 0; done < transfers.size();) {
                std::size_t n    = 0;
                std::size_t used = 0;
                withRecords([&] [[SWD_HOT]] (auto const& records) {
                    for(; n != MaxRun && done + n != transfers.size(); ++n) {
                        auto const& t = transfers[done + n];
                        // idle cycles in front of it (Transfer::idleBefore): records of 33 periods with the line low,
                        // which the sampler takes nothing of
                        std::size_t const idle
                          = std::min(idleRecordsMost,
                                     (t.idleBefore + idleRecordPeriods - 1U) / idleRecordPeriods);
                        if(used + (2 * idle) + 2 > out_.size()) { break; }
                        for(std::size_t i = 0; i != idle; ++i) {
                            auto const record = records.drive(0, false);
                            out_[used++]      = record[0];
                            out_[used++]      = record[1];
                        }
                        if(t.isRead()) {
                            out_[used++] = records.read(t.request);
                        } else {
                            auto const record = records.write(t.request, t.data);
                            out_[used++]      = record[0];
                            out_[used++]      = record[1];
                        }
                    }
                });
                auto const part    = transfers.subspan(done, n);
                auto const samples = std::span{in_}.first(2 * n);
                if(auto const r = link_.run(std::span{out_}.first(used), samples); !r) { return r; }
                for(std::size_t i = 0; i != n; ++i) {
                    answers[done + i] = answerOf(samples, i, part[i].isRead());
                }
                done += n;
            }
            return {};
        }

        [[SWD_HOT]] std::expected<RunResult,
                                  PhyFault>
        read(std::uint8_t             request,
             std::span<std::uint32_t> data) {
            prepare();
            auto const record = withRecords([&](auto const& r) { return r.read(request); });
            RunResult  result{};
            while(result.good < data.size()) {
                auto const n       = std::min(MaxRun, data.size() - result.good);
                auto const samples = std::span{in_}.first(2 * n);
                if(auto const r = link_.repeat(record, n, samples); !r) {
                    return std::unexpected{r.error()};
                }
                if(Detail::decodeReadRun(samples, active_.first, data.subspan(result.good, n)))
                {
                    result.good += n;
                    continue;
                }
                // one of them was not OK: which, and what it said - transfer by transfer
                for(std::size_t i = 0; i != n; ++i) {
                    auto const answer = answerOf(samples, i, true);
                    if(!answer.ok() || !answer.parityOk) {
                        result.stop = answer;
                        return result;
                    }
                    data[result.good++] = answer.data;
                }
            }
            return result;
        }

        std::expected<RunResult,
                      PhyFault>
        write(std::uint8_t                   request,
              std::span<std::uint32_t const> words) {
            prepare();
            RunResult result{};
            while(result.good < words.size()) {
                auto const n = std::min(MaxRun, words.size() - result.good);
                withRecords([&](auto const& records) {
                    for(std::size_t i = 0; i != n; ++i) {
                        auto const record = records.write(request, words[result.good + i]);
                        out_[2 * i]       = record[0];
                        out_[2 * i + 1]   = record[1];
                    }
                });
                auto const samples = std::span{in_}.first(2 * n);
                if(auto const r = link_.run(std::span{out_}.first(2 * n), samples); !r) {
                    return std::unexpected{r.error()};
                }
                for(std::size_t i = 0; i != n; ++i) {
                    auto const answer = answerOf(samples, i, false);
                    if(!answer.ok()) {
                        result.stop = answer;
                        return result;
                    }
                    ++result.good;
                }
            }
            return result;
        }

        /// The Link's next slower clock, and the sample point for it.
        bool slower() {
            if(!link_.slower()) { return false; }
            retrain();
            return true;
        }

        /// The clock is another (the Link's doing, or its owner's): the sample point is looked for again, now. A port
        /// that answers no DPIDR read just now (it waits for a line reset, or is not there) keeps the sample point it
        /// had until the next DPIDR read. Whether one was found.
        bool retrain() {
            trained_ = false;
            return train();
        }

        /// The clock is another and nobody is to be asked now (the pins are let go: nothing is clocked into a target
        /// nobody talks to): the next DPIDR read looks for the sample point.
        constexpr void untrain() { trained_ = false; }

        // ---- the data phase (Phy.hpp DataPhasePhy)
        /// From the next call on: afterOk with the second driver, always with the first. Every clock this shape has
        /// reaches the second's sample point (swdAfterOkReaches): never refused.
        [[SWD_HOT]] bool dataPhase(DataPhase phase)
            requires hasAfterOk
        {
            if(phase != dataPhase_) {
                dataPhase_ = phase;
                applied_   = false;
            }
            return true;
        }

        [[nodiscard]] constexpr DataPhase dataPhase() const
            requires hasAfterOk
        {
            return dataPhase_;
        }

        // ---- the sample point
        /// Looks for the sample point with reads of DPIDR (the header comment) and takes it. False: from no cycle a
        /// target can answer at was one read whole - nothing answers - and the sample point stays what it was.
        bool train() {
            // on the first driver: the window is its
            loadProgram(false);
            // per cycle of the window: a DPIDR read sampled from there on came whole, every time
            std::array<bool, ackCycles> good{};
            auto const                  record = records_.read(dpidrRead);
            auto const samples = std::span{in_}.first(std::size_t{2} * trainingReads);
            for(unsigned delay = 0; delay <= lastDelay; ++delay) {
                link_.sampleDelay(delay);
                if(!link_.repeat(record, trainingReads, samples)) {
                    restoreAfterTraining();
                    return false;
                }
                for(unsigned first = 0; first <= swdLastAckSample; ++first) {
                    // every cycle once: by the last sample that reaches it, or by the last sample there is
                    if(first != swdLastAckSample && delay >= period) { continue; }
                    auto const at = delay + first * period;
                    if(at < ackFrom || at > ackUntil) { continue; }
                    std::uint32_t value{};
                    bool          all = true;
                    for(std::size_t i = 0; i != trainingReads; ++i) {
                        auto const a
                          = decode(Detail::samples(samples[2 * i], samples[2 * i + 1]), first);
                        all   = all && a.ok() && a.parityOk && (i == 0 || a.data == value);
                        value = a.data;
                    }
                    good[at - ackFrom] = all;
                }
            }
            // the first cycle that reads right is the answer's; of the runs that begin within a period of it the
            // widest, and of equal ones the first
            unsigned earliest = ackCycles;
            unsigned width    = 0;
            unsigned start    = 0;
            for(unsigned at = 0, run = 0; at <= ackCycles; ++at) {
                if(at != ackCycles && good[at]) {
                    ++run;
                    continue;
                }
                if(run != 0) {
                    if(earliest == ackCycles) { earliest = at - run; }
                    if(at - run < earliest + period && run > width) {
                        width = run;
                        start = at - run;
                    }
                }
                run = 0;
            }
            if(width == 0) {
                restoreAfterTraining();
                return false;
            }
            point_ = Window::pointAt(ackFrom + start + (width - 1) / 2, width, ackFrom + start);
            restoreAfterTraining();
            trained_ = true;
            ++trainings_;
            return true;
        }

        /// The sample point a training found (of the first driver).
        [[nodiscard]] constexpr SwdSamplePoint samplePoint() const { return point_; }

        /// The sample point the sampler has for the driver of the data phase as it is now.
        [[nodiscard]] constexpr SwdSamplePoint activeSamplePoint() const {
            return pointFor(dataPhase_);
        }

        /// The same for whoever shows it (Phy.hpp, SampledPhy): counted from the edge the target drives at.
        [[nodiscard]] constexpr std::optional<SampleWindow> sampleWindow() const {
            // what is told fits its members, wherever in the window the point is and however wide it is
            static_assert(ackUntil - ackEdge <= 127 && ackEdge - ackFrom <= 128 && ackCycles <= 255
                          && period <= 255);
            if(!trained_) { return std::nullopt; }
            return SampleWindow{
              .delay = static_cast<std::int8_t>(
                static_cast<int>(point_.delay + point_.first * period) - static_cast<int>(ackEdge)),
              .width        = static_cast<std::uint8_t>(point_.width),
              .cyclesPerBit = static_cast<std::uint8_t>(period)};
        }

        /// Whether the sample point is one a training found since the last line sequence and clock step.
        [[nodiscard]] constexpr bool trained() const { return trained_; }

        /// Trainings that found a sample point.
        [[nodiscard]] constexpr std::uint32_t trainings() const { return trainings_; }

    private:
        /// The read of DPIDR (IHI 0074E B2.2.6: the debug port's register at 0x0)
        static constexpr std::uint8_t dpidrRead = Detail::request(false, true, 0x0);

        static constexpr bool bitAt(std::span<std::uint32_t const> words,
                                    std::size_t                    bits,
                                    std::size_t                    at) {
            return at < bits && ((words[at / 32] >> (at % 32)) & 1U) != 0;
        }

        // the 32 bits from bit `at` on; what lies behind `bits` is the line low
        static constexpr std::uint32_t wordAt(std::span<std::uint32_t const> words,
                                              std::size_t                    bits,
                                              std::size_t                    at) {
            std::uint32_t value{};
            for(unsigned i = 0; i != 32; ++i) {
                if(bitAt(words, bits, at + i)) { value |= 1U << i; }
            }
            return value;
        }

        [[nodiscard,
          SWD_HOT]] constexpr Swd::Answer
        answerOf(std::span<std::uint32_t const> samples,
                 std::size_t                    i,
                 bool                           read) const {
            auto const a
              = decode(Detail::samples(samples[2 * i], samples[2 * i + 1]), active_.first);
            return Swd::Answer{.ack      = a.ack,
                               .parityOk = !read || a.parityOk,
                               .data     = read ? a.data : 0U};
        }

        [[nodiscard]] constexpr SwdSamplePoint pointFor(DataPhase phase) const {
            if constexpr(hasAfterOk) {
                if(phase == DataPhase::afterOk) { return afterOkPointOf(point_); }
            }
            return point_;
        }

        // the driver of the data phase as it is now, and the sampler at its sample point (the first burst sets the
        // one given at construction)
        [[SWD_HOT]] void prepare() {
            loadProgram();
            if(applied_) { return; }
            active_ = pointFor(dataPhase_);
            link_.sampleDelay(active_.delay);
            applied_ = true;
        }

        // a training is over (found or not): the mode's driver, and the sampler at its point
        void restoreAfterTraining() {
            loadProgram();
            active_ = pointFor(dataPhase_);
            link_.sampleDelay(active_.delay);
            applied_ = true;
        }

        // (the check inline: every burst makes it, a program is written only when the data phase changed)
        [[gnu::always_inline]] void loadProgram() { loadProgram(dataPhase_ == DataPhase::afterOk); }

        // The words in which the two drivers differ, written over the one the driver has. Both machines rest: the
        // driver stalled at its `pull` behind "top", a word the two have alike.
        [[gnu::always_inline]] void loadProgram(bool afterOk) {
            if constexpr(hasAfterOk) {
                if(afterOk != afterOkLoaded_) { writeProgram(afterOk); }
            } else {
                static_cast<void>(afterOk);
            }
        }

        [[SWD_HOT]] void writeProgram(bool afterOk) {
            if constexpr(hasAfterOk) {
                if(afterOk) {
                    writeWords(AfterOkDriver::instructions);
                } else {
                    writeWords(Driver::instructions);
                }
                afterOkLoaded_ = afterOk;
            } else {
                static_cast<void>(afterOk);
            }
        }

        template<std::size_t N>
        [[SWD_HOT]] void writeWords(std::array<std::uint16_t,
                                               N> const& words) {
            for(unsigned i = 0; i != N; ++i) {
                if(!sameInBoth(i)) { link_.driverWord(i, relocated(words[i])); }
            }
        }

        static constexpr bool sameInBoth(unsigned i) {
            if constexpr(hasAfterOk) {
                constexpr std::size_t both
                  = std::min(Driver::instructions.size(), AfterOkDriver::instructions.size());
                return i < both && Driver::instructions[i] == AfterOkDriver::instructions[i];
            } else {
                return true;
            }
        }

        // A JMP's target moved to the load offset, as the loader moves it (PioStateMachine relocatedInstructions):
        // opcode 000 in bits 15:13, the address in bits 4:0.
        [[nodiscard]] constexpr std::uint16_t relocated(std::uint16_t word) const {
            if((word >> 13U) != 0U) { return word; }
            return static_cast<std::uint16_t>((word & 0xFFE0U) | ((word + records_.base) & 0x1FU));
        }

        // the records of the driver that is loaded
        template<typename F>
        [[SWD_HOT]] decltype(auto) withRecords(F&& f) const {
            if constexpr(hasAfterOk) {
                if(afterOkLoaded_) { return f(afterOkRecords_); }
            }
            return f(records_);
        }

        struct NoRecords {
            constexpr explicit NoRecords(unsigned) {}
        };

        using AfterOkRecords
          = std::conditional_t<hasAfterOk, RecordsAfterOk<AfterOkDriver>, NoRecords>;

        Link&           link_;
        Records<Driver> records_;
        AfterOkRecords  afterOkRecords_;
        SwdSamplePoint  point_;
        SwdSamplePoint  active_;   // the sampler's, for the driver that is loaded
        DataPhase       dataPhase_{DataPhase::always};
        bool            afterOkLoaded_{};
        bool            trained_{};
        bool            applied_{};
        std::uint32_t   trainings_{};
        // a burst's records (two words for a write or a line record) and its samples (two words a transfer)
        std::array<std::uint32_t, 2 * MaxRun> out_{};
        std::array<std::uint32_t, 2 * MaxRun> in_{};
    };

}}}   // namespace Kvasir::Swd::Detail
