// Multicore: the launch handshake against a core 1 that does not play along (Multicore.hpp launchCore1).
#include "chip/rp_common/Multicore.hpp"

#include "kvasir_test.hpp"

#include <cstdint>
#include <deque>
#include <type_traits>
#include <vector>

namespace {
using namespace Kvasir::Test;
using Sio = Kvasir::Peripheral::SIO::Registers<0>;

struct TooManyPolls {};

// core 1 as core 0 sees it through the FIFO
struct Core1 {
    enum class Kind : std::uint8_t {
        echoes,   // the boot ROM's loop
        silent,   // takes the words, answers nothing
        full,     // takes nothing: its inbox stays full
        wrong,    // answers with words of its own
    };

    std::deque<std::uint32_t>  toCore0{};
    std::vector<std::uint32_t> got{};
    unsigned                   polls{};

    void install(Kind     kind,
                 unsigned limit) {
        *this = {};
        recorder.reset();
        recorder.model(Sio::FIFO_ST::Addr::value).onRead = [this, kind, limit](unsigned) {
            if(++polls > limit) { throw TooManyPolls{}; }
            return (kind != Kind::full ? Sio::FIFO_ST::rdy.mask : 0U)
                 | (toCore0.empty() ? 0U : Sio::FIFO_ST::vld.mask);
        };
        recorder.model(Sio::FIFO_WR::Addr::value).onWrite = [this, kind](unsigned, unsigned w) {
            got.push_back(w);
            if(kind == Kind::echoes) { toCore0.push_back(w); }
            if(kind == Kind::wrong) { toCore0.push_back(w + 1U); }
            return w;
        };
        recorder.model(Sio::FIFO_RD::Addr::value).onRead = [this](unsigned) {
            auto const w = toCore0.front();
            toCore0.pop_front();
            return w;
        };
    }
};

enum class Launch : std::uint8_t { started, refused, pollsOnAndOn };

Core1 core1;

constexpr unsigned budget = 100;

Launch launch(Core1::Kind kind) {
    // a poll of the budget costs a few looks at the FIFO's state at most
    core1.install(kind, 10U * budget);
    try {
        return Kvasir::Multicore::launchCore1(0x1000'0100U, 0x2004'0000U, 0x1000'0000U, budget)
               ? Launch::started
               : Launch::refused;
    } catch(TooManyPolls) { return Launch::pollsOnAndOn; }
}

// The handshake's words left the FIFO interrupt pending: its last register access drops that, whatever its outcome.
bool endsWithFifoIrqDropped() {
    using FifoIrq   = std::decay_t<decltype(Kvasir::Sio::Detail::fifoIrq<0, Kvasir::Interrupt>())>;
    auto const last = recorder.actions.back();
    recorder.actions.clear();
    apply(Kvasir::Nvic::makeClearPending(FifoIrq{}));
    return recorder.actions == std::vector<Recorder::Action>{last};
}

void handshake() {
    test("launch: core 1 echoes");
    CHECK(launch(Core1::Kind::echoes) == Launch::started);
    CHECK(endsWithFifoIrqDropped());
    CHECK(
      (core1.got == std::vector<std::uint32_t>{0, 0, 1, 0x1000'0000U, 0x2004'0000U, 0x1000'0101U}));
    test("launch: core 1 is silent");
    CHECK(launch(Core1::Kind::silent) == Launch::refused);
    CHECK(endsWithFifoIrqDropped());
    test("launch: core 1's inbox stays full");
    CHECK(launch(Core1::Kind::full) == Launch::refused);
    CHECK(endsWithFifoIrqDropped());
    test("launch: core 1 answers with words of its own");
    CHECK(launch(Core1::Kind::wrong) == Launch::refused);
    CHECK(endsWithFifoIrqDropped());
}
}   // namespace

int main() {
    handshake();
    return report();
}
