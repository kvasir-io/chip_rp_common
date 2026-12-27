// Host test of the RP2350's SHA-256 driver (Sha256.hpp) and of the boot ROM wrappers that share its block (BootInfo.hpp),
// on the Kvasir SDK's register mock: the block's registers and boot lock 0 with the behaviour of datasheet 12.13 and
// 4.3 behind their addresses (Sha256Silicon.hpp compresses).
// - the digests of another implementation through the registers, whatever the boot ROM left in CSR: no byte swap, a
//   narrower DMA size, an old error, half a block;
// - no digest and no harm: an image that does not list the driver, a lock held elsewhere, a block that stops answering, a
//   word it lost;
// - getPartitionTableInfo() and loadPartitionTable() refuse, the boot ROM not called, while a hash of the image runs and
//   while the other core is in one of them; an engine that starts meanwhile has no digest;
// - updateDma(): what goes by DMA and what does not, an engine used or ended before its DMA (a check), a bus error,
//   abortDma().
// The headers under test are copied beside the stand-ins of sha256_driver/ (CMakeLists.txt): a quoted include looks next
// to the file that has it first.
#include "Sha256.hpp"

#include "BootInfo.hpp"
#include "Sha256Silicon.hpp"
#include "Sha256Vectors.hpp"
#include "harness/PanicCatcher.hpp"
#include "kvasir_test.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

template<>
struct Kvasir::Panic::PanicReaction<Kvasir::Tag::User> {
    using type = Kvasir::Test::CatchPanic;
};

namespace {
using Kvasir::Bootrom::lockRequired;
using Kvasir::Panic::Cause;
using Kvasir::Sha256::Digest;
using Kvasir::Test::recorder;
using Kvasir::Test::test;
using Sha     = Kvasir::Sha256::Sha256<>;
namespace Rom = Kvasir::RomFunctions;

constexpr unsigned csrAt       = 0x400F8000;
constexpr unsigned wdataAt     = csrAt + 0x04;
constexpr unsigned sum0At      = csrAt + 0x08;
constexpr unsigned lock0At     = 0x400E080C;
constexpr unsigned resetAt     = 0x40020000;
constexpr unsigned resetDoneAt = 0x40020008;

constexpr unsigned bswapBit   = 1U << 12U;
constexpr unsigned dmaSize    = 3U << 8U;
constexpr unsigned dmaSize32  = 2U << 8U;
constexpr unsigned errBit     = 1U << 4U;
constexpr unsigned validBit   = 1U << 2U;
constexpr unsigned readyBit   = 1U << 1U;
constexpr unsigned startBit   = 1U << 0U;
constexpr unsigned shaReset   = 1U << 17U;
constexpr unsigned csrAtReset = 0x1206;

/// The chip's one block and its lock.
struct Chip {
    Silicon  core{};
    unsigned csr{csrAtReset & (bswapBit | dmaSize)};   // the fields that hold what is written
    bool     error{};
    int      busy{};    // reads of CSR until the digest of the block is done
    bool     stuck{};   // it never is
    bool     lock0{};
    int      claims{};
    int      releases{};
    unsigned reset{shaReset};

    void word(unsigned w) {
        if(busy != 0) {
            error = true;   // and the word is lost
            return;
        }
        core.word((csr & bswapBit) != 0U ? w : std::byteswap(w));   // the core swaps
        if(core.filled == 0) { busy = 5; }
    }
};

Chip chip{};

/// A test case on a chip as `now`, its registers on the mock.
void onChip(std::string_view name,
            Chip const&      now = Chip{}) {
    test(name);
    chip                    = now;
    Rom::partitionInfoCalls = 0;
    Rom::loadTableCalls     = 0;
    Rom::duringHash         = nullptr;

    auto& csr  = recorder.model(csrAt);
    csr.onRead = [](unsigned) {
        bool const ready = chip.busy == 0;
        if(!ready && !chip.stuck) { --chip.busy; }
        return chip.csr | (chip.error ? errBit : 0U) | (ready ? readyBit : 0U)
             | (ready && chip.core.filled == 0 ? validBit : 0U);
    };
    csr.onWrite = [](unsigned, unsigned w) {
        chip.csr = w & (bswapBit | dmaSize);
        if((w & errBit) != 0U) { chip.error = false; }
        if((w & startBit) != 0U) {
            chip.core.start();
            chip.busy = 0;
        }
        return 0U;
    };
    recorder.model(wdataAt).onWrite = [](unsigned, unsigned w) {
        chip.word(w);
        return 0U;
    };
    for(unsigned i = 0; i < 8U; ++i) {
        // undefined while SUM_VLD is low
        recorder.model(sum0At + (4U * i)).onRead
          = [i](unsigned) { return chip.busy != 0 ? 0xdead'beefU : chip.core.sum[i]; };
    }
    auto& lock  = recorder.model(lock0At);
    lock.onRead = [](unsigned) {
        if(chip.lock0) { return 0U; }
        chip.lock0 = true;
        ++chip.claims;
        return 1U;
    };
    lock.onWrite = [](unsigned, unsigned) {
        chip.lock0 = false;
        ++chip.releases;
        return 0U;
    };
    auto& reset   = recorder.model(resetAt);
    reset.onRead  = [](unsigned) { return chip.reset; };
    reset.onWrite = [](unsigned, unsigned w) {
        chip.reset = w;
        return w;
    };
    recorder.model(resetDoneAt).onRead = [](unsigned) { return ~chip.reset; };
}

/// The same, with the driver's Startup entry run.
void onStartedChip(std::string_view name,
                   Chip const&      now = Chip{}) {
    onChip(name, now);
    chip.reset = 0;
    Sha::runtimeInit();
    chip.claims   = 0;
    chip.releases = 0;
}

std::vector<std::byte> message(std::size_t length) {
    std::vector<std::byte> out(length);
    for(std::size_t i = 0; i < length; ++i) { out[i] = sha256MessageByte(i); }
    return out;
}

/// The known digest of message(length).
Digest known(std::size_t length) {
    auto const* const v = std::ranges::find(sha256Vectors, length, &Sha256Vector::length);
    CHECK(v != sha256Vectors.end());
    return v != sha256Vectors.end() ? digestOf(v->digest) : Digest{};
}

bool hashesRight() { return Sha::hash(message(100)) == known(100); }

void notListed() {
    onChip("the driver not in the Startup list");
    Kvasir::Detail::sha256Driven = false;
    CHECK(!Sha::hash(message(100)).has_value());
    CHECK(chip.claims == 0);
    CHECK(Kvasir::Test::writeCount(wdataAt) == 0U);

    // the lock an image that chained into this one left claimed is no reason to refuse, and not this call's to release
    chip.lock0 = true;
    std::array<std::uint32_t, 8> info{};
    CHECK(Kvasir::Bootrom::getPartitionTableInfo(info.data(), info.size(), 1U) == 8);
    CHECK(Rom::partitionInfoCalls == 1);
    CHECK(chip.lock0 && chip.releases == 0);
    CHECK((chip.reset & shaReset) == 0U);   // the boot ROM's hash needs the block out of reset
}

void startupEntry() {
    onChip("the Startup entry frees lock 0", Chip{.lock0 = true});
    Kvasir::Detail::sha256Driven = false;
    Sha::runtimeInit();
    CHECK(!chip.lock0);
    CHECK(hashesRight());
}

void digests() {
    for(auto const& v : sha256Vectors) {
        onStartedChip("a digest of " + std::to_string(v.length) + " bytes");
        auto const bytes = message(v.length);
        // whatever the boot ROM left
        chip.csr   = 0;
        chip.error = true;
        chip.core.word(1);
        CHECK(Sha::hash(bytes) == digestOf(v.digest));
        CHECK(!chip.lock0 && chip.claims == 1 && chip.releases == 1);
        CHECK(chip.csr == (bswapBit | dmaSize32));
        for(std::size_t const piece : {1U, 7U, 64U, 65U}) {
            Sha::Engine sha{};
            sha.start();
            for(std::size_t at = 0; at < bytes.size(); at += piece) {
                sha.update(std::span{bytes}.subspan(at, std::min(piece, bytes.size() - at)));
            }
            auto const got = sha.finish();
            CHECK(got == digestOf(v.digest));
        }
    }
}

void noDigest() {
    onStartedChip("a block that stops answering");
    {
        Sha::Engine sha{};
        sha.start();
        sha.update(message(64));
        chip.stuck = true;
        sha.update(message(64));
        CHECK(!sha.finish().has_value());
        CHECK(!chip.lock0);
    }
    chip.stuck = false;
    CHECK(hashesRight());

    onStartedChip("a block that stops at the last digest");
    {
        Sha::Engine sha{};
        sha.start();
        sha.update(message(3));
        chip.stuck = true;
        CHECK(!sha.finish().has_value());
        CHECK(!chip.lock0);
    }

    onStartedChip("a word lost: ERR_WDATA_NOT_RDY");
    {
        Sha::Engine sha{};
        sha.start();
        sha.update(message(30));
        chip.error = true;
        CHECK(!sha.finish().has_value());
        CHECK(!chip.lock0);
    }
    CHECK(hashesRight());

    onStartedChip("the lock held elsewhere");
    chip.lock0 = true;
    CHECK(!Sha::hash(message(3)).has_value());
    CHECK(chip.lock0 && chip.releases == 0);
    CHECK(Kvasir::Test::writeCount(csrAt) == 0U && Kvasir::Test::writeCount(wdataAt) == 0U);
}

/// One of the two wrappers: `call`, and how often the boot ROM's function behind it ran.
void bootRomShares(std::string const&          name,
                   std::function<int()> const& call,
                   int const&                  calls,
                   int                         answer) {
    static int  nested{};
    static bool hashedMeanwhile{};
    static auto again = call;
    again             = call;

    onStartedChip(name + " while a hash of the image runs");
    {
        Sha::Engine sha{};
        sha.start();
        auto const bytes = message(100);
        sha.update(std::span{bytes}.first(70));
        CHECK(call() == lockRequired);
        CHECK(calls == 0);
        CHECK(chip.lock0);
        sha.update(std::span{bytes}.subspan(70));
        auto const got = sha.finish();
        CHECK(got == known(100));   // it went on undisturbed
    }
    CHECK(call() == answer);
    CHECK(calls == 1);
    CHECK(!chip.lock0);

    onStartedChip(name + ": an engine that starts meanwhile");
    hashedMeanwhile = true;
    Rom::duringHash = [] {
        CHECK(chip.lock0);
        hashedMeanwhile = Sha::hash(message(3)).has_value();
    };
    CHECK(call() == answer);
    CHECK(!hashedMeanwhile);
    CHECK(Kvasir::Test::writeCount(wdataAt) == 0U);
    CHECK(!chip.lock0);
    CHECK(hashesRight());

    onStartedChip(name + ": the other core calls it too");
    nested          = 0;
    Rom::duringHash = [] {
        Rom::duringHash = nullptr;
        nested          = again();
    };
    CHECK(call() == answer);
    CHECK(nested == lockRequired);
    CHECK(calls == 1);
    CHECK(!chip.lock0);
}

void bootRom() {
    bootRomShares(
      "getPartitionTableInfo()",
      [] {
          std::array<std::uint32_t, 8> info{};
          return Kvasir::Bootrom::getPartitionTableInfo(info.data(), info.size(), 1U);
      },
      Rom::partitionInfoCalls,
      8);
    bootRomShares(
      "loadPartitionTable()",
      [] {
          static std::array<std::uint32_t, Kvasir::Bootrom::partitionWorkareaBytes / 4U> work{};
          return Kvasir::Bootrom::loadPartitionTable(work);
      },
      Rom::loadTableCalls,
      0);
}

/// The DMA of the test: start() notes the transfer, run() carries it out and calls back.
struct Dma {
    enum class Channel { ch0 };

    struct Priority {
        static constexpr int high = 1;
    };

    struct TriggerSource {
        static constexpr int sha256 = 2;
    };

    struct TransferSize {
        static constexpr int size32 = 3;
    };

    static constexpr bool ownsChannel(Channel) { return true; }

    static inline std::span<std::byte const> source{};
    static inline std::function<void()>      callback{};
    static inline int                        starts{};
    static inline bool                       drains{true};   // abort()'s answer
    static inline bool                       halted{};       // CTRL.AHB_ERROR
    static inline int                        aborts{};

    template<Channel,
             Kvasir::DMA::ChannelConfig Config,
             typename F>
    static void start(unsigned         dest,
                      std::byte const* from,
                      std::size_t      words,
                      F&&              f) {
        static_assert(Config.trigger == TriggerSource::sha256 && Config.size == TransferSize::size32
                      && Config.incrementRead && !Config.incrementWrite);
        CHECK(dest == wdataAt);
        CHECK(words % 16U == 0U && chip.core.filled == 0);   // on a block's boundary only (12.13.4)
        CHECK((chip.csr & dmaSize) == dmaSize32);
        source   = {from, words * sizeof(std::uint32_t)};
        callback = std::forward<F>(f);
        ++starts;
    }

    static void run() {
        for(; !source.empty(); source = source.subspan(sizeof(std::uint32_t))) {
            chip.busy = 0;   // the block's request comes when it is ready
            std::uint32_t word{};
            std::memcpy(&word, source.data(), sizeof(word));
            recorder.writeAt<std::uint32_t>(wdataAt, word);
        }
        auto const f = std::exchange(callback, {});
        CHECK(f != nullptr);
        if(f) { f(); }
    }

    /// A bus error after `words`: the channel halts and raises the interrupt of a completion.
    static void runInto(std::size_t words) {
        source = source.first(words * sizeof(std::uint32_t));
        halted = true;
        run();
    }

    template<Channel>
    static bool busError() {
        return halted;
    }

    template<Channel>
    static bool abort() {
        ++aborts;
        halted   = false;
        source   = {};
        callback = {};
        return drains;
    }
};

constexpr auto channel = Dma::Channel::ch0;

/// A message in a buffer of words: aligned for the DMA.
struct Message {
    std::array<std::uint32_t, 1024 / 4> words{};
    std::size_t                         length;

    explicit Message(std::size_t length_) : length{length_} {
        auto const bytes = message(length);
        std::memcpy(words.data(), bytes.data(), bytes.size());
    }

    [[nodiscard]] std::span<std::byte const> bytes() const {
        return std::as_bytes(std::span{words}).first(length);
    }
};

void byDma() {
    for(std::size_t const length : {64U, 100U, 119U, 128U, 129U}) {
        // from the start, and behind a whole block by the CPU
        for(std::size_t const before : {0U, 64U}) {
            onStartedChip("DMA of " + std::to_string(length) + " bytes, " + std::to_string(before)
                          + " by the CPU before");
            Message const m{length};
            Dma::starts = 0;
            bool        done{};
            Sha::Engine sha{};
            sha.start();
            sha.update(m.bytes().first(before));
            sha.updateDma<Dma, channel>(m.bytes().subspan(before), [&done] { done = true; });
            if(length - before >= 64U) {
                CHECK(Dma::starts == 1 && !done);
                Dma::run();
            }
            CHECK(done);
            auto const got = sha.finish();
            CHECK(got == known(length));
            CHECK(!chip.lock0);
        }
    }

    onStartedChip("no DMA: a partial block waits, or the data is not word aligned");
    Dma::starts = 0;
    for(std::size_t const before : {4U, 3U}) {
        Message const m{128};
        bool          done{};
        Sha::Engine   sha{};
        sha.start();
        sha.update(m.bytes().first(before));
        sha.updateDma<Dma, channel>(m.bytes().subspan(before), [&done] { done = true; });
        CHECK(done && Dma::starts == 0);
        auto const got = sha.finish();
        CHECK(got == known(128));
    }
}

/// A bus error halts the channel: `f` runs, finish() has no digest, and channel and block are free for the next. Short by
/// whole blocks (0, 16 words) the block itself has nothing to say: a digest of what came is ready and valid.
void dmaBusError() {
    for(std::size_t const words : {0U, 16U, 21U}) {
        for(std::size_t const length : {128U, 129U}) {
            onStartedChip("a bus error after " + std::to_string(words) + " words of a DMA of "
                          + std::to_string(length) + " bytes");
            Message const m{length};
            Dma::aborts = 0;
            bool        done{};
            Sha::Engine sha{};
            sha.start();
            sha.updateDma<Dma, channel>(m.bytes(), [&done] { done = true; });
            Dma::runInto(words);
            CHECK(done);
            CHECK(!sha.finish().has_value());
            CHECK(!Dma::halted && Dma::aborts == 1);
            CHECK(!chip.lock0);

            bool again{};
            sha.start();
            sha.updateDma<Dma, channel>(m.bytes(), [&again] { again = true; });
            Dma::run();
            CHECK(again && Dma::aborts == 1);
            auto const got = sha.finish();
            CHECK(got == known(length));
            CHECK(!chip.lock0);
        }
    }
}

/// An updateDma() that does not come to its end: abortDma(), finish(), and the block is free for the next.
void dmaGivenUp() {
    for(bool const drains : {true, false}) {
        onStartedChip(drains ? "abortDma()" : "abortDma(), the channel does not come to rest");
        Message const m{128};
        Dma::drains = drains;
        bool        done{};
        Sha::Engine sha{};
        sha.start();
        sha.updateDma<Dma, channel>(m.bytes(), [&done] { done = true; });
        bool const stopped = sha.abortDma<Dma, channel>();
        CHECK(stopped == drains);
        CHECK(!done);
        CHECK(!sha.finish().has_value());
        CHECK(!chip.lock0);
        CHECK(hashesRight());
    }
    Dma::drains = true;

    onStartedChip("abortDma() behind the callback: nothing to give up");
    Message const m{128};
    Sha::Engine   sha{};
    sha.start();
    sha.updateDma<Dma, channel>(m.bytes(), [] {});
    Dma::run();
    bool const stopped = sha.abortDma<Dma, channel>();
    CHECK(stopped);
    auto const got = sha.finish();
    CHECK(got == known(128));
}

/// Whatever uses the engine before its DMA has ended is a check, and the message is not harmed by it.
void usedTooEarly() {
#ifndef KVASIR_TEST_NO_LONGJMP
    auto const causeOf = [](auto&& f) {
        auto const info = Kvasir::Test::panicOf(f);
        return info ? std::optional<Cause>{info->cause} : std::nullopt;
    };
    onStartedChip("the engine used before its DMA has ended");
    Message const m{128};
    Sha::Engine   sha{};
    sha.start();
    CHECK(!causeOf([&] { sha.updateDma<Dma, channel>(m.bytes(), [] {}); }));
    CHECK(causeOf([&] { static_cast<void>(sha.finish()); }) == Cause::checkFailed);
    CHECK(causeOf([&] { sha.start(); }) == Cause::checkFailed);
    CHECK(causeOf([&] { sha.update(m.bytes()); }) == Cause::checkFailed);
    CHECK(causeOf([&] { sha.updateWord(1); }) == Cause::checkFailed);
    CHECK(causeOf([&] { sha.updateDma<Dma, channel>(m.bytes(), [] {}); }) == Cause::checkFailed);
    CHECK(chip.lock0);
    Dma::run();
    std::optional<Digest> got{};
    CHECK(!causeOf([&] { got = sha.finish(); }));
    CHECK(got == known(128));

    onStartedChip("the engine ends before its DMA");
    // in storage of its own: its destructor is left by the panic
    std::allocator<Sha::Engine> storage{};
    Sha::Engine* const          engine = std::construct_at(storage.allocate(1));
    engine->start();
    engine->updateDma<Dma, channel>(m.bytes(), [] {});
    CHECK(causeOf([&] { std::destroy_at(engine); }) == Cause::checkFailed);
    storage.deallocate(engine, 1);
    static_cast<void>(Dma::abort<channel>());
#endif
}
}   // namespace

int main() {
    notListed();
    startupEntry();
    digests();
    noDigest();
    bootRom();
    byDma();
    dmaBusError();
    dmaGivenUp();
    usedTooEarly();
    return Kvasir::Test::report();
}
