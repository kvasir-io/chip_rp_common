// Host test of Sha256Engine.hpp, a SHA-256 message on a block that compresses and does no more, on a model of the
// RP2350's (datasheet 12.13): one state for the chip, sixteen words a block, ready again only when asked in between, a
// word written unasked lost and flagged, the lock that says whose it is.
// - the padding and the partial block: another implementation's digests for every length class around the block size
//   (Sha256Vectors.hpp), in updates of many sizes and from every alignment, a million 'a';
// - whole blocks go to the hardware as they lie: one question for readiness per block, sixteen words;
// - one user at a time: a second engine gets nothing and disturbs nothing, the block is given back by finish(), by the
//   engine's end, and after an error;
// - a block that does not answer, or lost a word: no digest, and no further wait - whichever block of the message it
//   stops at, the padding's included;
// - the length behind the padding: sixty-four bits of it;
// - blocks handed to a DMA channel, and none with a partial block waiting: its bytes would come behind them.
#include "Sha256Engine.hpp"
#include "Sha256Silicon.hpp"
#include "Sha256Vectors.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace {
using Kvasir::Sha256::blockBytes;
using Kvasir::Sha256::Digest;

int failures{};
int checks{};

void check(bool             good,
           std::string_view what) {
    ++checks;
    if(!good) {
        ++failures;
        std::printf("FAIL: %.*s\n", static_cast<int>(what.size()), what.data());
    }
}

constinit Silicon chip{};

struct Block {
    static bool claim() {
        if(chip.claimed) { return false; }
        chip.claimed = true;
        ++chip.claims;
        return true;
    }

    static void release() {
        check(chip.claimed, "only a claimed block is released");
        chip.claimed = false;
        ++chip.releases;
    }

    static void begin() {
        ++chip.begins;
        chip.start();
    }

    static bool ready() {
        ++chip.asked;
        if(chip.deafAfter && chip.asked > *chip.deafAfter) { return false; }
        chip.room = 16;
        return true;
    }

    static void put(std::uint32_t word) {
        ++chip.written;
        if(chip.room == 0) {
            chip.lost = true;
            return;
        }
        --chip.room;
        chip.word(word);
    }

    static std::optional<Digest> digest() {
        if(chip.mute || chip.lost) { return std::nullopt; }
        Digest out{};
        for(std::size_t i = 0; i < out.size(); ++i) {
            out[i] = static_cast<std::byte>((chip.sum[i / 4U] >> (24U - (8U * (i % 4U)))) & 0xffU);
        }
        return out;
    }
};

using Engine = Kvasir::Sha256::Engine<Block>;
static_assert(!std::is_copy_constructible_v<Engine> && !std::is_move_constructible_v<Engine>
              && !std::is_copy_assignable_v<Engine> && !std::is_move_assignable_v<Engine>);

/// The engine as its DMA user sees it: the driver's updateDma(), its channel a loop.
struct DmaEngine : Engine {
    std::size_t byDma{};

    void updateDma(std::span<std::byte const> data) {
        byDma = handOver(data.size());
        for(std::size_t at = 0; at < byDma; at += sizeof(std::uint32_t)) {
            if(at % blockBytes == 0) { chip.room = 16; }   // the block's request, a block at a time
            std::uint32_t word{};
            std::memcpy(&word, data.subspan(at).data(), sizeof(word));
            Block::put(word);
        }
        update(data.subspan(byDma));
    }
};

std::vector<std::byte> message(std::size_t length) {
    std::vector<std::byte> out(length);
    for(std::size_t i = 0; i < length; ++i) { out[i] = sha256MessageByte(i); }
    return out;
}

std::optional<Digest> hashed(std::span<std::byte const> bytes,
                             std::size_t                piece = 1U << 20U) {
    Engine sha{};
    sha.start();
    while(!bytes.empty()) {
        auto const n = std::min(piece, bytes.size());
        sha.update(bytes.first(n));
        bytes = bytes.subspan(n);
    }
    return sha.finish();
}

void lengthClasses() {
    for(auto const& v : sha256Vectors) {
        auto const name = std::to_string(v.length) + " bytes";
        auto const want = digestOf(v.digest);
        for(std::size_t const piece :
            {1U, 2U, 3U, 4U, 5U, 55U, 56U, 63U, 64U, 65U, 127U, 128U, 129U, 1000U, 8192U})
        {
            check(hashed(message(v.length), piece) == want,
                  name + " in pieces of " + std::to_string(piece));
        }
        // from every alignment of the data
        for(std::size_t shift = 0; shift < 4U; ++shift) {
            std::vector<std::byte> moved(shift);
            auto const             bytes = message(v.length);
            moved.insert(moved.end(), bytes.begin(), bytes.end());
            check(hashed(std::span{moved}.subspan(shift)) == want,
                  name + " from byte " + std::to_string(shift));
        }
    }
    std::vector<std::byte> const as(1'000'000, std::byte{'a'});   // FIPS 180-4 / NIST
    check(hashed(as, 1000)
            == digestOf("cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"),
          "a million 'a'");
    // a word is its four bytes, low byte first
    Engine sha{};
    sha.start();
    sha.updateWord(0x0403'0201U);
    auto const word = sha.finish();
    check(word == hashed(std::array{std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}}),
          "updateWord: little endian");
    check(!chip.claimed && chip.claims == chip.releases, "every hash gave the block back");
}

void wholeBlocks() {
    auto const bytes = message(10U * blockBytes);
    chip.asked       = 0;
    chip.written     = 0;
    Engine sha{};
    sha.start();
    sha.update(bytes);
    check(chip.asked == 10 && chip.written == 160,
          "ten blocks: ten times asked, a hundred and sixty words");
    static_cast<void>(sha.finish());
    check(chip.asked == 11 && chip.written == 176, "the padding: one block more");
}

void oneUser() {
    auto const bytes = message(200);
    auto const want  = hashed(bytes);
    chip.claims      = 0;
    chip.releases    = 0;
    {
        Engine first{};
        first.start();
        first.update(std::span{bytes}.first(100));
        {
            Engine second{};
            second.start();
            second.update(bytes);
            check(!second.finish().has_value(), "the block in use: a second engine has no digest");
            Engine third{};
            third.start();
        }   // and its end gives nothing back that is not its own
        check(chip.claimed && chip.releases == 0, "the first engine still has the block");
        first.update(std::span{bytes}.subspan(100));
        check(first.finish() == want, "the first engine's digest is right");
    }
    check(!chip.claimed && chip.claims == 1 && chip.releases == 1, "given back once");
    {
        Engine given{};
        given.start();
        given.update(bytes);
        given.start();   // the first message is given up
        given.update(std::span{bytes}.first(3));
        auto const three = given.finish();
        check(three == hashed(std::span{bytes}.first(3)), "start() again: a new message");
        check(!given.finish().has_value(), "finish() again: nothing was started");
        given.update(bytes);   // nobody's
        check(!given.finish().has_value(), "no start(): no digest");
        given.start();
    }
    check(!chip.claimed && chip.claims == chip.releases, "an engine's end gives the block back");
    check(hashed(bytes) == want, "and the next one has it");
}

void blockThatDoesNotAnswer() {
    auto const bytes = message(20U * blockBytes);
    chip.asked       = 0;
    chip.deafAfter   = 5;
    {
        Engine sha{};
        sha.start();
        sha.update(bytes);
        sha.update(bytes);
        check(chip.asked == 6, "deaf: one wait that ends at its bound, no more after it");
        check(!sha.finish().has_value() && chip.asked == 6, "deaf: no digest");
        check(!chip.claimed, "deaf: the block is given back");
    }
    chip.deafAfter.reset();
    chip.mute = true;
    check(!hashed(bytes).has_value() && !chip.claimed, "no sum in time: no digest");
    chip.mute = false;
    {
        Engine sha{};
        sha.start();
        Block::put(0);   // a write out of turn: ERR_WDATA_NOT_RDY
        sha.update(bytes);
        check(!sha.finish().has_value(), "a lost word: no digest");
    }
    check(hashed(bytes).has_value(), "the next message starts over");
}

/// Deaf from the message's n-th block on, for every n: a digest only when it took them all, the padding's too.
void deafAtEveryBlock() {
    for(std::size_t const length : {0U, 55U, 56U, 60U, 64U, 100U, 119U, 120U, 128U}) {
        chip.deafAfter.reset();
        auto const bytes  = message(length);
        auto const want   = hashed(bytes);
        auto const blocks = static_cast<int>((length + 9U + blockBytes - 1U) / blockBytes);
        check(want.has_value(), std::to_string(length) + " bytes: a digest when it answers");
        for(int answers = 0; answers <= blocks; ++answers) {
            chip.asked      = 0;
            chip.deafAfter  = answers;
            auto const got  = hashed(bytes);
            auto const name = std::to_string(length) + " bytes, " + std::to_string(answers) + " of "
                            + std::to_string(blocks) + " blocks taken";
            check(answers == blocks ? got == want : !got.has_value(), name);
            check(!chip.claimed && chip.asked <= answers + 1, name + ": given back, one wait");
        }
    }
    chip.deafAfter.reset();
}

/// The length the padding ends with, in bits, big endian: handOver() counts what a DMA would write, so a message of
/// gigabytes costs its last block.
void lengthInBits() {
    struct Counting : Engine {
        using Engine::handOver;
    };

    for(unsigned shift = 6; shift < 40U; ++shift) {
        std::uint64_t const length = std::uint64_t{1} << shift;
        for(std::size_t const more : {0U, 3U, 60U}) {
            Counting sha{};
            sha.start();
            // in pieces a 32-bit std::size_t holds
            for(std::uint64_t left = length; left != 0;) {
                auto const piece
                  = static_cast<std::size_t>(std::min(left, std::uint64_t{1} << 30U));
                check(sha.handOver(piece) == piece, "whole blocks handed over");
                left -= piece;
            }
            sha.update(message(more));
            static_cast<void>(sha.finish());
            std::uint64_t const bits = (length + more) * 8U;
            check(chip.words[14] == static_cast<std::uint32_t>(bits >> 32U)
                    && chip.words[15] == static_cast<std::uint32_t>(bits & 0xffff'ffffU),
                  "the length of 2^" + std::to_string(shift) + " + " + std::to_string(more)
                    + " bytes");
        }
    }
}

void dma() {
    for(std::size_t const length : {0U, 1U, 63U, 64U, 65U, 128U, 1000U, 4096U}) {
        auto const bytes = message(length);
        auto const name  = std::to_string(length) + " bytes";
        for(std::size_t const before : {0U, 1U, 4U, 63U, 64U, 65U, 128U}) {
            if(before > length) { continue; }
            DmaEngine sha{};
            sha.start();
            sha.update(std::span{bytes}.first(before));
            sha.updateDma(std::span{bytes}.subspan(before));
            // finished before hashed() starts: one block, one user
            auto const digest = sha.finish();
            check(digest == hashed(bytes), name + " by DMA behind " + std::to_string(before));
            check(
              sha.byDma
                == (before % blockBytes == 0U ? ((length - before) / blockBytes) * blockBytes : 0U),
              name + ": whole blocks by DMA, none behind a partial block");
        }
    }
    DmaEngine idle{};
    idle.updateDma(message(128));
    check(idle.byDma == 0U && !idle.finish().has_value(), "no message going: nothing by DMA");

    struct GivenUp : Engine {
        using Engine::giveUp;
        using Engine::handOver;
    };

    GivenUp lost{};
    lost.start();
    check(lost.handOver(128) == 128U, "two blocks handed over");
    lost.giveUp();
    lost.update(message(3));
    check(chip.claimed && !lost.finish().has_value() && !chip.claimed,
          "a hand-over given up: no digest, the block given back by finish()");
}
}   // namespace

int main() {
    lengthClasses();
    wholeBlocks();
    oneUser();
    blockThatDoesNotAnswer();
    deafAtEveryBlock();
    lengthInBits();
    dma();
    std::printf("sha256 engine: %d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
