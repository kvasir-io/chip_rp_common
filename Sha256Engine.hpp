#pragma once
// One SHA-256 message (FIPS 180-4) on a hash block that compresses and does no more: the partial block, the padding, who
// has the block, and what a block that does not answer leads to. No register here: tests/sha256_engine_test.cpp runs it
// on a model of the block; the RP2350's block behind it is Sha256.hpp's.
//
// `Block`, the hardware - one state for the whole chip:
//   static bool claim();      the block is the caller's until release(); false: someone else's, or not set up
//   static void release();    after a claim() that answered true
//   static void begin();      a new message: the initial hash value, an old error forgotten
//   static bool ready();      waits, bounded, until sixteen words can be written; false: not within the bound
//   static void put(std::uint32_t word);   the message's next four bytes, the first in the low byte
//   static std::optional<Digest> digest();   waits, bounded, for the last block's result; nullopt: not within the
//                             bound, or a word written was lost
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>

namespace Kvasir { namespace Sha256 {

    using Digest = std::array<std::byte, 32>;

    /// The message block of SHA-256: 512 bits (FIPS 180-4).
    inline constexpr std::size_t blockBytes = 64;

    /// start(), update() as often as it takes, finish(). The block is held from start() to finish() (or the engine's
    /// end): a second engine that starts meanwhile gets nothing, and neither does anyone else who asks for the block's
    /// claim. An engine that did not get the block, or lost its message to a block that did not answer, takes the rest
    /// of the message without a wait and finish() has no digest. Not copied: the state is in the block.
    template<typename Block>
    class Engine {
    public:
        constexpr Engine() = default;

        ~Engine() { giveBack(); }

        Engine(Engine const&)            = delete;
        Engine& operator=(Engine const&) = delete;
        Engine(Engine&&)                 = delete;
        Engine& operator=(Engine&&)      = delete;

        /// A new message; one started and not finished is given up.
        void start() {
            held_    = held_ || Block::claim();
            going_   = held_;
            pending_ = 0;
            total_   = 0;
            if(held_) { Block::begin(); }
        }

        /// More of the message, any length: whole blocks go to the hardware from where they lie, a word at a time; what
        /// is left waits here for the next call.
        void update(std::span<std::byte const> bytes) {
            if(!going_) { return; }
            total_ += bytes.size();
            if(pending_ != 0) {
                auto const n = std::min(bytes.size(), blockBytes - pending_);
                std::ranges::copy(bytes.first(n), std::span{block_}.subspan(pending_).begin());
                pending_ += n;
                bytes = bytes.subspan(n);
                if(pending_ != blockBytes) { return; }
                compress(block_);
                pending_ = 0;
            }
            while(bytes.size() >= blockBytes) {
                compress(bytes.template first<blockBytes>());
                bytes = bytes.subspan(blockBytes);
            }
            std::ranges::copy(bytes, block_.begin());
            pending_ = bytes.size();
        }

        /// One word as memory holds it, little endian.
        void updateWord(std::uint32_t word) {
            std::array<std::byte, 4> bytes{};
            for(unsigned i = 0; i < bytes.size(); ++i) {
                bytes[i] = static_cast<std::byte>((word >> (8U * i)) & 0xffU);
            }
            update(bytes);
        }

        /// The padding, then the digest; the block is given back. nullopt: nothing was started, or see the class.
        [[nodiscard]] std::optional<Digest> finish() {
            std::optional<Digest> digest;
            if(going_) {
                pad();
                if(going_) { digest = Block::digest(); }
            }
            giveBack();
            return digest;
        }

    protected:
        /// How many of the next `bytes` may be written to the block without update() - by a DMA channel -: whole blocks,
        /// counted here as the message's. 0 with a partial block waiting (its bytes come first) or no message going:
        /// they are update()'s.
        [[nodiscard]] std::size_t handOver(std::size_t bytes) {
            if(!going_ || pending_ != 0) { return 0; }
            auto const whole = (bytes / blockBytes) * blockBytes;
            total_ += whole;
            return whole;
        }

        /// What handOver() took never came whole: the message is lost, finish() has no digest and gives the block back.
        void giveUp() { going_ = false; }

    private:
        static constexpr std::size_t lengthBytes = 8;   // the message's length in bits, big endian

        void compress(std::span<std::byte const,
                                blockBytes> bytes) {
            if(!going_) { return; }
            if(!Block::ready()) {
                going_ = false;
                return;
            }
            for(std::size_t at = 0; at < blockBytes; at += sizeof(std::uint32_t)) {
                std::uint32_t word{};
                std::memcpy(&word, bytes.subspan(at).data(), sizeof(word));
                Block::put(word);
            }
        }

        void pad() {
            std::uint64_t const bits = total_ * 8U;
            block_[pending_++]       = std::byte{0x80};
            auto const zeroFrom      = [&](std::size_t to) {
                std::ranges::fill(std::span{block_}.first(to).subspan(pending_), std::byte{0});
            };
            if(pending_ > blockBytes - lengthBytes) {
                zeroFrom(blockBytes);
                compress(block_);
                pending_ = 0;
            }
            zeroFrom(blockBytes - lengthBytes);
            for(std::size_t i = 0; i < lengthBytes; ++i) {
                block_[blockBytes - 1U - i] = static_cast<std::byte>((bits >> (8U * i)) & 0xffU);
            }
            compress(block_);
        }

        void giveBack() {
            going_ = false;
            if(held_) {
                held_ = false;
                Block::release();
            }
        }

        std::array<std::byte, blockBytes> block_{};
        std::size_t                       pending_{};
        std::uint64_t                     total_{};
        bool                              held_{};
        bool                              going_{};
    };

}}   // namespace Kvasir::Sha256
