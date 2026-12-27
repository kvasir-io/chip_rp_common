#pragma once
#ifndef KVASIR_CHIP_RP2350
    #error "the SHA-256 block exists on the RP2350 only"
#endif
#include "BootLock.hpp"
#include "DMA.hpp"
#include "Sha256Engine.hpp"
#include "WaitBounds.hpp"
#include "chip/Blocks.hpp"   // the chip's block table (Rp::Block)
#include "kvasir/Register/Register.hpp"
#include "kvasir/Register/Wait.hpp"
#include "kvasir/Runtime/Check.hpp"
#include "kvasir/Util/BusAddress.hpp"
#include "peripherals/RESETS.hpp"
#include "peripherals/SHA256.hpp"

#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>

// The RP2350's SHA-256 accelerator (datasheet 12.13) as a Startup-list peripheral, and the engine that hashes on it. The
// block takes the message as 32-bit words, sixteen per 64-byte block, and holds the digest in SUM0..7; it does not pad,
// the engine does (Sha256Engine.hpp). BSWAP is on, so a byte stream hashes as a byte stream.
//
//   using Sha = Kvasir::Sha256::Sha256<>;             // in the Startup list
//   auto const d = Sha::hash(bytes);                  // one call, blocking; nullopt: no digest, see below
//   Sha::Engine sha; sha.start(); sha.update(a); sha.update(b); auto const d = sha.finish();
//   Kvasir::Picobin::sealOf<Sha::Engine>(...)         // the engine of a seal or a walk (chip/PicobinReader.hpp)
//
// There is one block, with one state, and the boot ROM hashes on it too (get_partition_table_info,
// load_partition_table). An engine holds boot lock 0 (BootLock.hpp) from start() to finish(): a second engine that starts
// meanwhile has no digest, Bootrom::getPartitionTableInfo() and loadPartitionTable() answer lockRequired, and an engine
// that starts during such a call has no digest either. What the block did before does not matter: start() sets all of it.
// No digest too in an image that does not list the driver, and when the block does not answer within its bound. A caller
// that must have one hashes again in software (Picobin::walkOrSoftware(), sealOrSoftware()).
//
// Its place in the Startup list: on either core, but not behind a SecondaryCore, which the list refuses (a runtimeInit
// that would run beside the other core): the entry frees lock 0, and by then core 1 may hold it.
//
// updateDma<Dma, Channel>(bytes, callback) feeds the whole 64-byte blocks by DMA (paced by the block's DREQ) and the
// remainder by the CPU before the callback runs; finish() after it. Until then the engine is the channel's: it neither
// takes more nor ends (a check). A transfer that a bus error cut short: the callback runs, finish() has no digest. One
// that does not end: abortDma<Dma, Channel>(), then finish().
namespace Kvasir { namespace Sha256 {

    template<typename Config_ = void>
    struct Sha256 {
        using Regs = Kvasir::Peripheral::SHA256::Registers<>;

        static constexpr auto powerClockEnable = list(clear(Rp::Block<Regs>::reset));

        static constexpr auto initStepPeripheryConfig
          = list(Regs::CSR::overrideDefaults(write(Regs::CSR::bswap, Register::value<1>()),
                                             write(Regs::CSR::DMA_SIZEValC::_32bit)));

        /// Lock 0 is free from here on: nothing of this image hashes yet, but an image that chained into it may have
        /// left the lock claimed (ChainImage.hpp).
        static void runtimeInit() {
            Kvasir::Detail::releaseBootLock<Bootrom::BootLock::sha256>();
            Kvasir::Detail::sha256Driven = true;
        }

        /// The block for Sha256Engine.hpp's Engine.
        struct Block {
            /// Not before the driver's Startup entry ran: a block still held in reset answers every read with its reset
            /// values, ready and valid, and hashes nothing.
            [[nodiscard]] static bool claim() {
                return Kvasir::Detail::sha256Driven
                    && Kvasir::Detail::claimBootLock<Bootrom::BootLock::sha256>();
            }

            static void release() { Kvasir::Detail::releaseBootLock<Bootrom::BootLock::sha256>(); }

            /// START sets SUMx to the initial hash value and clears the internal counters, whatever went before
            /// (Table 1390). Every writable field named: one store, no read.
            static void begin() {
                apply(write(Regs::CSR::bswap, Register::value<1>()),
                      write(Regs::CSR::DMA_SIZEValC::_32bit),
                      Register::reset(Regs::CSR::err_wdata_not_rdy),
                      set(Regs::CSR::start));
            }

            /// Once per 64 bytes: WDATA_RDY goes low only after sixteen words, for the 57 cycles of the block's digest
            /// (12.13.2, Table 1390).
            [[nodiscard]] static bool ready() {
                return static_cast<bool>(
                  Register::waitUntil<Register::Bound::Polls<1'000>, Register::OnTimeout::Report>(
                    Register::isSet(Regs::CSR::wdata_rdy)));
            }

            static void put(std::uint32_t word) { apply(write(Regs::WDATA::wdata, word)); }

            /// SUM_VLD: 57 cycles after the last word (Table 1390; SUMx is undefined before). A word written while the
            /// block was not ready is lost (ERR_WDATA_NOT_RDY): no digest then.
            [[nodiscard]] static std::optional<Digest> digest() {
                if(!Register::waitUntil<Register::Bound::Polls<1'000>, Register::OnTimeout::Report>(
                     Register::isSet(Regs::CSR::sum_vld)))
                {
                    return std::nullopt;
                }
                if(get<0>(apply(read(Regs::CSR::err_wdata_not_rdy))) != 0) { return std::nullopt; }
                // the digest's words, each most significant byte first
                std::array<std::uint32_t, 8> const sum{
                  bigEndian(get<0>(apply(read(Regs::SUM0::sum0)))),
                  bigEndian(get<0>(apply(read(Regs::SUM1::sum1)))),
                  bigEndian(get<0>(apply(read(Regs::SUM2::sum2)))),
                  bigEndian(get<0>(apply(read(Regs::SUM3::sum3)))),
                  bigEndian(get<0>(apply(read(Regs::SUM4::sum4)))),
                  bigEndian(get<0>(apply(read(Regs::SUM5::sum5)))),
                  bigEndian(get<0>(apply(read(Regs::SUM6::sum6)))),
                  bigEndian(get<0>(apply(read(Regs::SUM7::sum7))))};
                return std::bit_cast<Digest>(sum);
            }

        private:
            [[nodiscard]] static constexpr std::uint32_t bigEndian(std::uint32_t word) {
                return std::byteswap(word);
            }
        };

        /// A message on the block (Sha256Engine.hpp), with a DMA channel for its long pieces.
        class Engine : public Kvasir::Sha256::Engine<Block> {
            using Base = Kvasir::Sha256::Engine<Block>;

        public:
            constexpr Engine() = default;

            ~Engine() { checkDmaEnded(); }

            Engine(Engine const&)            = delete;
            Engine& operator=(Engine const&) = delete;
            Engine(Engine&&)                 = delete;
            Engine& operator=(Engine&&)      = delete;

            // Base's, each only once an updateDma() has ended: its channel still writes to the block

            void start() {
                checkDmaEnded();
                Base::start();
            }

            void update(std::span<std::byte const> bytes) {
                checkDmaEnded();
                Base::update(bytes);
            }

            void updateWord(std::uint32_t word) {
                checkDmaEnded();
                Base::updateWord(word);
            }

            [[nodiscard]] std::optional<Digest> finish() {
                checkDmaEnded();
                return Base::finish();
            }

            /// `data` with its whole 64-byte blocks by DMA (32-bit words, paced by the block's request line) and the
            /// tail by the CPU once they are in, then `f`: in the DMA channel's interrupt. `data` and the engine stay
            /// where they are until `f` ran; finish() after it. All of it by the CPU, `f` called before this returns,
            /// when the DMA cannot take it: less than a block, data not word aligned, a partial block waiting (a DMA
            /// starts on a block boundary only, 12.13.4), or no message going. A bus error (DmaBase::busError(): a read
            /// of flash with XIP off gives one) ends it with `f` too: the message is given up, finish() has no digest.
            template<typename Dma,
                     typename Dma::Channel Channel,
                     typename F>
            void updateDma(std::span<std::byte const> data,
                           F&&                        f) {
                static_assert(Dma::ownsChannel(Channel),
                              "the SHA-256 DMA channel is not this DmaBase's");
                checkDmaEnded();
                bool const aligned = Kvasir::busAddress(data.data()) % sizeof(std::uint32_t) == 0U;
                auto const blocks  = aligned ? this->handOver(data.size()) : 0U;
                tail_              = data.subspan(blocks);
                if(blocks == 0U) {
                    Base::update(tail_);
                    f();
                    return;
                }
                dmaRuns_.store(true, std::memory_order_relaxed);
                Dma::template start<Channel,
                                    ::Kvasir::DMA::ChannelConfig{.priority = Dma::Priority::high,
                                                                 .trigger
                                                                 = Dma::TriggerSource::sha256,
                                                                 .size = Dma::TransferSize::size32,
                                                                 .incrementRead  = true,
                                                                 .incrementWrite = false}>(
                  Regs::WDATA::Addr::value,
                  data.data(),
                  blocks / sizeof(std::uint32_t),
                  [this, cb = std::forward<F>(f)]() {
                      // a bus error raises the same interrupt, with words of the message missing: whole blocks of them
                      // (none came, or sixteen) leave a digest the block calls valid
                      if(Dma::template busError<Channel>()) {
                          static_cast<void>(
                            Dma::template abort<Channel>());   // usable again, and counted
                          this->giveUp();
                      } else {
                          Base::update(tail_);
                      }
                      dmaRuns_.store(false, std::memory_order_release);
                      cb();
                  });
            }

            /// The way out of an updateDma() whose `f` does not come: the channel stopped, `f` dropped, the message given
            /// up - finish() has no digest, and gives the block back. false: the channel did not come to rest
            /// (Dma::abort()) and may still write to the block; no digest is to be trusted before the DMA was reset.
            template<typename Dma,
                     typename Dma::Channel Channel>
            [[nodiscard]] bool abortDma() {
                bool const stopped = Dma::template abort<Channel>();
                if(dmaRuns_.exchange(false, std::memory_order_acquire)) { this->giveUp(); }
                return stopped;
            }

        private:
            std::span<std::byte const> tail_{};
            // set by updateDma(), cleared in the channel's interrupt
            std::atomic<bool> dmaRuns_{};

            /// An engine that ended now would leave a channel that writes to a block no longer its own, and a callback on
            /// an object that is gone.
            void checkDmaEnded() const {
                KVASIR_CHECK(!dmaRuns_.load(std::memory_order_acquire),
                             "SHA-256: updateDma() has not ended");
            }
        };

        [[nodiscard]] static std::optional<Digest> hash(std::span<std::byte const> data) {
            Engine sha{};
            sha.start();
            sha.update(data);
            return sha.finish();
        }
    };

}}   // namespace Kvasir::Sha256
