#pragma once
// A Serial Wire debug port as its two pins see it, for tests/swd_program_test.cpp: an SW-DP of DP architecture
// version 3 with one MEM-AP in front of a small memory, by the Arm Debug Interface v6 specification (IHI 0074E).
// It is called on every rising edge of SWCLK with SWDIO as it was just before ("sampling is performed on the rising
// edge", "signal changes are performed on the rising edge", B4.3.1) and says what it does to the line from then on.
//
// Strict where the specification leaves the target free, so that a host's slip fails a test instead of passing by luck:
//   - a request with a wrong parity, Stop or Park bit is not answered, and the port then wants a line reset (B4.2.5);
//   - after a line reset anything but two idle cycles and a DPIDR read locks it too (B4.3.3: "UNPREDICTABLE");
//   - it starts dormant and takes only the Selection Alert sequence, four cycles and the SWD activation code (B5.3.4).
// Without CTRL/STAT.ORUNDETECT a WAIT or FAULT has no data phase (B4.2.3, B4.2.4); with it every answer has one, a read's
// not driven (B4.2.6). An AP access keeps the port busy for `apBusyEdges` clock edges: a request it has to answer in
// that time gets WAIT - but a DPIDR or CTRL/STAT read and an ABORT write, which are never answered WAIT or FAULT.
#include <array>
#include <cstdint>
#include <vector>

namespace SwdModel {

struct Line {
    bool drive{};
    bool level{};
};

class DebugPort {
public:
    // ---- what a test sets up
    bool          startDormant{true};
    unsigned      apBusyEdges{};
    std::uint32_t dpidr{0x4C01'3477};   // a DPv3 (VERSION 3, B2.2.6) minimal DP of designer Arm
    std::uint32_t apBase{
      0x0000'2000};   // the MEM-AP's place in the debug address space; CSW / TAR / DRW at 0xD00..
    std::array<std::uint32_t, 256> memory{};
    std::uint32_t                  memoryBase{0x2000'0000};

    // ---- what it counts
    unsigned okTransfers{};
    unsigned waits{};
    unsigned faults{};
    unsigned protocolErrors{};
    unsigned lineResets{};
    unsigned wdataErrors{};
    unsigned wakeUps{};

    // ---- the registers a test may look at
    bool          orunDetect{};
    bool          stickyOrun{};
    bool          stickyErr{};
    bool          wdataErr{};
    std::uint32_t select{};
    std::uint32_t csw{};
    std::uint32_t tar{};

    [[nodiscard]] bool locked() const { return state_ == State::lockout; }

    [[nodiscard]] bool dormant() const {
        return state_ == State::dormant || state_ == State::activation;
    }

    void powerOn() {
        state_ = startDormant ? State::dormant : State::lockout;
        ones_  = 0;
        out_   = {};
    }

    /// The idle cycles (the line low, B4.1.4) the port saw in front of each request since the model was made.
    std::vector<unsigned> idleBefore{};

    Line onRisingEdge(bool swdio) {
        ++edges_;
        switch(state_) {
        case State::dormant:    dormantBit(swdio); break;
        case State::activation: activationBit(swdio); break;
        case State::lockout:    countOnes(swdio); break;
        case State::idle:
            if(countOnes(swdio)) { break; }
            if(swdio) {
                if(inReset_ && idleAfterReset_ < 2) {
                    protocolError();
                } else {
                    state_   = State::transfer;
                    bit_     = 1;
                    request_ = 1;
                    idleBefore.push_back(idleNow_);
                    idleNow_ = 0;
                }
            } else {
                ++idleNow_;
                if(idleAfterReset_ < 2) { ++idleAfterReset_; }
            }
            break;
        case State::transfer: transferEdge(swdio); break;
        }
        return out_;
    }

private:
    enum class State : std::uint8_t { dormant, activation, lockout, idle, transfer };

    static constexpr std::uint8_t ackOk    = 0b001;
    static constexpr std::uint8_t ackWait  = 0b010;
    static constexpr std::uint8_t ackFault = 0b100;

    // B5.3.4: "0x19BC0EA2 E3DDAFE9 86852D95 6209F392 transmitted LSB first"
    static constexpr std::uint64_t alertFirst
      = 0x8685'2D95'6209'F392ULL;   // the first 64 bits on the wire, bit 0 first
    static constexpr std::uint64_t alertSecond = 0x19BC'0EA2'E3DD'AFE9ULL;
    static constexpr std::uint8_t  activationSwd
      = 0x1A;   // 0b0101_1000 "sent MSB first" (Table B5-2)

    unsigned      idleNow_{};
    State         state_{State::dormant};
    Line          out_{};
    std::uint64_t edges_{};
    unsigned      ones_{};
    bool          inReset_{};
    unsigned      idleAfterReset_{2};
    std::uint64_t windowFirst_{};   // the last 128 bits seen, the oldest in bit 0 of windowFirst_
    std::uint64_t windowSecond_{};
    unsigned      activationBits_{};
    std::uint8_t  activation_{};

    unsigned      bit_{};   // the transfer's clock period, 1 = the start bit
    std::uint8_t  request_{};
    bool          accessPort_{};
    bool          read_{};
    std::uint8_t  address_{};
    std::uint8_t  ack_{};
    bool          dataPhase_{};
    std::uint32_t data_{};
    std::uint32_t rdbuff_{};
    std::uint64_t busyUntil_{};
    bool          powerRequest_{};
    bool          systemPowerRequest_{};

    static bool parityOf(std::uint32_t v) {
        bool p = false;
        for(; v != 0; v >>= 1U) { p = p != ((v & 1U) != 0); }
        return p;
    }

    // 50 clock cycles high, then a low one (B4.3.3). True when this edge was that low one.
    bool countOnes(bool swdio) {
        if(swdio) {
            ++ones_;
            return false;
        }
        bool const reset = ones_ >= 50;
        ones_            = 0;
        if(reset) {
            ++lineResets;
            state_          = State::idle;
            inReset_        = true;
            idleAfterReset_ = 1;
            select &= ~0xFU;                        // "SELECT.DPBANKSEL must be reset to 0x0"
            if(orunDetect) { stickyOrun = true; }   // "the line reset sets CTRL/STAT.STICKYORUN"
            out_ = {};
        }
        return reset;
    }

    void protocolError() {
        ++protocolErrors;
        if(orunDetect) { stickyOrun = true; }
        state_ = State::lockout;
        out_   = {};
    }

    void dormantBit(bool swdio) {
        windowFirst_  = (windowFirst_ >> 1U) | ((windowSecond_ & 1U) << 63U);
        windowSecond_ = (windowSecond_ >> 1U) | (std::uint64_t{swdio ? 1U : 0U} << 63U);
        if(windowFirst_ == alertFirst && windowSecond_ == alertSecond) {
            state_          = State::activation;
            activationBits_ = 0;
            activation_     = 0;
        }
    }

    void activationBit(bool swdio) {
        ++activationBits_;
        if(activationBits_ <= 4) {
            return;
        }   // "the target must ignore the value on SWDIOTMS during these cycles"
        activation_ = static_cast<std::uint8_t>((activation_ >> 1U) | (swdio ? 0x80U : 0U));
        if(activationBits_ < 12) { return; }
        if(activation_ == activationSwd) {
            ++wakeUps;
            state_ = State::
              lockout;   // "the target is in the protocol error state": a line reset comes next
            ones_ = 0;
        } else {
            state_        = State::dormant;
            windowFirst_  = 0;
            windowSecond_ = 0;
        }
    }

    [[nodiscard]] std::uint32_t ctrlStat() const {
        return (orunDetect ? 1U : 0U) | (stickyOrun ? 1U << 1U : 0U) | (stickyErr ? 1U << 5U : 0U)
             | (wdataErr ? 1U << 7U : 0U) | (powerRequest_ ? 3U << 28U : 0U)
             | (systemPowerRequest_ ? 3U << 30U : 0U);
    }

    [[nodiscard]] std::uint32_t& word(std::uint32_t address) {
        return memory[((address - memoryBase) / 4U) % memory.size()];
    }

    void addressIncrement() {
        if(((csw >> 4U) & 3U) == 1U) { tar += 4U; }   // CSW.AddrInc 0b01: increment single (C2.2.2)
    }

    std::uint32_t accessPortRead() {
        std::uint32_t const reg = (select & ~0xFU) + address_ - apBase;
        if(reg == 0xD00) { return csw; }
        if(reg == 0xD04) { return tar; }
        if(reg == 0xD0C) {
            auto const value = word(tar);
            addressIncrement();
            return value;
        }
        return 0;
    }

    void accessPortWrite(std::uint32_t value) {
        std::uint32_t const reg = (select & ~0xFU) + address_ - apBase;
        if(reg == 0xD00) { csw = value; }
        if(reg == 0xD04) { tar = value; }
        if(reg == 0xD0C) {
            word(tar) = value;
            addressIncrement();
        }
    }

    // The request is in: what to answer (B4.2).
    void decide() {
        accessPort_           = ((request_ >> 1U) & 1U) != 0;
        read_                 = ((request_ >> 2U) & 1U) != 0;
        unsigned const a2     = (request_ >> 3U) & 1U;
        unsigned const a3     = (request_ >> 4U) & 1U;
        bool const     parity = ((request_ >> 5U) & 1U) != 0;
        bool const     stop   = ((request_ >> 6U) & 1U) != 0;
        bool const     park   = ((request_ >> 7U) & 1U) != 0;
        address_              = static_cast<std::uint8_t>((a2 << 2U) | (a3 << 3U));
        unsigned const set    = (accessPort_ ? 1U : 0U) + (read_ ? 1U : 0U) + a2 + a3;
        bool const     idRead = !accessPort_ && read_ && address_ == 0x0;
        if(parity != ((set & 1U) != 0) || stop || !park || (inReset_ && !idRead)) {
            protocolError();
            return;
        }
        bool const statusRead = !accessPort_ && read_ && address_ == 0x4 && (select & 0xFU) == 0;
        bool const abortWrite = !accessPort_ && !read_ && address_ == 0x0;
        ack_                  = ackOk;
        if(!idRead && !statusRead && !abortWrite) {
            if(stickyOrun || stickyErr || wdataErr) {
                ack_ = ackFault;
            } else if(edges_ < busyUntil_) {
                ack_ = ackWait;
            }
        }
        if(ack_ == ackOk) {
            ++okTransfers;
        } else {
            ++(ack_ == ackWait ? waits : faults);
            if(orunDetect) { stickyOrun = true; }
        }
        dataPhase_ = ack_ == ackOk || orunDetect;
        if(ack_ != ackOk || !read_) { return; }
        if(accessPort_) {
            data_
              = rdbuff_;   // "the result of the access is returned on the next transfer" (B4.2.2)
            rdbuff_    = accessPortRead();
            busyUntil_ = edges_ + apBusyEdges;
        } else if(address_ == 0x0) {
            data_    = (select & 0xFU) == 0 ? dpidr : 0U;
            inReset_ = false;
        } else if(address_ == 0x4) {
            data_ = (select & 0xFU) == 0 ? ctrlStat() : 0U;
        } else {
            data_ = address_ == 0xC ? rdbuff_ : 0U;
        }
    }

    void commitWrite(bool parityBit) {
        if(ack_ != ackOk) { return; }
        if(parityBit
           != parityOf(data_)) {   // "the transaction is discarded", recorded in WDATAERR (B4.1.6)
            wdataErr = true;
            ++wdataErrors;
            return;
        }
        if(accessPort_) {
            accessPortWrite(data_);
            busyUntil_ = edges_ + apBusyEdges;
        } else if(address_ == 0x0) {   // ABORT (B2.2.1)
            if((data_ & (1U << 4U)) != 0) { stickyOrun = false; }
            if((data_ & (1U << 3U)) != 0) { wdataErr = false; }
            if((data_ & (1U << 2U)) != 0) { stickyErr = false; }
        } else if(address_ == 0x4) {
            if((select & 0xFU) == 0) {
                orunDetect          = (data_ & 1U) != 0;
                powerRequest_       = ((data_ >> 28U) & 1U) != 0;
                systemPowerRequest_ = ((data_ >> 30U) & 1U) != 0;
            }
        } else if(address_ == 0x8) {
            select = data_;
        }
    }

    void finish() {
        state_ = State::idle;
        ones_  = 0;
        out_   = {};
    }

    void transferEdge(bool swdio) {
        ++bit_;
        if(bit_ <= 8) {
            if(swdio) { request_ = static_cast<std::uint8_t>(request_ | (1U << (bit_ - 1U))); }
            // a line reset can begin anywhere: its ones are a start bit and seven more
            if(swdio) {
                ++ones_;
            } else {
                ones_ = 0;
            }
            if(bit_ == 8) { decide(); }
            return;
        }
        if(bit_ <= 11) {   // the turnaround's edge and two more: ACK[0:2], bit 0 first
            out_ = {true, ((ack_ >> (bit_ - 9U)) & 1U) != 0};
            return;
        }
        if(read_ && ack_ == ackOk) {
            if(bit_ <= 43) {
                out_ = {true, ((data_ >> (bit_ - 12U)) & 1U) != 0};
            } else if(bit_ == 44) {
                out_ = {true, parityOf(data_)};
            } else if(bit_ == 45) {
                out_ = {};
            } else {
                finish();   // the turnaround
            }
            return;
        }
        if(bit_ == 12) { out_ = {}; }
        if(!dataPhase_) {
            if(bit_ == 13) { finish(); }   // the turnaround; the host's next request may follow
            return;
        }
        if(
          read_) {   // WAIT or FAULT with overrun detection: "line not driven for 33 cycles" (Figure B4-6)
            if(bit_ == 46) { finish(); }
            return;
        }
        if(bit_ == 13) { data_ = 0; }   // the turnaround
        if(bit_ >= 14 && bit_ <= 45 && swdio) { data_ |= 1U << (bit_ - 14U); }
        if(bit_ == 46) {
            commitWrite(swdio);
            finish();
        }
    }
};

}   // namespace SwdModel
