#pragma once

#include "core/Barrier.hpp"
#include "core/Delay.hpp"
#include "kvasir/Log/FaultLog.hpp"
#include "kvasir/Log/LogLimited.hpp"
#include "kvasir/Log/RateLimiter.hpp"
#include "kvasir/Register/Memory.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <kvasir/Devices/USB/Descriptors.hpp>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

namespace Kvasir::USB::Detail {
// One endpoint of the RP2040 / RP2350 controller: its buffer control, its DPRAM buffers and the
// data toggle, which this controller leaves to software. What kvasir/Devices/USB/Backend.hpp asks
// of an endpoint, plus what only this controller can do (abort(), abortDone(), rewindArmed(),
// cancelTransfer(), state) - public for an application that drives the DPRAM itself.
template<typename Base, std::size_t EP, EndpointDirection Dir, EndpointTransferType Type>
struct EndpointOps {
private:
    using BufferRegs = typename Base::BufferRegs;
    using Regs       = typename Base::Regs;

    // EP0 is always single buffered: a transfer the host abandons leaves the controller's buffer
    // selection where software does not know it (resetBuffer() puts it back, but EP0's stages
    // follow each other faster than a restart).
    static constexpr bool doubleBuffered = Base::doubleBuffered && EP != 0;

    struct EPState {
        bool nextPidData1{};   // false=DATA0, true=DATA1

        using BufferType = std::conditional_t<doubleBuffered, bool, std::monostate>;

        [[no_unique_address]] BufferType nextBufferB{};   // false=buffer_0, true=buffer_1
        // The controller's own buffer select is to be put back to buffer 0 with the next arm of buffer 0
        // (resetBuffer()).
        [[no_unique_address]] BufferType selectReset{};

        constexpr void togglePid() { nextPidData1 = !nextPidData1; }

        constexpr void toggleBuffer() {
            if constexpr(doubleBuffered) { nextBufferB = !nextBufferB; }
        }

        // The controller keeps a buffer select of its own, which flips with every buffer it finishes and which
        // "is internal to the controller and not accessible by the processor"; only the buffer control's
        // "reset buffer select" bit puts it back to buffer 0 (RP2350 datasheet 12.7.3.7.4, Table 1305 bit 12;
        // RP2040 4.1.2.7.4). So software's cursor and the controller's start again together: both at buffer 0,
        // the controller's with the next arm of buffer 0 (writeBufferControl). Counting packets back after an
        // abort (rewindArmed) left them a buffer apart once a session had moved one of them: a packet armed
        // into the buffer the controller was not looking at waited for ever, the host's read timed out.
        constexpr void resetBuffer() {
            if constexpr(doubleBuffered) {
                nextBufferB = false;
                selectReset = true;
            }
        }

        constexpr void resetPid() { nextPidData1 = false; }

        constexpr void reset() {
            resetBuffer();
            resetPid();
        }

        constexpr void setSetupStage() { nextPidData1 = false; }

        constexpr void setDataPhase() { nextPidData1 = true; }

        [[nodiscard]] constexpr bool pid() const { return nextPidData1; }

        [[nodiscard]] constexpr std::size_t buffer() const {
            if constexpr(doubleBuffered) {
                return nextBufferB ? 1 : 0;
            } else {
                return 0;
            }
        }
    };

public:
    // State
    static inline EPState        state{};
    static constexpr std::size_t epNum = EP;
    static constexpr bool        isIn  = (Dir == EndpointDirection::in);

    // The buffer and PID cursor advance when a packet is armed, on every endpoint: a
    // double-buffered IN endpoint has to (its second packet is armed behind the first), and with
    // all of them alike nobody has to be told when a packet is over. A packet that is taken back
    // unsent moves the cursor back with it (rewindArmed).
    static constexpr bool advancesOnArm = true;

    // How many packets may be with the controller at once.
    static constexpr std::size_t queueDepth = isIn && doubleBuffered ? 2 : 1;

    static constexpr bool asyncCancel = Base::asyncCancel;

    enum class Fault : std::uint8_t {
        readEmptyBuffer = 1,
        sizeMismatch,
        allBuffersBusy,
        bufferNotAvailable,
        bufferMismatch,
    };
    // Fault logging goes through this: a stalled host or a pulled cable repeats
    // these per packet.
    static inline Kvasir::FaultLog<typename Base::ClockType, Fault> faultLog_{};

private:
    template<std::size_t Buffer>
    using BufferControlReg = std::conditional_t<
      isIn,
      std::conditional_t<Buffer == 0,
                         typename BufferRegs::template EP<EP>::IN_BUFFER_CONTROL_0,
                         typename BufferRegs::template EP<EP>::IN_BUFFER_CONTROL_1>,
      std::conditional_t<Buffer == 0,
                         typename BufferRegs::template EP<EP>::OUT_BUFFER_CONTROL_0,
                         typename BufferRegs::template EP<EP>::OUT_BUFFER_CONTROL_1>>;

    using BothBuffersControlReg
      = std::conditional_t<isIn,
                           typename BufferRegs::template EP<EP>::IN_BUFFER_CONTROL,
                           typename BufferRegs::template EP<EP>::OUT_BUFFER_CONTROL>;

    // This endpoint's bit in the per-endpoint registers (EP_ABORT, EP_ABORT_DONE,
    // BUFF_CPU_SHOULD_HANDLE, ...): ep0_in, ep0_out, ep1_in, ... The SVD names each bit as a field
    // of its own, so the bit is picked out of FULLREGISTER by index.
    static constexpr unsigned epBit    = (EP * 2) + (isIn ? 0 : 1);
    static constexpr auto     abortBit = Kvasir::Register::bit<epBit>(Regs::EP_ABORT::FULLREGISTER);
    static constexpr auto     cpuShouldHandleBit
      = Kvasir::Register::bit<epBit>(Regs::BUFF_CPU_SHOULD_HANDLE::FULLREGISTER);

    // The controller reads a buffer control on clk_usb, the core writes it on clk_sys. Written
    // in one store, LENGTH, PID and AVAILABLE can reach the controller in different clk_usb
    // cycles: it sees AVAILABLE with the last packet's PID or length and sends that -- a stale
    // PID is a data toggle error, and the host drops the packet as a repeat. So the fields go
    // first, then at least one clk_usb cycle, then the same value with AVAILABLE (RP2350
    // datasheet 12.7.3.7.1 and the warning after it; RP2040 4.1.2.7.1). The dsb makes the
    // wait count from when the first store has reached the DPRAM, not from when it was issued.
    template<std::size_t Buffer,
             bool        Last>
    static void writeBufferControl(bool          pid,
                                   std::uint16_t length) {
        if constexpr(doubleBuffered && Buffer == 0) {
            if(std::exchange(state.selectReset, false)) {
                writeBufferControlResettingSelect<Last>(pid, length);
                return;
            }
        }
        using BC = BufferControlReg<Buffer>;

        apply(BC::overrideDefaults(write(BC::last, Kvasir::Register::value<std::uint16_t, Last>()),
                                   write(BC::full, Kvasir::Register::value<std::uint16_t, isIn>()),
                                   write(BC::pid, pid ? 1 : 0),
                                   write(BC::length, length)));

        Kvasir::Core::dsb();
        // twice the delay: the margin the counted loop always had (a turn per cycle asked for)
        Kvasir::Core::spinCycles<2U * Base::availableDelayCycles>();

        apply(BC::overrideDefaults(write(BC::last, Kvasir::Register::value<std::uint16_t, Last>()),
                                   write(BC::full, Kvasir::Register::value<std::uint16_t, isIn>()),
                                   write(BC::pid, pid ? 1 : 0),
                                   write(BC::length, length),
                                   set(BC::available)));
    }

    // Buffer 0 armed through the register of both buffers, the only one with the "reset buffer select" bit (the
    // halves have no field at bit 12). Buffer 1's half is written zero: the cursor was put back to buffer 0 with
    // nothing armed (resetBuffer()), so buffer 0 is armed first and buffer 1 is idle. The same two steps as
    // writeBufferControl.
    template<bool Last>
    static void writeBufferControlResettingSelect(bool          pid,
                                                  std::uint16_t length) {
        using BC = BothBuffersControlReg;

        apply(BC::overrideDefaults(write(BC::last_0, Last ? 1U : 0U),
                                   write(BC::full_0, isIn ? 1U : 0U),
                                   write(BC::pid_0, pid ? 1U : 0U),
                                   write(BC::length_0, length),
                                   set(BC::reset)));

        Kvasir::Core::dsb();
        Kvasir::Core::spinCycles<2U * Base::availableDelayCycles>();

        apply(BC::overrideDefaults(write(BC::last_0, Last ? 1U : 0U),
                                   write(BC::full_0, isIn ? 1U : 0U),
                                   write(BC::pid_0, pid ? 1U : 0U),
                                   write(BC::length_0, length),
                                   set(BC::reset),
                                   set(BC::available_0)));
    }

    static void clearBufferControl() {
        if constexpr(doubleBuffered) {
            apply(BothBuffersControlReg::overrideDefaults());
        } else {
            apply(BufferControlReg<0>::overrideDefaults());
        }
    }

    template<std::size_t Buffer,
             bool        Last>
    static void startTransfer(std::span<std::byte const> data,
                              bool                       pid) {
        static_assert(Buffer == 0 || Buffer == 1, "only dual buffered");
        static_assert(isIn, "span data transfer only for IN endpoints");
        if(!data.empty()) {
            Kvasir::Memory::storeBytesAligned(getBufferAddress<Buffer>(), data.data(), data.size());
        }
        writeBufferControl<Buffer, Last>(pid, static_cast<std::uint16_t>(data.size()));
    }

    template<std::size_t Buffer,
             bool        Last>
    static void startTransfer(std::size_t size,
                              bool        pid) {
        static_assert(Buffer == 0 || Buffer == 1, "only dual buffered");
        static_assert(!isIn, "size-only transfer only for OUT endpoints");
        writeBufferControl<Buffer, Last>(pid, static_cast<std::uint16_t>(size));
    }

    // Read data from a specific buffer (0 or 1) into destination span
    // Returns the number of bytes read
    template<std::size_t Buffer>
    static std::size_t readBuffer(std::span<std::byte> dest) {
        using namespace std::string_view_literals;
        static_assert(Buffer == 0 || Buffer == 1, "Buffer must be 0 or 1");
        static_assert(!isIn, "read only on OUT endpoint");

        auto const bufferState = apply(read(BufferControlReg<Buffer>::length),
                                       read(BufferControlReg<Buffer>::full),
                                       read(BufferControlReg<Buffer>::available));

        std::uint16_t transferLength = bufferState[BufferControlReg<Buffer>::length];
        bool const    full           = bufferState[BufferControlReg<Buffer>::full];
        bool const available = !static_cast<bool>(bufferState[BufferControlReg<Buffer>::available]);

        if(!full || !available) {
            KVASIR_LOG_LIMITED(
              faultLog_.note(Fault::readEmptyBuffer, Buffer),
              UC_LOG_C,
              "Attempted read on empty buffer (EP{} {} buffer{}): full={} available={}",
              EP,
              isIn ? "IN"sv : "OUT"sv,
              Buffer,
              full,
              available);
            return 0;
        }

        if(transferLength != dest.size()) {
            bool const report = EP == 0 || transferLength > dest.size();

            if(report) {
                KVASIR_LOG_LIMITED(
                  faultLog_.note(Fault::sizeMismatch, Buffer),
                  UC_LOG_E,
                  "Buffer size mismatch (EP{} {} buffer{}): received={} expected={}",
                  EP,
                  isIn ? "IN"sv : "OUT"sv,
                  Buffer,
                  transferLength,
                  dest.size());
            }

            transferLength
              = std::min<std::uint16_t>(transferLength, static_cast<std::uint16_t>(dest.size()));
        }

        Kvasir::Memory::loadBytesAligned(getBufferAddress<Buffer>(), dest.data(), transferLength);

        return transferLength;
    }

    template<std::size_t Buffer>
    static constexpr std::uintptr_t getBufferAddress() {
        static_assert(Buffer == 0 || Buffer == 1, "Buffer must be 0 or 1");
        using B = typename BufferRegs::template DOUBLEBUFFER<EP>;
        // EP0 IN and OUT share the same buffer
        if constexpr(isIn || EP == 0) {
            return B::template IN<Buffer>::Addr::value;
        } else {
            return B::template OUT<Buffer>::Addr::value;
        }
    }

public:
    // Per buffer, whether it is free: not with the controller.
    using FreeBuffers = std::array<bool, doubleBuffered ? 2 : 1>;

    static FreeBuffers freeBuffers() {
        if constexpr(doubleBuffered) {
            auto const av = apply(read(BothBuffersControlReg::available_0),
                                  read(BothBuffersControlReg::available_1));
            return {!static_cast<bool>(get<0>(av)), !static_cast<bool>(get<1>(av))};
        } else {
            auto const av = apply(read(BufferControlReg<0>::available));
            return {!static_cast<bool>(get<0>(av))};
        }
    }

    template<bool Last,
             typename TransferType>
    static bool tryTransfer(TransferType const& data) {
        return tryTransfer<Last>(data, freeBuffers());
    }

    // For a caller that already has freeBuffers(): saves a register read per packet.
    template<bool Last,
             typename TransferType>
    static bool tryTransfer(TransferType const& data,
                            FreeBuffers const&  buffersAvailable) {
        using namespace std::string_view_literals;

        // All buffers busy?
        if(std::ranges::none_of(buffersAvailable, [](bool av) { return av; })) {
            KVASIR_LOG_LIMITED(faultLog_.note(Fault::allBuffersBusy),
                               UC_LOG_W,
                               "EP{} {}: All buffers busy, cannot transfer (buffers_av: {}) {}",
                               EP,
                               isIn ? "IN"sv : "OUT"sv,
                               buffersAvailable,
                               BothBuffersControlReg{});
            return false;
        }

        std::size_t const expectedBuffer = state.buffer();

        // Try expected
        if(buffersAvailable[expectedBuffer]) {
            bool const pidToUse = state.pid();

            if constexpr(doubleBuffered) {
                if(expectedBuffer == 0) {
                    startTransfer<0, Last>(data, pidToUse);
                } else {
                    startTransfer<1, Last>(data, pidToUse);
                }
            } else {
                startTransfer<0, Last>(data, pidToUse);
            }
            state.toggleBuffer();
            state.togglePid();
            return true;
        }

        // Expected buffer busy
        KVASIR_LOG_LIMITED(faultLog_.note(Fault::bufferNotAvailable, expectedBuffer),
                           UC_LOG_W,
                           "EP{} {}: Buffer {} not available (buffers_av: {})",
                           EP,
                           isIn ? "IN"sv : "OUT"sv,
                           expectedBuffer,
                           buffersAvailable);

        return false;
    }

    // How many buffers the controller still holds. A software count drifts: two completions can
    // raise a single interrupt.
    static std::size_t armedBuffers() {
        return static_cast<std::size_t>(std::ranges::count(freeBuffers(), false));
    }

    // Read data from the current buffer based on BUFF_CPU_SHOULD_HANDLE register
    // Returns the number of bytes read
    static std::size_t readCurrentBuffer(std::span<std::byte> dest) {
        static_assert(!isIn, "read only on OUT endpoint");

        if constexpr(doubleBuffered) {
            bool const buffer0 = apply(read(cpuShouldHandleBit)) == 0;

            // The cursor has moved on to the other buffer when this one was armed.
            if(buffer0) {
                if(state.buffer() != 1) {
                    KVASIR_LOG_LIMITED(
                      faultLog_.note(Fault::bufferMismatch, 0),
                      UC_LOG_W,
                      "EP{} OUT: Buffer mismatch - HW indicates buffer0 but state expects "
                      "buffer1",
                      EP);
                    return 0;
                }
                return readBuffer<0>(dest);
            }
            if(state.buffer() != 0) {
                KVASIR_LOG_LIMITED(
                  faultLog_.note(Fault::bufferMismatch, 1),
                  UC_LOG_W,
                  "EP{} OUT: Buffer mismatch - HW indicates buffer1 but state expects buffer0",
                  EP);
                return 0;
            }
            return readBuffer<1>(dest);
        } else {
            return readBuffer<0>(dest);
        }
    }

    template<std::size_t Buffer = 0>
    static constexpr std::uint16_t getBufferOffset() {
        return static_cast<std::uint16_t>(getBufferAddress<Buffer>() - BufferRegs::baseAddr);
    }

    template<bool Last = false>
    static bool armReceive(std::size_t maxSize) {
        static_assert(!isIn, "armReceive only valid for OUT endpoints");
        return tryTransfer<Last>(maxSize);
    }

    static void stall() {
        apply(set(BothBuffersControlReg::stall));

        if constexpr(EP == 0) {
            if constexpr(isIn) {
                apply(set(Regs::EP_STALL_ARM::ep0_in));
            } else {
                apply(set(Regs::EP_STALL_ARM::ep0_out));
            }
        }
    }

    // EP_ABORT is shared by every endpoint and written from the USB interrupt too: one store to its
    // SET / CLR alias (RP2040 datasheet 2.1.2, RP2350 2.1.3), no read-modify-write to race with.
    static void abort() { apply(Kvasir::Register::atomic(set(abortBit))); }

    // The buffers emptied first, then the abort let go: "A NAK will be sent for every access to the endpoint until
    // this bit is cleared ... EP_ABORT_DONE is set when it is safe to modify the buffer control register" (RP2350
    // datasheet, USB EP_ABORT). The other order left the packet armed before the abort live for the moment between
    // the two writes: a host's OUT packet NAKed during the abort went into it on its retry, was ACKed, and was wiped
    // by the clear behind it - and the controller's buffer select had moved past it, so every packet after it was a
    // toggle repeat to the controller (a session's first request lost on USB, seen on the board).
    static void abortDone() {
        clearBufferControl();
        apply(Kvasir::Register::atomic(clear(abortBit)));
    }

    // Drops whatever is armed (EP0, when a SETUP arrives). The buffer selection stays: an
    // abandoned buffer never completed, so nothing toggled it.
    static void cancelTransfer() { clearBufferControl(); }

    // Takes the armed packets back. The controller answers with abort_done, and there
    // cancelComplete() finishes it.
    static void cancel() { abort(); }

    // How many armed packets were never sent (IN), with the cursor that advanced on arming moved
    // back over them.
    static std::size_t cancelComplete() {
        // Only what the controller still holds was never sent (or, OUT, never filled).
        std::size_t const unsent = armedBuffers();
        abortDone();
        rewindArmed(unsent);
        return unsent;
    }

    static void reset() { state.reset(); }

    // Only with nothing armed (after a cancel, BulkEndpoints / InterruptEndpoint): the buffer select starts again
    // with the toggle.
    static void resetDataToggle() {
        state.resetPid();
        state.resetBuffer();
    }

    // Aborted packets were never sent: a cursor that advanced on arming moves back with them.
    static void rewindArmed(std::size_t count) {
        for(std::size_t i = 0; i != count; ++i) {
            state.toggleBuffer();
            state.togglePid();
        }
    }

    static void clearStall() {
        apply(clear(BothBuffersControlReg::stall));

        if constexpr(EP == 0) {
            if constexpr(isIn) {
                apply(clear(Regs::EP_STALL_ARM::ep0_in));
            } else {
                apply(clear(Regs::EP_STALL_ARM::ep0_out));
            }
        }
    }

    static void setupEndpoint() {
        using EPReg   = std::conditional_t<isIn,
                                           typename BufferRegs::template EP<EP>::IN_CONTROL,
                                           typename BufferRegs::template EP<EP>::OUT_CONTROL>;
        using RegType = typename EPReg::ENDPOINT_TYPEValC;
        constexpr auto regValue = []() {
            if constexpr(Type == EndpointTransferType::bulk) {
                return RegType::bulk;
            } else if constexpr(Type == EndpointTransferType::interrupt) {
                return RegType::interrupt;
            } else if constexpr(Type == EndpointTransferType::isochronous) {
                return RegType::isochronous;
            } else {
                return RegType::control;
            }
        }();
        if constexpr(EP != 0) {
            apply(EPReg::overrideDefaults(
              set(EPReg::enable),
              write(regValue),
              write(EPReg::double_buffered, Kvasir::Register::value<doubleBuffered ? 1 : 0>()),
              set(EPReg::interrupt_per_buff),
              write(EPReg::buffer_address, Kvasir::Register::value<getBufferOffset()>())));
        }
    }

    // OUT, optional in Backend.hpp: zero this endpoint's DPRAM buffers, both of a double-buffered one. A packet read
    // out of a buffer stays there until the next one fills it, so a request that carried something secret (a key) is
    // still in the controller's memory. Nothing is touched while a completed packet waits there to be read (its
    // BUFF_STATUS bit: the interrupt has not taken it yet) - false then, try again once it is read. A buffer armed for
    // the next packet is zeroed too: call it with the controller's interrupt masked, where the host sends nothing (it
    // waits for an answer). A packet arriving in the middle of it reaches the application damaged: a framed protocol's
    // check has to find that.
    static bool wipeBuffers()
        requires(!isIn)
    {
        constexpr auto pending = Kvasir::Register::bit<epBit>(Regs::BUFF_STATUS::FULLREGISTER);
        if(apply(read(pending)) != 0) { return false; }
        static constexpr std::array<std::byte, Kvasir::USB::maxPacketSize> zeros{};
        Kvasir::Memory::storeBytesAligned(getBufferAddress<0>(), zeros.data(), zeros.size());
        if constexpr(doubleBuffered) {
            Kvasir::Memory::storeBytesAligned(getBufferAddress<1>(), zeros.data(), zeros.size());
        }
        return true;
    }
};
}   // namespace Kvasir::USB::Detail
