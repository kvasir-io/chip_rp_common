#pragma once
// One raw burn of an RP2350 OTP row through the OTP block's SBPI bridge, without chip headers: the sequence the boot ROM
// programs a row with (pico-bootrom-rp2350 varm_otp.c: the RQ/CQ tables :41-80, the bridge access :88-181, prepare /
// program / cleanup :203-236; bootrom_otp.h the targets and the DAP/PMC registers) - but with the DAP's DPCR as the
// caller picks it (SbpiDpcr), and every wait bounded: an instruction the bridge MISSes or never finishes, or a PMC that
// stays busy, ends the burn as failed (the ROM spins). The STOP after START and the cleanup are sent whatever happened
// before, so the DAP is back in its boot configuration and the OTP windows read again.
//
// Sbpi::Burn runs on a Bridge, the four OTP block registers it touches (SBPI_INSTR, SBPI_STATUS, SBPI_RDATA_0, USR) as
// what they carry - an instruction's fields, the done and miss flags, the byte read, the USER interface on or off -, so
// the host test (tests/otp_sbpi_test.cpp) drives it on a simulated one; OtpAccess.hpp's burnBySbpi() runs it on the
// registers through their generated fields, interrupts masked, and checks there that those fields put the ROM's
// instruction words together. Nothing here looks at a lock: a burn below the ROM programs what the caller asks, so a
// caller holds itself to the page locks.
#include <array>
#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace Kvasir { namespace Otp {
    /// The DAP's DPCR (RQ10: {MUXQ[1:0], PASS, BRPGEN, BRPDIS, ECCTST, ECCGEN, ECCDIS}) a burn programs with.
    enum class SbpiDpcr : std::uint8_t {
        /// ECCDIS: what the boot ROM's raw write programs with (varm_otp.c RQ_CQ_DAP_PROG_RAW).
        rom = 0x01,
        /// ECCDIS | BRPDIS: the macro's bit repair by polarity off, which the ROM leaves on. A row whose two flags are
        /// set (a sealed row) takes a further bit only so: 0 of 6 rows with `rom`, 6 of 6 with this, measured on an
        /// RP2350-A2 and an -A4.
        bitRepairOff = 0x09,
    };

    namespace Sbpi {
        // the bridge's targets and their registers (bootrom_otp.h)
        inline constexpr std::uint8_t targetDap     = 0x02U;
        inline constexpr std::uint8_t targetPmc     = 0x3AU;
        inline constexpr std::uint8_t regRead       = 0x80U;
        inline constexpr std::uint8_t regWrite      = 0xC0U;
        inline constexpr std::uint8_t dapDr0        = 0x00U;
        inline constexpr std::uint8_t dapDr1        = 0x01U;
        inline constexpr std::uint8_t dapEcc        = 0x20U;
        inline constexpr std::uint8_t dapRq0        = 0x30U;   // RQ0..RQ11, CQ0, CQ1: one table
        inline constexpr std::uint8_t dapCq0        = 0x3CU;
        inline constexpr std::uint8_t dapCq1        = 0x3DU;
        inline constexpr std::uint8_t pmcCtrlStatus = 0x3FU;
        inline constexpr std::uint8_t pmcStart      = 0x01U;
        inline constexpr std::uint8_t pmcStop       = 0x02U;
        inline constexpr std::uint8_t pmcBusy       = 0x80U;   // PMC CTRL_STATUS while it programs
        // PMC CTRL_STATUS before a raw burn: the maximum soak limit, the ECC and BRP stages skipped
        inline constexpr std::uint8_t pmcProgRawCtrl = 0x0AU;

        /// RQ0..RQ11, CQ0, CQ1 of a target, in register order from dapRq0.
        using Table                            = std::array<std::uint8_t, 14>;
        inline constexpr std::size_t dpcrIndex = 10;   // RQ10
        static_assert(dapRq0 + Table{}.size() - 1U == dapCq1 && dapCq0 == dapRq0 + 12U,
                      "the RQ/CQ table: RQ0 at 0x30 .. CQ1 at 0x3D (bootrom_otp.h)");

        // varm_otp.c rq_cq_seq_table: the DAP after boot, the DAP and the PMC for a raw burn
        // clang-format off: one table a line, as the ROM's source lays them out
        inline constexpr Table dapInit   {0x01, 0x6E, 0x09, 0x04, 0x00, 0x00, 0x1F, 0x01, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00};
        inline constexpr Table dapProgRaw{0x01, 0x48, 0x29, 0x04, 0x00, 0x00, 0x1F, 0x01, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00};
        inline constexpr Table pmcProgRaw{0x01, 0x48, 0x13, 0xDB, 0x8F, 0x47, 0x81, 0x4B, 0x12, 0x0E, 0x5D, 0x02, 0x0A, 0x00};
        // clang-format on
        static_assert(dapProgRaw[dpcrIndex] == static_cast<std::uint8_t>(SbpiDpcr::rom),
                      "SbpiDpcr::rom is the ROM's raw-write DPCR");
        static_assert(dapInit[dpcrIndex] == 0x00U,
                      "after boot the DAP's DPCR is 0");

        /// How often a wait for one instruction polls: the bridge answers in microseconds.
        inline constexpr std::size_t polls = 100'000;

        /// A Bridge's free-running microsecond counter (TIMER0's raw count on the chip), wrapping after ~71 minutes:
        /// a difference of two readings is the time between them.
        using Micros = std::chrono::duration<std::uint32_t, std::micro>;
        /// How long the PMC may stay busy after START before the burn is given up (STOP, then the cleanup): a bound, not
        /// a measurement - no datasheet gives a row's programming time, and the boot ROM waits without one. Interrupts
        /// stay masked meanwhile: a caller's watchdog must outlast it.
        inline constexpr Micros programTimeout{std::chrono::seconds{1}};
        /// The PMC's polls when the counter stands still (a TIMER whose tick does not run): far beyond programTimeout
        /// at any clock, so it bounds only a wait the counter cannot.
        inline constexpr std::size_t programPolls = 2'000'000;

        /// One instruction to the bridge: SBPI_INSTR's fields (RP2350 datasheet 13.9) but EXEC, which every one sets,
        /// and PAYLOAD_SIZE_M1, 0 (one byte) in every one the ROM sends.
        struct Instruction {
            bool         isWrite;      // IS_WR
            bool         hasPayload;   // HAS_PAYLOAD
            std::uint8_t target;       // TARGET: targetDap or targetPmc
            std::uint8_t cmd;          // CMD: regWrite / regRead | a register, or a command
            std::uint8_t shortWdata;   // SHORT_WDATA: the byte a write takes, 0 otherwise

            constexpr bool operator==(Instruction const&) const = default;
        };

        // The instructions (varm_otp.c s_varm_otp_sbpi_write_byte, inline_s_otp_sbpi_read_byte,
        // inline_s_otp_sbpi_cmd): one byte written (its low 8 bits, as the ROM masks it), one byte read, a command
        // without payload.
        [[nodiscard]] constexpr Instruction writeByteInstr(std::uint8_t  target,
                                                           std::uint8_t  addr,
                                                           std::uint32_t data) {
            return {.isWrite    = true,
                    .hasPayload = true,
                    .target     = target,
                    .cmd        = static_cast<std::uint8_t>(regWrite | addr),
                    .shortWdata = static_cast<std::uint8_t>(data & 0xFFU)};
        }

        [[nodiscard]] constexpr Instruction readByteInstr(std::uint8_t target,
                                                          std::uint8_t addr) {
            return {.isWrite    = false,
                    .hasPayload = true,
                    .target     = target,
                    .cmd        = static_cast<std::uint8_t>(regRead | addr),
                    .shortWdata = 0U};
        }

        [[nodiscard]] constexpr Instruction commandInstr(std::uint8_t target,
                                                         std::uint8_t cmd) {
            return {.isWrite    = true,
                    .hasPayload = false,
                    .target     = target,
                    .cmd        = cmd,
                    .shortWdata = 0U};
        }

        /// The DAP's table for a burn with @p dpcr: the ROM's raw one, RQ10 replaced.
        [[nodiscard]] constexpr Table dapProg(SbpiDpcr dpcr) {
            Table dap      = dapProgRaw;
            dap[dpcrIndex] = static_cast<std::uint8_t>(dpcr);
            return dap;
        }

        /// SBPI_STATUS's two flags of the last instruction: done, or missed (dropped).
        struct Status {
            bool done;   // INSTR_DONE
            bool miss;   // INSTR_MISS
        };

        /// The four registers a burn touches, one access each call: SBPI_INSTR written (EXEC set), SBPI_STATUS read
        /// and its two flags cleared (one write), the byte SBPI_RDATA_0 holds read, USR written (DCTRL as asked, PD 0);
        /// and the time, a microsecond counter read.
        template<typename B>
        concept Bridge = requires(Instruction instruction, bool on) {
            B::instruct(instruction);
            { B::status() } -> std::same_as<Status>;
            B::clearStatus();
            { B::readData() } -> std::same_as<std::uint8_t>;
            B::userInterface(on);
            { B::now() } -> std::same_as<Micros>;
        };

        template<Bridge B>
        struct Burn {
            /// Burns @p word's 24 bits into @p row raw, the DAP's DPCR @p dpcr: true when every instruction was done
            /// and the PMC finished. The caller masks interrupts around it (the OTP windows answer with bus errors
            /// from prepare to cleanup) and keeps @p word to the row's 24 bits.
            [[nodiscard]] static bool run(std::uint16_t row,
                                          std::uint32_t word,
                                          SbpiDpcr      dpcr) {
                bool ok = prepare(dpcr);
                ok      = ok && program(row, word);
                cleanup();
                return ok;
            }

            /// varm_otp.c s_varm_otp_wait_sbpi_done(): wait for DONE or MISS, then clear both; false for a MISS or
            /// no answer in `polls` reads.
            [[nodiscard]] static bool waitDone() {
                for(std::size_t poll = 0; poll < polls; ++poll) {
                    Status const status = B::status();
                    if(status.done | status.miss) {   // both flags in one test
                        B::clearStatus();
                        return !status.miss;
                    }
                }
                return false;
            }

            [[nodiscard]] static bool writeByte(std::uint8_t  target,
                                                std::uint8_t  addr,
                                                std::uint32_t data) {
                B::instruct(writeByteInstr(target, addr, data));
                return waitDone();
            }

            [[nodiscard]] static std::optional<std::uint8_t> readByte(std::uint8_t target,
                                                                      std::uint8_t addr) {
                B::instruct(readByteInstr(target, addr));
                if(!waitDone()) { return std::nullopt; }
                return B::readData();
            }

            [[nodiscard]] static bool command(std::uint8_t target,
                                              std::uint8_t cmd) {
                B::instruct(commandInstr(target, cmd));
                return waitDone();
            }

            /// s_otp_configure_rq_cq(): RQ0..CQ1 of @p target; stops at the first instruction not done.
            [[nodiscard]] static bool configure(std::uint8_t target,
                                                Table const& table) {
                bool ok = true;
                for(std::size_t index = 0; index < table.size(); ++index) {
                    ok = ok
                      && writeByte(target, static_cast<std::uint8_t>(dapRq0 + index), table[index]);
                }
                return ok;
            }

            /// s_varm_otp_program_prepare(), the DAP's DPCR @p dpcr: USR 0 (the bridge on), the DAP's and the PMC's
            /// tables, the PMC's control.
            [[nodiscard]] static bool prepare(SbpiDpcr dpcr) {
                B::userInterface(false);
                return configure(targetDap, dapProg(dpcr)) && configure(targetPmc, pmcProgRaw)
                    && writeByte(targetPmc, pmcCtrlStatus, pmcProgRawCtrl);
            }

            /// s_varm_otp_program_blocking(): the row, its three bytes, START, wait while the PMC is busy (for
            /// programTimeout at most, by the counter, or programPolls polls), STOP - the STOP also after a failure, so
            /// the PMC is left idle as the ROM leaves it.
            [[nodiscard]] static bool program(std::uint16_t row,
                                              std::uint32_t word) {
                bool ok            = writeByte(targetDap, dapCq0, row)
                                  && writeByte(targetDap, dapCq1, std::uint32_t{row} >> 8U)
                                  && writeByte(targetDap, dapDr0, word)
                                  && writeByte(targetDap, dapDr1, word >> 8U)
                                  && writeByte(targetDap, dapEcc, word >> 16U) && command(targetPmc, pmcStart);
                bool done          = false;
                Micros const start = B::now();
                for(std::size_t poll = 0; ok && !done && poll < programPolls; ++poll) {
                    auto const status = readByte(targetPmc, pmcCtrlStatus);
                    ok                = status.has_value();
                    done              = ok && (*status & pmcBusy) == 0U;
                    if(!done && B::now() - start > programTimeout) { break; }
                }
                bool const stopped = command(targetPmc, pmcStop);
                return ok && done && stopped;
            }

            /// s_varm_otp_program_cleanup(): the DAP back to its boot configuration, USR.DCTRL (the OTP windows read
            /// again).
            static void cleanup() {
                static_cast<void>(configure(targetDap, dapInit));
                B::userInterface(true);
            }
        };
    }   // namespace Sbpi
}}   // namespace Kvasir::Otp
