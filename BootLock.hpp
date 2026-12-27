#pragma once
#ifndef KVASIR_CHIP_RP2350
    #error "the boot locks exist on the RP2350 only"
#endif
// The RP2350's boot locks (BOOTRAM BOOTLOCK0..7): who uses a block the boot ROM uses too. Taken around a boot ROM call
// (BootInfo.hpp, ChainImage.hpp) and, lock 0, for as long as a hash of the image runs on the SHA-256 block (Sha256.hpp).
#include "peripherals/BOOTRAM.hpp"

#include <cstdint>
#include <kvasir/Register/Register.hpp>

namespace Kvasir {
namespace Bootrom {

    /// The boot locks (RP2350 datasheet 5.4.4; BOOTRAM BOOTLOCK0..7, 4.3 Table 448). With lock checking on (lock 7
    /// claimed), a boot ROM function that uses one of these resources returns BOOTROM_ERROR_LOCK_REQUIRED (-19) unless
    /// its lock is claimed too (pico-bootrom inline_s_lock_check: SHA-256 for get_partition_table_info,
    /// load_partition_table and the other partition scans, OTP for otp_access, FLASH_OP for the checked flash_op).
    /// Kvasir never turns checking on, but a boot stage before it may have and left it so - a pico-sdk bootloader
    /// (picotool's decryption stage) does, and the image it chains into runs with it.
    enum class BootLock : std::uint8_t {
        sha256  = 0,
        flashOp = 1,
        otp     = 2,
        enable  = 7,   ///< claimed = the boot ROM checks the other locks
    };

    /// BOOTROM_ERROR_LOCK_REQUIRED (RP2350 datasheet 5.4.3, the table of error codes).
    inline constexpr int lockRequired = -19;

}   // namespace Bootrom

namespace Detail {
    using BootRam = Kvasir::Peripheral::BOOTRAM::Registers<>;

    template<Bootrom::BootLock Lock>
    constexpr auto bootLockField() {
        if constexpr(Lock == Bootrom::BootLock::sha256) {
            return BootRam::BOOTLOCK0::bootlock0;
        } else if constexpr(Lock == Bootrom::BootLock::flashOp) {
            return BootRam::BOOTLOCK1::bootlock1;
        } else if constexpr(Lock == Bootrom::BootLock::otp) {
            return BootRam::BOOTLOCK2::bootlock2;
        } else {
            static_assert(Lock == Bootrom::BootLock::enable);
            return BootRam::BOOTLOCK7::bootlock7;
        }
    }

    /// One try: a BOOTLOCKn read claims and answers non-zero, or answers 0 (RP2350 datasheet 4.3 Table 448).
    template<Bootrom::BootLock Lock>
    [[nodiscard]] inline bool claimBootLock() {
        return get<0>(apply(read(bootLockField<Lock>()))) != 0U;
    }

    /// Any write releases (Table 448).
    template<Bootrom::BootLock Lock>
    inline void releaseBootLock() {
        apply(write(bootLockField<Lock>(), Kvasir::Register::value<0U>()));
    }

    /// Whether this image hashes on the SHA-256 block itself: set by the driver's Startup entry (Sha256.hpp), once it has
    /// released lock 0. From then on a lock 0 that cannot be claimed is a hash of this image in flight, or the other core
    /// (or what this call interrupted) inside a boot ROM function that hashes. A boot ROM function that hashes would run
    /// over either: the wrappers in BootInfo.hpp answer lockRequired instead of calling it.
    /// Without the driver nothing here uses the block, and a lock 0 found claimed was left by the image that chained into
    /// this one (ChainImage.hpp): no reason to refuse.
    inline constinit bool sha256Driven{};
}   // namespace Detail

namespace Bootrom {

    /// Claims a boot lock for its lifetime, if it can (`held()`). One try, no waiting - a lock someone else holds is
    /// reported and not released here. It costs a read and a write. Not reentrant: a nested guard of the same lock gets
    /// held() == false and leaves the release to the outer.
    template<BootLock Lock>
    class BootLockGuard {
    public:
        BootLockGuard() : held_{Detail::claimBootLock<Lock>()} {}

        ~BootLockGuard() {
            if(held_) { Detail::releaseBootLock<Lock>(); }
        }

        BootLockGuard(BootLockGuard const&)            = delete;
        BootLockGuard& operator=(BootLockGuard const&) = delete;
        BootLockGuard(BootLockGuard&&)                 = delete;
        BootLockGuard& operator=(BootLockGuard&&)      = delete;

        [[nodiscard]] bool held() const { return held_; }

    private:
        bool held_;
    };

}   // namespace Bootrom
}   // namespace Kvasir
