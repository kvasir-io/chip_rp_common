# chip_rp_common

The drivers the RP2040 and the RP2350 share, for the [Kvasir SDK](https://github.com/kvasir-io/Kvasir_SDK). It is a
submodule of each chip package, [chip_rp2350](https://github.com/kvasir-io/chip_rp2350) and
[chip_rp2040](https://github.com/kvasir-io/chip_rp2040), at `src/chip/rp_common`, so a firmware includes a driver as
`<chip/rp_common/UART.hpp>` and never needs this repository by itself.

What differs between the two chips - which pins, how many DMA channels, which interrupts - comes from the package's
`chip/PinConfig.hpp`, `chip/Blocks.hpp` and `chip/RpTraits.hpp`. A driver for a block only the RP2350 has (`Trng.hpp`,
`Sha256.hpp`, `Powman.hpp`, `Qmi.hpp`, `Otp.hpp`) is here too.

| Headers | For |
|---|---|
| `clock_config.hpp`, `Clocks.hpp`, `ClockOutput.hpp`, `DegradedBoot.hpp` | the clock tree, a clock on a pin, a boot with a dead crystal |
| `Io.hpp`, `GpioIrq.hpp`, `pwm.hpp`, `ADC.hpp` | pins, their interrupts, PWM, ADC |
| `UART.hpp`, `UARTStream.hpp`, `I2CQueued.hpp`, `SPIQueued.hpp`, `usb.hpp` | the buses |
| `PIO.hpp`, `PioStateMachine.hpp`, `pio/` | PIO programs written in C++, and drivers made of them: WS2812, I2S, QSPI displays, SWD |
| `DMA.hpp`, `DmaCrc.hpp` | DMA, and its checksum unit |
| `Timer.hpp`, `Rtc.hpp`, `Powman.hpp`, `watchdog.hpp` | time and the watchdog |
| `flash.hpp`, `FlashRegion.hpp`, `Xip.hpp`, `Qmi.hpp` | the flash |
| `Multicore.hpp`, `Sio.hpp` | the second core |
| `BootromReboot.hpp`, `chip_reset.hpp`, `BootInfo.hpp` | reboots, the reset cause, what the boot ROM says |

`tests/` runs on a PC: `cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build`.

## License

[MIT](LICENSE)
