// A DMA bus error through the chip's real drivers: it must reach the driver's user as an error, never as a finished
// transfer, and the channel must run the next transfer without a reset. The controller is SimDma.hpp's.
#include "chip/rp_common/DMA.hpp"

#include "SimDma.hpp"
#include "chip/rp_common/ADC.hpp"
#include "chip/rp_common/DmaCrc.hpp"
#include "chip/rp_common/PioSpiQueued.hpp"
#include "chip/rp_common/SPIQueued.hpp"
#include "chip/rp_common/UART.hpp"
#include "chip/rp_common/UARTStream.hpp"
#include "chip/rp_common/pio/I2sOut.hpp"
#include "chip/rp_common/pio/ws2812.hpp"
#include "harness/PanicCatcher.hpp"   // the drivers' checks need a panic to link; none is expected

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ratio>
#include <span>
#include <type_traits>

namespace {
using namespace Kvasir::Test;
using namespace std::chrono_literals;

// simulated time
struct Clock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<Clock>;
    static inline time_point t{1s};

    static time_point now() { return t; }
};

template<int P>
using Gpio = Kvasir::Io::PinLocation<0, P>;

struct DmaConfig {
    static constexpr int      numberOfChannels     = 4;
    static constexpr int      callbackFunctionSize = 8;
    static constexpr unsigned interruptInstance    = 0;
};

using Dma          = Kvasir::DMA::DmaBase<DmaConfig>;
using C            = Dma::Channel;
constexpr auto low = Dma::Priority::low;

SimDma sim;

void isr() {
    if((sim.raw & sim.enabled) != 0U) { Dma::onIsr(); }
}

void fresh() {
    recorder.reset();
    sim = SimDma{};
    sim.install();
    sim.enabled = 0xFU;
    Clock::t += 1s;
}

// ---- the DMA layer

void busErrorAbortStart(char const*   name,
                        std::uint32_t flags) {
    test(name);
    fresh();
    static constexpr Kvasir::DMA::ChannelConfig config{};
    unsigned                                    ends   = 0;
    auto const                                  count  = [end = &ends] { ++*end; };
    auto const                                  errors = Dma::busErrors();
    Dma::start<C::ch0, config>(0x2000'0000U, 0x2000'1000U, 8, count);
    CHECK_EQ(sim.ch[0].starts, 1U);
    sim.busError(0, flags, 3, 4);
    isr();
    CHECK_EQ(ends, 1U);   // the interrupt comes for an error too
    CHECK(!Dma::ready<C::ch0>());
    CHECK(Dma::busError<C::ch0>());
    CHECK(Dma::abort<C::ch0>());
    CHECK(Dma::ready<C::ch0>());
    CHECK(!Dma::busError<C::ch0>());
    CHECK_EQ(Dma::busErrors(), errors + 1U);
    Dma::start<C::ch0, config>(0x2000'0000U, 0x2000'1000U, 8, count);
    CHECK_EQ(sim.ch[0].refused, 0U);
    CHECK_EQ(sim.ch[0].starts, 2U);
    sim.complete(0, 4);
    isr();
    CHECK_EQ(ends, 2U);
    CHECK(Dma::ready<C::ch0>());
}

// ---- the two UART drivers

struct UartConfig {
    static constexpr auto clockSpeed    = 150'000'000U;
    static constexpr auto baudRate      = 1'000'000U;
    static constexpr auto instance      = 0;
    static constexpr auto txPinLocation = Gpio<0>{};
    static constexpr auto rxPinLocation = Gpio<1>{};
    static constexpr auto dataBits      = Kvasir::Hal::Uart::DataBits::bits8;
    static constexpr auto parity        = Kvasir::Hal::Uart::Parity::none;
    static constexpr auto stopBits      = Kvasir::Hal::Uart::StopBits::stop1;
    static constexpr auto isrPriority   = 3;
};

using Uart   = Kvasir::UART::UartBehavior<UartConfig, Clock, Dma, C::ch0, low, 64>;
using Stream = Kvasir::UART::UartStream<UartConfig,
                                        Clock,
                                        Dma,
                                        Kvasir::UART::TxStream<C::ch0, 64>,
                                        Kvasir::UART::RxRing<C::ch1, 64, 4>>;

// UART0 set up and idle
void uartRegisters() {
    using R                                        = Kvasir::Peripheral::UART::Registers<0>;
    recorder.model(R::UARTIBRD::Addr::value).value = 13;
    recorder.model(R::UARTCR::Addr::value).value
      = R::UARTCR::uarten.mask | R::UARTCR::txe.mask | R::UARTCR::rxe.mask;
    recorder.model(R::UARTDMACR::Addr::value).value
      = R::UARTDMACR::txdmae.mask | R::UARTDMACR::rxdmae.mask;
    recorder.model(R::UARTFR::Addr::value).value = 0;
}

void uartTransmit(char const*   name,
                  std::uint32_t done) {
    using State = Uart::OperationState;
    test(name);
    fresh();
    uartRegisters();
    static std::array<std::byte, 16> const bytes{};
    auto const                             timeouts = Uart::txTimeouts();
    CHECK_EQ(Uart::send(bytes), 16U);
    CHECK_EQ(sim.ch[0].starts, 1U);
    sim.busError(0, SimDma::readFailed, done, 1);
    isr();
    CHECK(Uart::operationState() != State::succeeded);
    Clock::t += 10ms;
    CHECK(Uart::operationState() == State::failed);
    CHECK_EQ(Uart::txTimeouts(), timeouts + 1U);
    CHECK_EQ(Uart::send(bytes), 16U);
    CHECK_EQ(sim.ch[0].refused, 0U);
    CHECK_EQ(sim.ch[0].starts, 2U);
    sim.complete(0, 1);
    isr();
    CHECK(Uart::operationState() == State::succeeded);
}

void streamTransmit(char const*   name,
                    std::uint32_t done) {
    test(name);
    fresh();
    uartRegisters();
    Stream::runtimeInit();
    std::array<std::byte, 16> const bytes{};
    auto const                      timeouts = Stream::txTimeouts();
    CHECK_EQ(Stream::write(bytes), 16U);
    CHECK_EQ(sim.ch[0].starts, 1U);
    sim.busError(0, SimDma::readFailed, done, 1);
    isr();
    static_cast<void>(Stream::txFree());   // the watch's first look
    Clock::t += 10ms;
    CHECK(Stream::txFailed());
    CHECK_EQ(Stream::txTimeouts(), timeouts + 1U);
    CHECK_EQ(Stream::write(bytes), 16U);
    CHECK_EQ(sim.ch[0].refused, 0U);
    CHECK_EQ(sim.ch[0].starts, 2U);
    sim.complete(0, 1);
    isr();
    CHECK(!Stream::txFailed());
    CHECK(Stream::txIdle());
}

void streamReceive(char const*   name,
                   std::uint32_t flags,
                   std::uint32_t done,
                   bool          readerFirst = false) {
    test(name);
    fresh();
    uartRegisters();
    Stream::runtimeInit();
    auto const restarts = Stream::rxLost().restarts;
    CHECK_EQ(sim.ch[1].starts, 1U);
    sim.busError(1, flags, done, 0);
    if(!readerFirst) { isr(); }
    CHECK(Stream::readReserve().empty());   // nothing of the segment is handed out as received
    isr();
    CHECK_EQ(Stream::rxLost().restarts, restarts + 1U);
    CHECK_EQ(sim.ch[1].refused, 0U);
    CHECK_EQ(sim.ch[1].starts, 2U);
}

// ---- the queued SPI master

struct SpiConfig {
    static constexpr auto clockSpeed       = 150'000'000U;
    static constexpr auto instance         = 0;
    static constexpr auto sclkPinLocation  = Gpio<18>{};
    static constexpr auto mosiPinLocation  = Gpio<19>{};
    static constexpr auto misoPinLocation  = Gpio<16>{};
    static constexpr auto baudRate         = 1'000'000U;
    static constexpr auto maxBaudRateError = std::ratio<1, 10>{};
    static constexpr auto isrPriority      = 3;
    static constexpr auto mode             = Kvasir::Hal::ClockMode::mode0;
};

using SpiChannels = Kvasir::SPI::QueuedDma<Dma, C::ch0, C::ch1, low>;
using Spi         = Kvasir::SPI::SPIQueued<SpiConfig, Clock, Dma, SpiChannels, 4, 16>;

struct PioSpiConfig {
    static constexpr auto clockSpeed  = 150'000'000U;
    static constexpr auto pioInstance = 0;
    static constexpr auto smInstance  = 2;
    using Sck                         = Gpio<18>;
    using Mosi                        = Gpio<19>;
    using Miso                        = Gpio<16>;
    static constexpr std::chrono::nanoseconds misoRoundTripMin{14};
    static constexpr std::chrono::nanoseconds misoRoundTripMax{18};
};

using PioSpi = Kvasir::SPI::PioSpiQueued<PioSpiConfig, Clock, Dma, SpiChannels, 4, 16>;

unsigned spiOk;
unsigned spiFailed;

// a request long enough for the DMA on both masters
template<typename Master>
bool spiSubmit() {
    static std::array<std::byte, 64> const tx{};
    static std::array<std::byte, 64>       rx{};
    typename Master::Request               request{};
    if constexpr(std::is_same_v<Master, Spi>) {
        request.setup
          = Spi::setup(Kvasir::Hal::ClockMode::mode0, 1'000'000U * Kvasir::Units::si::hertz);
    }
    request.tx       = tx;
    request.rx       = rx;
    request.callback = [](Kvasir::Bus::Outcome outcome) {
        ++(outcome == Kvasir::Bus::Outcome::ok ? spiOk : spiFailed);
    };
    return Master::submit(request);
}

template<typename Master>
void spiAgain() {
    CHECK_EQ(spiOk, 0U);
    CHECK_EQ(spiFailed, 1U);
    CHECK(spiSubmit<Master>());
    CHECK_EQ(sim.ch[0].refused + sim.ch[1].refused, 0U);
    CHECK_EQ(sim.ch[1].starts, 2U);
    sim.complete(0, 1);
    sim.complete(1, 0);
    isr();
    CHECK_EQ(spiOk, 1U);
}

template<typename Master>
void spiReceive(char const*   name,
                std::uint32_t flags) {
    test(name);
    fresh();
    spiOk = spiFailed = 0;
    CHECK(spiSubmit<Master>());
    sim.busError(1, flags, 5, 0);
    isr();
    spiAgain<Master>();
}

template<typename Master>
void spiTransmit(char const* name) {
    test(name);
    fresh();
    spiOk = spiFailed = 0;
    CHECK(spiSubmit<Master>());
    sim.busError(0, SimDma::readFailed, 5, 1);
    isr();
    Clock::t += 100ms;
    Master::turn();
    spiAgain<Master>();
}

// ---- the CRC sniffer

void sniffer() {
    using Sniffed            = Dma::Regs::SNIFF_DATA;
    namespace Crc            = Kvasir::DmaCrc;
    using Calc               = Crc::SnifferCalc<Kvasir::Crc::Presets::crc32IsoHdlc, Dma, C::ch0>;
    static auto const  bytes = std::to_array<char>({'1', '2', '3', '4', '5', '6', '7', '8', '9'});
    auto const         data  = std::as_bytes(std::span{bytes});
    constexpr unsigned sum   = 0x1234'5678U;
    auto const         run = [data] { return Crc::sniff<Crc::Sniff::crc32(), Dma, C::ch0>(data); };
    static constexpr auto fails = [](std::uint32_t flags) {
        sim.onStart = [flags](std::size_t n) { sim.busError(n, flags, 3, 1); };
    };
    for(auto const flags : {SimDma::readFailed, SimDma::writeFailed, SimDma::errorFlags}) {
        test("sniffer: a bus error in a sum");
        fresh();
        recorder.model(Sniffed::Addr::value).onRead = [](unsigned) { return sum; };
        auto const errors                           = Crc::failures().busErrors;
        fails(flags);
        auto const failed = run();
        CHECK(!failed && failed.error() == Crc::Failure::busError);
        CHECK_EQ(Crc::failures().busErrors, errors + 1U);
        // no way to say it failed: the software's CRC, never what the sniffer holds
        CHECK_EQ(Calc::calc(data), 0xCBF4'3926U);
        sim.onStart     = [](std::size_t n) { sim.complete(n, 1); };
        auto const good = run();
        CHECK(good && *good == sum);
        CHECK_EQ(sim.ch[0].refused, 0U);
        CHECK_EQ(sim.ch[0].starts, 3U);
    }
}

// ---- the ADC's buffers

// the first ADC input of the part, as in instantiate.cpp: GPIO26, on the RP2350B GPIO40
#ifdef KVASIR_CHIP_RP2350B
using AdcPin = Gpio<40>;
#else
using AdcPin = Gpio<26>;
#endif

struct AdcConfig {
    static constexpr auto clockSpeed           = 48'000'000U;
    static constexpr auto sampleRate           = 100'000U;
    static constexpr auto callbackFunctionSize = 8;
    static constexpr auto isrPriority          = 3;
    static constexpr auto pins                 = brigand::list<AdcPin>{};
};

using Adc = Kvasir::ADC::ADCDmaBehavior<AdcConfig, Dma, C::ch2, low, 16>;

unsigned adcBuffers;

void adc(char const*   name,
         std::uint32_t flags) {
    using R = Kvasir::Peripheral::ADC::Registers<0>;
    test(name);
    fresh();
    auto const errors                          = Adc::busErrors();
    adcBuffers                                 = 0;
    recorder.model(R::CS::Addr::value).onRead  = [](unsigned v) { return v | R::CS::ready.mask; };
    recorder.model(R::FCS::Addr::value).onRead = [](unsigned) { return R::FCS::empty.mask; };
    Adc::start([](std::span<std::uint16_t>, std::size_t) { ++adcBuffers; });
    CHECK_EQ(sim.ch[2].starts, 1U);
    sim.busError(2, flags, 7, 0);
    isr();
    CHECK_EQ(adcBuffers, 0U);
    CHECK_EQ(Adc::busErrors(), errors + 1U);
    CHECK_EQ(Adc::overruns(), 0U);
    CHECK_EQ(Adc::misalignments(), 0U);
    CHECK_EQ(sim.ch[2].refused, 0U);
    CHECK_EQ(sim.ch[2].starts, 2U);
    sim.complete(2, 0);
    isr();
    CHECK_EQ(adcBuffers, 1U);
    CHECK_EQ(Adc::busErrors(), errors + 1U);
    Adc::stop();
}

// ---- the LEDs

struct LedConfig {
    static constexpr auto clockSpeed  = 150'000'000U;
    static constexpr auto pioInstance = 0;
    static constexpr auto smInstance  = 0;
};

using Leds = Kvasir::Pio::WS2812<Clock, Gpio<21>, Dma, C::ch0, low, LedConfig>;

struct Rgb {
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
};

void leds() {
    using R = Kvasir::Peripheral::PIO::Registers<0>;
    test("WS2812: a bus error in a frame");
    fresh();
    // every machine has run dry
    recorder.model(R::FDEBUG::Addr::value).onRead
      = [](unsigned) { return R::FDEBUG::txstall.mask; };
    static std::array<Rgb, 8> frame{};
    CHECK(Leds::send(std::span<Rgb>{frame}));
    sim.busError(0, SimDma::readFailed, 5, 1);
    isr();
    Leds::turn();
    CHECK(Leds::failed());
    Clock::t += 1ms;
    CHECK(Leds::send(std::span<Rgb>{frame}));
    CHECK_EQ(sim.ch[0].refused, 0U);
    CHECK_EQ(sim.ch[0].starts, 2U);
    sim.complete(0, 1);
    Leds::turn();
    CHECK(!Leds::failed());
}

// ---- audio

struct AudioConfig {
    static constexpr auto clockSpeed   = 150'000'000U;
    static constexpr auto pioInstance  = 1;
    static constexpr auto smInstance   = 1;
    static constexpr auto sampleRate   = 48'000;
    static constexpr auto bufferFrames = 32;
};

using Audio
  = Kvasir::Pio::I2sOut<Clock, Gpio<10>, Gpio<11>, Gpio<12>, Dma, C::ch3, low, AudioConfig>;

void audio() {
    test("I2S: a bus error in a buffer");
    fresh();
    Audio::start([](std::span<Audio::Frame>) {});
    CHECK_EQ(sim.ch[3].starts, 1U);
    sim.busError(3, SimDma::readFailed, 5, 4);
    isr();
    CHECK_EQ(sim.ch[3].refused, 0U);
    CHECK_EQ(sim.ch[3].starts, 2U);
    CHECK_EQ(Audio::underrunCount(), 1U);
    CHECK_EQ(Audio::frames(), 0U);
    sim.complete(3, 4);
    isr();
    CHECK_EQ(sim.ch[3].starts, 3U);
    CHECK_EQ(Audio::frames(), 32U);
}
}   // namespace

int main() {
    busErrorAbortStart("a read error, abort, start again", SimDma::readFailed);
    busErrorAbortStart("a write error, abort, start again", SimDma::writeFailed);
    busErrorAbortStart("both errors, abort, start again", SimDma::errorFlags);
    uartTransmit("UART: a bus error in the middle of a transmit", 5);
    // READ_ADDR, one read ahead, is at the end already
    uartTransmit("UART: a bus error at the last byte", 15);
    streamTransmit("stream UART: a bus error in the middle of a run", 5);
    streamTransmit("stream UART: a bus error at the last byte of a run", 15);
    streamReceive("stream UART: a read error of the receive ring", SimDma::readFailed, 3);
    streamReceive("stream UART: a write error of the receive ring", SimDma::writeFailed, 3);
    // the count is at 0 as at a segment's end
    streamReceive("stream UART: a write error at a segment's last element",
                  SimDma::writeFailed,
                  Stream::segmentElems);
    streamReceive("stream UART: the reader looks before the interrupt of a bus error",
                  SimDma::writeFailed,
                  Stream::segmentElems,
                  true);
    spiReceive<Spi>("queued SPI: a read error of the receive channel", SimDma::readFailed);
    spiReceive<Spi>("queued SPI: a write error of the receive channel", SimDma::writeFailed);
    spiTransmit<Spi>("queued SPI: a bus error of the transmit channel");
    spiReceive<PioSpi>("queued PIO SPI: a read error of the receive channel", SimDma::readFailed);
    spiReceive<PioSpi>("queued PIO SPI: a write error of the receive channel", SimDma::writeFailed);
    spiTransmit<PioSpi>("queued PIO SPI: a bus error of the transmit channel");
    sniffer();
    adc("ADC: a read error in a buffer", SimDma::readFailed);
    adc("ADC: a write error in a buffer", SimDma::writeFailed);
    leds();
    audio();
    return report();
}
