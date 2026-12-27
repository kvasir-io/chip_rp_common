#pragma once

// sha256_driver_test.cpp's stand-in for DMA.hpp: the channel configuration updateDma() writes down. The DMA itself is a
// parameter, the test's own.
namespace Kvasir::DMA {
struct ChannelConfig {
    int  priority{};
    int  trigger{};
    int  size{};
    bool incrementRead{};
    bool incrementWrite{};
};
}   // namespace Kvasir::DMA
