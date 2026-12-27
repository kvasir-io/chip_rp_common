#pragma once
// sha256_driver_test.cpp's stand-in for XipControl.hpp: a host has no XIP window to switch off.
#include <kvasir/Util/attributes.hpp>

namespace Kvasir::Flash {
struct XipDisabler {};

struct XipGuard {
    explicit XipGuard(XipDisabler&) {}
};
}   // namespace Kvasir::Flash
