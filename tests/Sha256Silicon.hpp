#pragma once
// The RP2350's SHA-256 block (datasheet 12.13) behind the tests of the hash on it: one state for the chip, sixteen words
// a block, a word written while it is not ready lost and flagged. sha256_engine_test.cpp puts Sha256Engine.hpp's `Block`
// in front of it, sha256_driver_test.cpp the registers of Sha256.hpp on the SDK's register mock.
#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>

/// The SHA-256 block: START, WDATA with BSWAP, SUM0..7, and the boot lock its driver takes.
struct Silicon {
    static constexpr std::array<std::uint32_t, 8> initial{0x6a09e667U,
                                                          0xbb67ae85U,
                                                          0x3c6ef372U,
                                                          0xa54ff53aU,
                                                          0x510e527fU,
                                                          0x9b05688cU,
                                                          0x1f83d9abU,
                                                          0x5be0cd19U};
    std::array<std::uint32_t, 8>                  sum{initial};
    std::array<std::uint32_t, 16> words{};   // the block being filled; whole, the last one
    std::size_t                   filled{};
    std::size_t        room{};   // words the block still takes before it has to be asked again
    bool               lost{};   // ERR_WDATA_NOT_RDY
    bool               claimed{};
    int                claims{};
    int                releases{};
    int                begins{};
    int                asked{};   // ready()
    int                written{};
    std::optional<int> deafAfter;   // ready() answers this often, then never again
    bool               mute{};      // no digest

    void start() {
        sum    = initial;
        filled = 0;
        lost   = false;
        room   = 0;
    }

    void word(std::uint32_t w) {
        words.at(filled++) = std::byteswap(w);   // CSR.BSWAP
        if(filled == words.size()) {
            compress();
            filled = 0;
        }
    }

private:
    // FIPS 180-4 6.2.2, the round constants 4.2.2
    static constexpr std::array<std::uint32_t, 64> k{
      0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U,
      0xab1c5ed5U, 0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU,
      0x9bdc06a7U, 0xc19bf174U, 0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU,
      0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU, 0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
      0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU,
      0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U, 0xa2bfe8a1U, 0xa81a664bU,
      0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U, 0x19a4c116U,
      0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
      0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U,
      0xc67178f2U};

    void compress() {
        std::array<std::uint32_t, 64> w{};
        std::ranges::copy(words, w.begin());
        for(std::size_t t = 16; t < w.size(); ++t) {
            auto const a = w[t - 15U];
            auto const b = w[t - 2U];
            w[t]         = w[t - 16U] + (std::rotr(a, 7) ^ std::rotr(a, 18) ^ (a >> 3U)) + w[t - 7U]
                         + (std::rotr(b, 17) ^ std::rotr(b, 19) ^ (b >> 10U));
        }
        auto [a, b, c, d, e, f, g, h] = sum;
        for(std::size_t t = 0; t < w.size(); ++t) {
            auto const t1 = h + (std::rotr(e, 6) ^ std::rotr(e, 11) ^ std::rotr(e, 25))
                          + ((e & f) ^ (~e & g)) + k[t] + w[t];
            auto const t2 = (std::rotr(a, 2) ^ std::rotr(a, 13) ^ std::rotr(a, 22))
                          + ((a & b) ^ (a & c) ^ (b & c));
            h             = g;
            g             = f;
            f             = e;
            e             = d + t1;
            d             = c;
            c             = b;
            b             = a;
            a             = t1 + t2;
        }
        std::array const add{a, b, c, d, e, f, g, h};
        for(std::size_t i = 0; i < sum.size(); ++i) { sum[i] += add[i]; }
    }
};
