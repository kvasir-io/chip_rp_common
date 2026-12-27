#pragma once
// SHA-256 digests from another implementation (Python's hashlib) for every length class around the 64-byte block: a
// message that ends in its first bytes, before, at and behind the 56 bytes that leave room for the length, at and
// behind a block's end, the same one and two blocks on, and around 4 KiB. The message: message(length), byte i is
// (7 i + i / 256 + 1) mod 256:
//   hashlib.sha256(bytes(((i * 7) + (i >> 8) + 1) & 0xff for i in range(length))).hexdigest()
#include <array>
#include <cstddef>
#include <string_view>

struct Sha256Vector {
    std::size_t      length;
    std::string_view digest;
};

inline constexpr std::array sha256Vectors{
  Sha256Vector{   .length = 0,
               .digest = "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"},
  Sha256Vector{   .length = 1,
               .digest = "4bf5122f344554c53bde2ebb8cd2b7e3d1600ad631c385a5d7cce23c7785459a"},
  Sha256Vector{   .length = 3,
               .digest = "ce562c676ea7aba9812f54db146b0096011bf3e423edfb0a6f8fb2b02674a801"},
  Sha256Vector{   .length = 4,
               .digest = "f4c9670a5c59e00b89d9dd11db514903a33cd1dcc6598a0cfb34a56f708c9b8f"},
  Sha256Vector{  .length = 55,
               .digest = "16fa57a0a3423a715d594516339f36189d6b5f93754a9714fef202616a9fabfe"},
  Sha256Vector{  .length = 56,
               .digest = "c37b44e5f1b18554b36966f4f8e08bfbf3164c4b6c10374d12d89850892073c5"},
  Sha256Vector{  .length = 57,
               .digest = "12b234922502022f755ab8550a3d4e202ad39c81d961a4f59ec39d5fd83d15a7"},
  Sha256Vector{  .length = 59,
               .digest = "8941b945f678cbd746cfac4f5fd4e13a5819c723ddb3f59651ef7ac9f785305c"},
  Sha256Vector{  .length = 60,
               .digest = "8215da63b76b62806a5cb6bd76c55f95e334e36f48a507a5603bcacf08047199"},
  Sha256Vector{  .length = 61,
               .digest = "371e309b8b6b9f0d18bb605cdd2824ee4ebada4e09338495ce6db7acfd771db0"},
  Sha256Vector{  .length = 63,
               .digest = "bbba992d2c85af960fb2987a1fd05e0aa82a3db3c740dd8982a9e273b75e36a3"},
  Sha256Vector{  .length = 64,
               .digest = "66bd4633ed6f71c4ecfa4763bf7ba1c8ec7612de9aa6c0578a7b675207c71e0b"},
  Sha256Vector{  .length = 65,
               .digest = "9f7dc47107b750a1f3d35db5d9547f24ef40da5b731b9540d4f43710a154f6c9"},
  Sha256Vector{ .length = 111,
               .digest = "1796402e8fc028fc1d3a61e3e4cac839872632c2d7b381cbd802d0768f5cfd13"},
  Sha256Vector{ .length = 112,
               .digest = "e19b57d2618b2898cb915bf2be9bf558f761faa651cd6c5f892610750714dea4"},
  Sha256Vector{ .length = 100,
               .digest = "4303a0db0805657f94896cbe70712284dd3d74b1324a92b677b792b63b5d7538"},
  Sha256Vector{ .length = 119,
               .digest = "a3ed307b730fa77c07531300c6e4a282330011d4d4caf6bb7b63ae05950f4b66"},
  Sha256Vector{ .length = 120,
               .digest = "8e3b15d9fea7472655aa069620b7f8c2e55ee1499f763200a7515fe826e99d20"},
  Sha256Vector{ .length = 121,
               .digest = "a8320d9736c8a5a7445c87c4d18c0da2fa8fb3b323ed8318c724a5b3e230f87b"},
  Sha256Vector{ .length = 127,
               .digest = "44480fb9672845177f5368a08b69ea263275f2a5ec42e06a933370fe0d2968a4"},
  Sha256Vector{ .length = 128,
               .digest = "e462c130fef8c97e34f7dc3ff3ad2f8b3533ab849af21c10531552a2852387a4"},
  Sha256Vector{ .length = 129,
               .digest = "aa7ea4e8bf89146aeb67ff195fd8182a0e504c9d580aa7af8d2c862e14b98405"},
  Sha256Vector{ .length = 183,
               .digest = "46bf63331296b1340c9b516a910fd8829d3e27963d03db81be8e170a997a5902"},
  Sha256Vector{ .length = 184,
               .digest = "6351d3ed7f7fef0aa73191f1e6e5a524a4140949ae4fe8cbcf8e6663dc9e58d4"},
  Sha256Vector{ .length = 191,
               .digest = "e178e4fce2c0d598509e5ed3e690528cc2ede24d9a2b8455f816a946675753d9"},
  Sha256Vector{ .length = 192,
               .digest = "411640aea1d04e916054d601386a094a0a4a9007cf2e23f5a25d216b8cead28b"},
  Sha256Vector{ .length = 193,
               .digest = "bdd64b5c968375920a076956d032aaa414117477ab06f8dcba93a2afdd4ddb48"},
  Sha256Vector{.length = 4095,
               .digest = "9e928992c22db28e9cb05861475705284a032e896f20d2c124d747f2ab505af7"},
  Sha256Vector{.length = 4096,
               .digest = "cf2bdad6e4a6643c80971e26c47fbf1c6b617accd643f95e080dfe44a0cc5278"},
  Sha256Vector{.length = 4097,
               .digest = "1b15df700e293b897b6db167729c200874b22302cd2971118c976d304486e58b"},
};

/// Byte `i` of every vector's message.
[[nodiscard]] constexpr std::byte sha256MessageByte(std::size_t i) {
    return static_cast<std::byte>(((i * 7U) + (i / 256U) + 1U) % 256U);
}

/// 64 hex digits as the digest's bytes.
[[nodiscard]] constexpr std::array<std::byte,
                                   32>
digestOf(std::string_view hex) {
    auto const digit
      = [](char c) { return static_cast<unsigned>(c <= '9' ? c - '0' : c - 'a' + 10); };
    std::array<std::byte, 32> out{};
    for(std::size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<std::byte>((digit(hex[2U * i]) * 16U) + digit(hex[(2U * i) + 1U]));
    }
    return out;
}
