#pragma once
#include <stdint.h>

namespace chords {
constexpr char infoUuid[] = "ccda99dc-7cc6-458e-ab71-55c54d749303";
constexpr uint16_t signalHz = 500;
constexpr uint16_t motionHz = 100;
constexpr uint8_t adcBits = 12;
static_assert(signalHz > 0 && signalHz <= 2000, "Invalid Chords rate");

// INFO metadata is little-endian. Sample streams remain big-endian.
inline void encode(uint8_t (&b)[20], uint8_t channels, uint16_t xyz, bool running) {
  // Arduino.h defines word(...) as a macro, even inside this namespace.
  auto putU16LE = [&](int i, uint16_t v) { b[i] = v & 255; b[i + 1] = v >> 8; };
  b[0] = 'C'; b[1] = 'H'; b[2] = 1;
  b[3] = (xyz ? 1 : 0) | (running ? 16 : 0);
  putU16LE(4, 2);  // Band pilot profile
  putU16LE(6, 1);  // Fixed configuration revision
  putU16LE(8, signalHz);
  putU16LE(10, xyz);
  b[12] = adcBits;
  b[13] = 2;  // Unsigned, big-endian signal samples
  const uint16_t mask = (1u << channels) - 1;
  putU16LE(14, mask);
  putU16LE(16, mask);
  uint16_t crc = 0xffff;
  for (int i = 0; i < 18; ++i) {
    crc ^= uint16_t(b[i]) << 8;
    for (int j = 0; j < 8; ++j)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  putU16LE(18, crc);
}
}  // namespace chords
