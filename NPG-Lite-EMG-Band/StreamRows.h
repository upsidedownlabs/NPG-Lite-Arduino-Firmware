#pragma once
#include <atomic>
#include <stdint.h>
#include <string.h>

// Each counter has one writer. The BLE read callback only snapshots it.
struct LossCount {
  std::atomic<uint32_t> n{0};
  operator uint16_t() const { return n.load(std::memory_order_relaxed); }
  void increment() {
    const uint32_t old = n.load(std::memory_order_relaxed);
    if (old < UINT16_MAX) n.store(old + 1, std::memory_order_relaxed);
  }
};

namespace cdp {
inline unsigned startTag(const char *cmd, unsigned n, bool subscribed, unsigned mtu, unsigned channels) {
  if (!subscribed || n < 8 || n > 10 || mtu < 23 || mtu < 14 + 2 * channels ||
      memcmp(cmd, "START2 ", 7) || cmd[7] == '0') return 0;
  unsigned value = 0;
  for (unsigned i = 7; i < n; ++i) {
    if (cmd[i] < '0' || cmd[i] > '9') return 0;
    value = 10 * value + unsigned(cmd[i] - '0');
  }
  return value <= 255 ? value : 0;
}
inline void put(uint8_t *out, uint32_t value, unsigned bytes = 4) {
  for (unsigned i=0; i<bytes; i++) out[i] = value >> (8*i);
}
}

// FIFO poll latency is not a second sample clock. Keep estimated batches
// ordered across 32-bit micros rollover without replacing a real long gap.
class FifoClock {
  uint32_t last = 0;
  bool primed = false;
public:
  void reset() { primed = false; }
  uint32_t first(uint32_t now, unsigned count, unsigned period) {
    if (!count) return now;
    uint32_t first = now - (count-1)*period;
    if (primed && int32_t(first-last) < int32_t(period/2)) first = last + period/2;
    last = first + (count-1)*period;
    primed = true;
    return first;
  }
};

enum class Tx { Waiting, Accepted, Rejected };

constexpr unsigned signalCapacity = 2000;
constexpr unsigned motionCapacity = 400;
// Single owner (loop). Preserve the oldest queued data on overflow, advancing
// the wire counter even for discarded rows so receivers can observe gaps.
template<unsigned Capacity, unsigned MaxWidth>
class StreamRows {
  uint8_t rows[Capacity][MaxWidth];
  unsigned head = 0, used = 0, width = 0;
  uint32_t seq = 0, sequence[Capacity], timeUs[Capacity];
  uint32_t stamp = 0, tokens = 0;
  bool paced = false;
public:
  LossCount dropped, lifetimeDropped;
  uint32_t next() const { return seq; }
  void reset() { head = used = width = seq = 0; paced = false; }
  unsigned size() const { return used; }
  void push(const uint16_t *values, unsigned channels, uint32_t time = 0) {
    const uint32_t counter = seq++;
    if (used == Capacity || channels > (MaxWidth - 1) / 2 ||
        (used && width != 1 + 2 * channels)) {
      dropped.increment();
      lifetimeDropped.increment();
      return;
    }
    width = 1 + 2 * channels;
    const unsigned slot = (head + used++) % Capacity;
    sequence[slot] = counter;
    timeUs[slot] = time;
    auto out = rows[slot];
    *out++ = counter;
    for (unsigned i = 0; i < channels; ++i) {
      *out++ = values[i] >> 8;
      *out++ = values[i] & 255;
    }
  }

  // Wait for a full MTU-limited batch rather than sending tiny remainders.
  template<class Submit>
  Tx send(unsigned mtu, unsigned target, Submit submit, uint32_t now = 0, unsigned hz = 0, uint8_t tag = 0, uint8_t kind = 0) {
    if (!used || mtu < 23) return Tx::Waiting;
    unsigned stride = tag ? width - 1 : width;
    if (!stride) return Tx::Waiting;
    unsigned count = (mtu - (tag ? 14 : 3)) / stride;
    if (count > target) count = target;
    if (!count || count > used || count > 20) return Tx::Waiting;
    // Never imply continuity across a dropped scan, even at 8-bit wrap.
    if (tag) for (unsigned i=1; i<count; ++i) {
      const unsigned slot = (head+i)%Capacity;
      if (sequence[slot] != sequence[head]+i ||
          (kind==2 && hz && timeUs[slot] != timeUs[head]+i*(1000000u/hz))) {
        count=i; break;
      }
    }
    // Milli-rows: allow one batch plus twice the live rate, not an
    // unbounded burst after a stall. Unsigned subtraction handles wrap.
    if (hz) {
      const uint32_t dt = now - stamp;
      const uint32_t cap = target * 1000;
      stamp = now;
      if (!paced || dt >= 1000) tokens = cap;
      else {
        tokens += dt * 2 * hz;
        if (tokens > cap) tokens = cap;
      }
      paced = true;
      if (tokens < count * 1000) return Tx::Waiting;
    }
    uint8_t packet[11 + 20 * MaxWidth];
    if (tag) {
      packet[0]=kind; packet[1]=tag;
      cdp::put(packet+2,sequence[head]); cdp::put(packet+6,timeUs[head]);
      packet[10]=2; // estimated batch time, not a hardware conversion timestamp
    }
    for (unsigned i = 0; i < count; ++i)
      memcpy(packet + (tag ? 11 : 0) + i * stride, rows[(head + i) % Capacity] + (tag ? 1 : 0), stride);
    if (!submit(packet, (tag ? 11 : 0) + count * stride)) return Tx::Rejected;
    if (hz) tokens -= count * 1000;
    head = (head + count) % Capacity;
    used -= count;
    return Tx::Accepted;
  }
};

// One atomic word publishes both the requested state and its generation.
// A STOP/START pair between loop iterations must not look like no change.
class StreamEpoch {
  std::atomic<uint32_t> state{0};
public:
  uint32_t snapshot() const { return state.load(); }
  operator bool() const { return snapshot() & 1; }
  static uint8_t tag(uint32_t epoch) { return (epoch >> 1) & 255; }
  void set(bool enabled, uint8_t session = 0) {
    uint32_t old = snapshot();
    while (!state.compare_exchange_weak(old, ((old + 512u) & ~511u) | (uint32_t(session) << 1) | enabled)) {}
  }
};
