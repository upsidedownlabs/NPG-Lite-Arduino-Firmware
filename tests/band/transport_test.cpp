#include <initializer_list>
#include "NPG-Lite-EMG-Band/StreamRows.h"
#include <cassert>
#include <cstdio>

int main() {
  StreamRows<40, 13> q;
  uint16_t v[] = {0x123, 0x456, 0x789, 4, 5, 6};
  // A 3CH read can contain 35 rows (560 bytes); don't abandon its tail.
  for (int i = 0; i < 35; ++i) q.push(v, 3);
  for (int i = 0; i < 35; ++i) q.push(v, 3);
  assert(q.size() == 40 && q.dropped == 30);
  unsigned expected = 0;
  auto accept = [&](uint8_t *data, unsigned len) {
    assert(len == 14);
    for (unsigned i = 0; i < len; i += 7) {
      assert(data[i] == uint8_t(expected++));
      assert(data[i+1] == 1 && data[i+2] == 0x23 && data[i+6] == 0x89);
    }
    return true;
  };
  assert(q.send(23, 20, [](uint8_t *p, unsigned n){ assert(!p[0] && n == 14); return false; }) == Tx::Rejected);
  assert(q.size() == 40);
  while (q.send(23, 20, accept) == Tx::Accepted) {}
  assert(expected == 40 && !q.size());
  expected = 70;
  for (int i = 0; i < 300; ++i) {
    q.push(v, 3);
    assert(q.send(23, 20, accept) == (i % 2 ? Tx::Accepted : Tx::Waiting));
  }
  for (unsigned mtu = 23; mtu <= 517; ++mtu) {
    for (unsigned ch : {3u, 6u}) {
      q.reset();
      for (int i = 0; i < 20; ++i) q.push(v, ch);
      unsigned width = 1 + ch * 2;
      auto validate = [&](uint8_t *p, unsigned n) {
        assert(!p[0] && n && n % width == 0 && n <= mtu - 3);
        assert(n == 20 * width || n + width > mtu - 3);
        return true;
      };
      assert(q.send(mtu, 20, validate) == Tx::Accepted);
    }
  }
  StreamRows<10, 7> motion;
  for (int i = 0; i < 100000; ++i) motion.push(v, 3);
  assert(motion.dropped == UINT16_MAX);
  motion.reset();
  assert(!motion.size() && motion.dropped == UINT16_MAX);
  for (int i = 0; i < 5; ++i) motion.push(v, 3);
  assert(motion.send(247, 5, [](uint8_t *p, unsigned n){ return !p[0] && n == 35; }) == Tx::Accepted);
  StreamEpoch stream, cccd;
  assert(!stream && !cccd);
  stream.set(true);
  cccd.set(true);
  unsigned session = stream.snapshot(), subscription = cccd.snapshot();
  stream.set(false);
  stream.set(true);
  assert(stream && session != stream.snapshot());
  cccd.set(false);
  cccd.set(true);
  assert(subscription != cccd.snapshot());
  session = stream.snapshot();
  stream.set(true);
  assert(session != stream.snapshot());
  puts("transport checks passed");
}
