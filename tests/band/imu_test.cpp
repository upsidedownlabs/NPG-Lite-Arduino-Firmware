#include "BandImu.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <vector>

struct FakeWire {
  uint8_t regs[128]{};
  uint8_t pointer = 0;
  std::vector<uint8_t> tx, rx;
  std::vector<std::array<uint16_t, 3>> samples;
  unsigned bursts = 0, failBurst = 1;
  int badRegister = -1, badBits = 0;
  int nack = -1, shortRequest = -1, missingByte = -1, failedRead = -1;
  int rejectWrite = -1, writeCount = 0;
  int stuckMode = -1;
  bool transmitting = false;

  FakeWire() { regs[0x0f] = 0x33; }
  void beginTransmission(uint8_t address) {
    assert(address == 0x19 && !transmitting);
    transmitting = true;
    tx.clear();
  }
  size_t write(uint8_t byte) {
    if (++writeCount == rejectWrite) return 0;
    tx.push_back(byte);
    return 1;
  }
  uint8_t endTransmission() {
    assert(transmitting);
    transmitting = false;
    if (tx.empty()) return 4;
    pointer = tx[0];
    if (pointer == nack && (pointer != 0xa8 || bursts + 1 == failBurst)) return 2;
    if (tx.size() == 2 && !(pointer == 0x2e && tx[1] == stuckMode))
      regs[pointer] = tx[1];
    return 0;
  }
  size_t requestFrom(uint8_t address, size_t n) {
    assert(address == 0x19 && !transmitting);
    rx.clear();
    if (pointer == 0xa8) {
      assert(n == 6 && bursts < samples.size());
      for (auto v : samples[bursts++]) {
        rx.push_back(uint8_t(v));
        rx.push_back(uint8_t(v >> 8));
      }
    } else {
      assert(n == 1 && pointer < 128);
      rx.push_back(regs[pointer] ^ (pointer == badRegister ? badBits : 0));
    }
    if (pointer != 0xa8 || bursts == failBurst) {
      if (pointer == shortRequest) return n - 1;
      if (pointer == missingByte) rx.pop_back();
    }
    return n;
  }
  int available() const { return int(rx.size()); }
  int read() {
    if (rx.empty()) return -1;
    int v = rx.front();
    rx.erase(rx.begin());
    if (pointer == failedRead && rx.empty() && (pointer != 0xa8 || bursts == failBurst))
      return -1;
    return v;
  }
};

struct Sink {
  unsigned losses = 0;
  std::vector<std::array<uint16_t, 3>> rows;
  std::vector<uint32_t> times;
  void increment() { ++losses; }
  void push(const uint16_t *xyz, unsigned n, uint32_t time) {
    assert(n == 3);
    rows.push_back({xyz[0], xyz[1], xyz[2]});
    times.push_back(time);
  }
};
struct Clock {
  uint32_t first(uint32_t now, unsigned n, unsigned period) {
    assert(n > 0 && n <= 32 && period == 10000);
    return now - (n - 1) * period;
  }
};

static void configuration() {
  FakeWire bus;
  BandImu<FakeWire> imu(bus);
  assert(!imu.ready() && imu.begin() && imu.ready());
  assert(bus.regs[0x20] == 0x57 && bus.regs[0x23] == 0x88);
  assert(bus.regs[0x24] == 0x40 && bus.regs[0x2e] == 5);
  assert(imu.configure(true) && bus.regs[0x2e] == 0x85);
  assert(imu.configure(false) && bus.regs[0x2e] == 5);

  for (auto reg : {0x0f, 0x20, 0x23, 0x24, 0x2e}) {
    for (int bit : {1, 8, 16, 64, 128}) {
      FakeWire b;
      BandImu<FakeWire> sensor(b);
      b.badRegister = reg;
      b.badBits = bit;
      assert(!sensor.begin() && !sensor.ready());
      b.badRegister = -1;
      assert(sensor.begin());
      b.badRegister = reg;
      assert(!sensor.configure(true) && !sensor.ready());
      b.badRegister = -1;
      assert(!sensor.configure(true));
      assert(sensor.configure(false) && sensor.configure(true) && sensor.ready());
    }
  }
  for (auto mode : {5, 0x85}) {
    FakeWire b;
    BandImu<FakeWire> sensor(b);
    b.stuckMode = mode;
    assert(!sensor.begin() && !sensor.ready());
    b.stuckMode = -1;
    assert(sensor.begin() && sensor.configure(true));
    b.stuckMode = mode;
    assert(!sensor.configure(true) && !sensor.ready());
  }
  for (int byte : {1, 2, 3}) {
    FakeWire b;
    b.rejectWrite = byte;
    BandImu<FakeWire> sensor(b);
    assert(!sensor.begin() && !sensor.ready() && !b.transmitting);
  }
}

static void acquisition() {
  Clock clock;
  for (int reg : {0x2f, 0xa8}) {
    for (auto fault : {&FakeWire::nack, &FakeWire::shortRequest, &FakeWire::missingByte,
                       &FakeWire::failedRead}) {
      FakeWire bus;
      BandImu<FakeWire> imu(bus);
      assert(imu.begin() && imu.configure(true));
      Sink sink;
      bus.samples = {{{0x8120, 0x1230, 0xfff0}}, {{1, 2, 3}}, {{4, 5, 6}}};
      bus.regs[0x2f] = 3;
      bus.*fault = reg;
      bus.failBurst = 2;
      imu.drain(100000, 10000, clock, sink, sink);
      assert(sink.losses == 1);
      if (reg == 0x2f) {
        assert(sink.rows.empty() && bus.bursts == 0);
      } else {
        assert(sink.rows.size() == 1 && sink.rows[0] == bus.samples[0]);
        assert(sink.times[0] == 80000);
      }
    }
  }
  FakeWire bus;
  Sink sink;
  BandImu<FakeWire> imu(bus);
  assert(imu.begin());
  bus.samples.resize(32, {0x8000, 0xfff0, 0x7ff0});
  bus.regs[0x2f] = 0xdf;  // watermark, overrun, 31 plus the full slot
  imu.drain(320000, 10000, clock, sink, sink);
  assert(sink.rows.empty() && !sink.losses);
  assert(imu.configure(true));
  bus.regs[0x2f] = 0xff;  // EMPTY and overrun with a nonzero count
  imu.drain(320000, 10000, clock, sink, sink);
  assert(sink.rows.empty() && sink.losses == 1 && bus.bursts == 0);
  bus.regs[0x2f] = 0x20;
  imu.drain(320000, 10000, clock, sink, sink);
  assert(sink.rows.empty() && sink.losses == 1);
  bus.regs[0x2f] = 0xdf;
  imu.drain(320000, 10000, clock, sink, sink);
  assert(sink.rows == bus.samples && sink.losses == 2 && bus.bursts == 32);
  assert(sink.times.front() == 10000 && sink.times.back() == 320000);
}

int main() {
  FakeWire b;
  BandImu<FakeWire> imu(b);
  assert(imu.begin() && imu.configure(true));
  b.nack = 0x2e;
  assert(!imu.configure(false) && !imu.ready());
  b.nack = -1;
  assert(!imu.configure(true));  // No XYZ after idle INFO advertised zero.
  assert(imu.configure(false) && imu.ready() && imu.configure(true));
  configuration();
  acquisition();
  puts("PASS");
}
