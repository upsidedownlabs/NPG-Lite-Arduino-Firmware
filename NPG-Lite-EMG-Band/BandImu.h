#pragma once
#include <atomic>
#include <stddef.h>
#include <stdint.h>

// setup()/loop() own the bus. BLE INFO only reads the published state.
template<class Bus>
class BandImu {
  enum class State { Undetected, Fault, Idle, Recording };
  std::atomic<State> state{State::Undetected};
  Bus &bus;
  static constexpr uint8_t address = 0x19, whoAmI = 0x0f, tempCfg = 0x1f;
  static constexpr uint8_t ctrl1 = 0x20, ctrl4 = 0x23, ctrl5 = 0x24;
  static constexpr uint8_t outXL = 0x28, fifoCtrl = 0x2e, fifoSrc = 0x2f;
  static constexpr uint8_t rate100XYZ = 0x57;  // 100 Hz, LPen clear, XYZ enabled
  static constexpr uint8_t bduHighRes2g = 0x88;  // BDU, little endian, +/-2 g, HR
  static constexpr uint8_t fifoEnabled = 0x40, bypass = 5, stream = 0x80 | bypass;

  bool read(uint8_t reg, uint8_t *bytes, size_t n) {
    bus.beginTransmission(address);
    const bool queued = bus.write(reg) == 1;
    if (bus.endTransmission() != 0 || !queued) return false;
    if (bus.requestFrom(address, n) != n || bus.available() != int(n)) return false;
    for (size_t i = 0; i < n; ++i) {
      const int byte = bus.read();
      if (byte < 0) return false;
      bytes[i] = uint8_t(byte);
    }
    return true;
  }

  bool matches(uint8_t reg, uint8_t value) {
    uint8_t actual;
    return read(reg, &actual, 1) && actual == value;
  }

  bool write(uint8_t reg, uint8_t value) {
    bus.beginTransmission(address);
    const bool queued = bus.write(reg) == 1 && bus.write(value) == 1;
    return bus.endTransmission() == 0 && queued;
  }

  bool setFifo(uint8_t mode) {
    return write(fifoCtrl, mode) && matches(fifoCtrl, mode);
  }

  bool verifyMode(bool active, bool probeStream) {
    if (!matches(whoAmI, 0x33) || !matches(tempCfg, 0) || !matches(ctrl1, rate100XYZ) ||
        !matches(ctrl4, bduHighRes2g) || !matches(ctrl5, fifoEnabled) || !setFifo(bypass))
      return false;
    if ((active || probeStream) && !setFifo(stream)) return false;
    if (!active && probeStream && !setFifo(bypass)) return false;
    state.store(active ? State::Recording : State::Idle);
    return true;
  }

public:
  explicit BandImu(Bus &wire) : bus(wire) {}

  bool ready() const {
    const State s = state.load();
    return s == State::Idle || s == State::Recording;
  }

  bool detected() const { return state.load() != State::Undetected; }

  bool begin() {
    state.store(State::Undetected);
    return matches(whoAmI, 0x33) && write(tempCfg, 0) && write(ctrl1, rate100XYZ) &&
           write(ctrl4, bduHighRes2g) && write(ctrl5, fifoEnabled) && verifyMode(false, true);
  }

  bool configure(bool active) {
    // Do not introduce a stream after advertising a signal-only profile.
    // Re-probe a fault only at the next idle transition, before a new INFO.
    const State previous = state.load();
    if (previous == State::Undetected || (active && previous == State::Fault)) return false;
    if (verifyMode(active, previous == State::Fault)) return true;
    state.store(State::Fault);
    return false;
  }

  template<class Clock, class Rows, class Loss>
  void drain(uint32_t now, uint32_t period, Clock &clock, Rows &rows, Loss &loss) {
    if (state.load() != State::Recording) return;
    uint8_t status;
    constexpr uint8_t empty = 0x20, overrun = 0x40, samples = 0x1f;
    if (!read(fifoSrc, &status, 1) ||
        ((status & empty) && (status & (samples | overrun)))) {
      loss.increment();
      configure(true);
      return;
    }
    if (status & empty) return;
    const bool full = (status & overrun) != 0;
    if (full) loss.increment();  // OVRN_FIFO marks a possible loss, not a sample count.
    const unsigned count = full ? 32 : status & samples;
    if (!count) return;
    const uint32_t first = clock.first(now, count, period);
    for (unsigned i = 0; i < count; ++i) {
      uint8_t bytes[6];
      if (!read(outXL | 0x80, bytes, sizeof(bytes))) {
        loss.increment();
        configure(true);  // Flush a potentially partly consumed FIFO entry.
        return;
      }
      uint16_t xyz[3];
      for (unsigned axis = 0; axis < 3; ++axis)
        xyz[axis] = uint16_t(bytes[2*axis]) | (uint16_t(bytes[2*axis+1]) << 8);
      rows.push(xyz, 3, first + i * period);
    }
  }
};
