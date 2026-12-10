// Preincluded only for host tests. Supply the small UART/timer interface used
// by RDMPort.cpp without compiling the Teensy core on a Windows host.
#ifndef TEENSYDMX_TEST_PORT_STUBS_H_
#define TEENSYDMX_TEST_PORT_STUBS_H_
#define TEENSYDMX_TEENSYDMX_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>
#include "Arduino.h"

class HardwareSerial {};

namespace qindesign {
namespace teensydmx {
namespace rdm { class TeensyPort; }
namespace util {
class IntervalTimerEx {
 public:
  bool available = true;
  bool started = false;
  uint32_t period = 0;
  std::function<void()> callback;
  bool begin(const std::function<void()> &f, uint32_t delay) {
    if (!available) { return false; }
    callback = f;
    started = true;
    period = delay;
    return true;
  }
  bool restart(uint32_t delay) { period = delay; return available && started; }
  void setPriority(uint8_t) {}
  void end() { started = false; }
  void fire() { testMicros += period; callback(); }
};
}  // namespace util

constexpr size_t kMaxDMXPacketSize = 513;
class ReceiveHandler {
 public:
  bool invert = false;
  bool receiving = true;
  bool transmitterEnabled = true;
  bool txInterrupts = false;
  int writes = 0;
  int aborts = 0;
  std::vector<uint8_t> data;
  int priority() const { return 128; }
  void setTXInvert(bool value) { invert = value; }
  void setRXEnabled(bool value) { receiving = value; }
  void startTX(const uint8_t *bytes, size_t size) {
    txInterrupts = true;
    data.assign(bytes, bytes + size);
    ++writes;
  }
  void abortTX() {
    txInterrupts = false;
    transmitterEnabled = false;
    data.clear();
    ++aborts;
  }
};

class Receiver {
 public:
  explicit Receiver(HardwareSerial &) {}
  int serialNumber() const { return 1; }
  void setSetTXNotRXFunc(void (*direction)(bool)) { direction_ = direction; }
  void begin() {
    handler_.transmitterEnabled = true;
    setTXNotRX(false);
  }
  void end() {}
  void setTXNotRX(bool value) { direction_(value); }
  rdm::TeensyPort *rdmPort_ = nullptr;
  ReceiveHandler handler_;
  ReceiveHandler *receiveHandler_ = &handler_;
  static void byte(rdm::TeensyPort &, uint8_t, uint32_t);
  static void brk(rdm::TeensyPort &, uint32_t);
  static void error(rdm::TeensyPort &);
  static void complete(rdm::TeensyPort &);
  static ReceiveHandler &handler(rdm::TeensyPort &);
  static util::IntervalTimerEx &timer(rdm::TeensyPort &);
 private:
  void (*direction_)(bool) = nullptr;
};
}  // namespace teensydmx
}  // namespace qindesign
#endif
