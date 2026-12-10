#include "RDMPort.h"

uint32_t testMicros = 0;
int testAtomicDepth = 0;
std::function<void()> testBeforeAtomic;
std::function<void()> testAfterAtomic;
namespace qindesign {
namespace teensydmx {
void Receiver::byte(rdm::TeensyPort &port, uint8_t byte, uint32_t time) {
  testMicros = time;
  port.receiveByte(byte, time);
}
void Receiver::brk(rdm::TeensyPort &port, uint32_t time) {
  testMicros = time;
  port.receiveBreak(time);
}
void Receiver::error(rdm::TeensyPort &port) { port.receiveError(); }
void Receiver::complete(rdm::TeensyPort &port) { port.transmitComplete(); }
ReceiveHandler &Receiver::handler(rdm::TeensyPort &port) {
  return *port.receiver_.receiveHandler_;
}
util::IntervalTimerEx &Receiver::timer(rdm::TeensyPort &port) {
  return port.timer_;
}
}  // namespace teensydmx
}  // namespace qindesign
