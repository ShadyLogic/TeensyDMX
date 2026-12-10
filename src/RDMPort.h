// Bidirectional, interrupt-driven Teensy UART transport for RDM and DMX.
#ifndef TEENSYDMX_RDMPORT_H_
#define TEENSYDMX_RDMPORT_H_

#include "RDM.h"
#include "TeensyDMX.h"

namespace qindesign {
namespace teensydmx {
namespace rdm {

class TeensyPort final : public Transport {
 public:
  explicit TeensyPort(HardwareSerial &uart) : receiver_(uart) {}
  ~TeensyPort() override { end(); }
  TeensyPort(const TeensyPort &) = delete;
  TeensyPort &operator=(const TeensyPort &) = delete;

  // The callback controls DE and /RE. true selects transmit, false receive.
  // It runs from interrupts as well as begin()/end() and must be fast.
  // This port exclusively owns the UART; do not use Sender/Receiver on it.
  bool begin(void (*setTXNotRX)(bool));
  void end();
  bool send(const uint8_t *data, size_t size, bool withBreak) override;
  bool transmitting() const override;
  bool healthy() const override { return began_ && !fault_; }
  uint32_t now() const override;
  uint32_t lastTransmitEnd() const override { return transmitEnd_; }
  bool receiveStarted() const override { return inFrame_ || rxSize_ > 0 || ready_; }
  uint32_t receiveStart() const override { return receiveStart_; }
  uint32_t lastReceiveEnd() const override { return lastByteTime_; }
  void listenForDiscovery(bool enabled) override;
  void clear() override;
  size_t receive(uint8_t *out, size_t capacity, bool *error) override;
  // Reads the latest complete DMX frame (or part of it). Returns copied bytes,
  // or zero when no frame is available. Channel zero is the start code.
  size_t readDMX(uint8_t *out, size_t capacity, size_t startChannel = 0);

  // A responder installs a bounded packet processor, called from the UART
  // interrupt. It fills the supplied buffer and returns its size, or zero.
  // No application notifications or slow operations belong in this callback.
  using RequestHandler = size_t (*)(const uint8_t *, size_t, uint8_t *,
                                   size_t, bool *, void *);
  void setRequestHandler(RequestHandler handler, void *context);

 private:
  friend class ::qindesign::teensydmx::Receiver;
  enum class State { kIdle, kResponseDelay, kDriverSettle, kBreak, kMAB, kData };
  void timerExpired();
  void arm(uint32_t delay);
  void fail();
  void startTransmit();
  void transmitComplete();
  void receiveByte(uint8_t value, uint32_t endTime);
  void receiveBreak(uint32_t time);
  void receiveIdle(uint32_t time);
  void receiveError();
  void packetComplete(uint32_t time);
  void completeDMX();

  Receiver receiver_;
#ifndef TEENSYDMX_USE_PERIODICTIMER
  util::IntervalTimerEx timer_;
#else
  util::PeriodicTimer timer_;
#endif
  volatile bool began_ = false;
  volatile bool fault_ = false;
  volatile State state_ = State::kIdle;
  volatile uint32_t transmitEnd_ = 0;
  uint8_t tx_[kMaxDMXPacketSize]{};
  size_t txSize_ = 0;
  bool txBreak_ = true;
  uint8_t rx_[kMaxPacketSize]{};
  volatile size_t rxSize_ = 0;
  volatile bool ready_ = false;
  volatile bool error_ = false;
  volatile bool discovery_ = false;
  volatile bool inFrame_ = false;
  volatile uint32_t lastByteTime_ = 0;
  volatile uint32_t receiveStart_ = 0;
  uint8_t dmx_[kDMXBufferSize]{};
  volatile size_t dmxSize_ = 0;
  volatile bool dmxReady_ = false;
  bool receivingDMX_ = false;
  bool discardDMX_ = false;
  RequestHandler requestHandler_ = nullptr;
  void *requestContext_ = nullptr;
};

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
#endif  // TEENSYDMX_RDMPORT_H_
