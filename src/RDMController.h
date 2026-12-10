// Asynchronous RDM transactions and DMX/RDM scheduling.
#ifndef TEENSYDMX_RDMCONTROLLER_H_
#define TEENSYDMX_RDMCONTROLLER_H_

#include "RDM.h"

#ifndef TEENSYDMX_RDM_QUEUE_SIZE
#define TEENSYDMX_RDM_QUEUE_SIZE 4
#endif
#ifndef TEENSYDMX_RDM_RESPONSE_SIZE
#define TEENSYDMX_RDM_RESPONSE_SIZE 1024
#endif

namespace qindesign {
namespace teensydmx {
namespace rdm {

class Controller final {
 public:
  static constexpr size_t kQueueSize = TEENSYDMX_RDM_QUEUE_SIZE;
  static constexpr size_t kMaxResponseData = TEENSYDMX_RDM_RESPONSE_SIZE;
  static_assert(kQueueSize > 0, "The RDM queue must have at least one entry");
  static_assert(kMaxResponseData > 0, "The RDM result buffer cannot be empty");
  enum class Status {
    kSuccess,
    kBroadcast,
    kTimeout,
    kInvalidResponse,
    kNack,
    kCancelled,
    kBufferFull,
    kTransportError,
    kCollision,
    // A recovered queue snapshot is available, but may predate the lost read.
    // Inspect response.portOrResponseType for ACK/NACK and verify device state
    // before treating this as confirmation of an operation.
    kUncertainResponse,
  };
  struct Result {
    Status status = Status::kSuccess;
    Message response;
    UID discoveredUID;
    uint16_t nackReason = 0;
    size_t dataLength = 0;
    uint8_t data[kMaxResponseData]{};
    // One or more accepted replies came from automatic GET_LAST_MESSAGE
    // recovery. The protocol cannot prove that the advancing read arrived.
    bool queuedReplay = false;
  };
  using Callback = void (*)(const Result &, void *);
  using QueuedMessageCallback = void (*)(const Message &, bool, void *);

  Controller(Transport &transport, UID uid) : transport_(transport), uid_(uid) {}
  Controller(const Controller &) = delete;
  Controller &operator=(const Controller &) = delete;

  // Call frequently from loop(). Completion callbacks run only from poll()
  // or cancel(), never from interrupts. The Result is valid during callback.
  void poll();
  // Queue reads recover with GET_LAST_MESSAGE and may return an uncertain
  // snapshot. Explicit QUEUED_MESSAGE overflow is unsupported; use the
  // original PID's GET request when retrieving multi-packet data.
  // Explicit queue reads require subdevice 0 and exactly one status byte:
  // kGetLastMessage, kAdvisory, kWarning or kError. Invalid reads return false
  // without enqueueing a request or invoking its completion callback.
  // ACK_TIMER preserves advancing selectors. GET_LAST_MESSAGE + ACK_TIMER
  // cannot safely advance the queue and returns kInvalidResponse instead.
  bool get(UID destination, uint16_t parameter, uint16_t subDevice,
           Callback callback, void *context = nullptr,
           const uint8_t *data = nullptr, size_t size = 0);
  // SET is never retried automatically: a lost reply does not mean that the
  // device failed to apply a possibly non-idempotent operation.
  bool set(UID destination, uint16_t parameter, uint16_t subDevice,
           const uint8_t *data, size_t size, Callback callback,
           void *context = nullptr);
  bool discoveryCommand(UID destination, uint16_t parameter,
                        const uint8_t *data, size_t size,
                        Callback callback, void *context = nullptr);
  bool busy() const { return state_ != State::kIdle || queued_ > 0; }
  // Reports unrelated entries consumed while waiting for a deferred reply.
  // Called only from poll(); the Message reference is valid during callback.
  // queuedReplay marks automatic GET_LAST_MESSAGE recovery, whose freshness
  // is uncertain. Empty status ACKs and explicit queue reads are not reported.
  // The callback may enqueue, cancel, or replace/clear itself. Recursive poll()
  // is ignored. Cancelling the active request prevents its next queue read.
  // With no callback, unrelated entries are discarded. Configure in foreground.
  void setQueuedMessageCallback(QueuedMessageCallback callback,
                                void *context = nullptr);
  // Cancels requests with this context. The wire packet, if already started,
  // finishes safely before another packet can be transmitted.
  void cancel(void *context);

  // Includes start code zero. Data is copied. A zero size disables DMX.
  // A minimum 25ms refresh period bounds background bus use.
  bool setDMX(const uint8_t *data, size_t size, uint32_t period = 25000);
  UID uid() const { return uid_; }

 private:
  enum class State { kIdle, kSend, kTransmitting, kWaiting, kDelay };
  struct Request {
    Message message;
    Callback callback = nullptr;
    void *context = nullptr;
  };
  bool enqueue(CommandClass command, UID destination, uint16_t parameter,
               uint16_t subDevice, const uint8_t *data, size_t size,
               Callback callback, void *context);
  void finish(Status status, bool responsePending = false);
  void reserveBusUntil(uint32_t deadline);
  void response(const Message &message);
  void requestQueuedMessage(uint32_t delay);
  bool recoverQueuedMessage();
  void sendRequest();
  bool discoveryBranch() const;
  static bool reached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
  }

  Transport &transport_;
  UID uid_;
  Request queue_[kQueueSize];
  size_t head_ = 0;
  size_t queued_ = 0;
  Request active_;
  Message wireRequest_;
  Result result_;
  QueuedMessageCallback queuedMessageCallback_ = nullptr;
  void *queuedMessageContext_ = nullptr;
  State state_ = State::kIdle;
  uint8_t transaction_ = 0;
  uint8_t retries_ = 0;
  uint8_t continuations_ = 0;
  uint8_t queuedRetries_ = 0;
  bool recoveringQueue_ = false;
  bool overflow_ = false;
  bool invalid_ = false;
  bool cancelling_ = false;
  bool polling_ = false;
  uint32_t started_ = 0;
  uint32_t waitStarted_ = 0;
  uint32_t due_ = 0;
  uint32_t notBefore_ = 0;
  bool guard_ = false;
  uint8_t packet_[kMaxPacketSize]{};
  uint8_t dmx_[kDMXBufferSize]{};
  size_t dmxSize_ = 0;
  uint32_t dmxPeriod_ = 25000;
  uint32_t lastDMX_ = 0;
  bool dmxTransmitting_ = false;
  bool yieldDMX_ = false;
  bool draining_ = false;
  uint32_t drainResponseWindow_ = 0;
};

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
#endif  // TEENSYDMX_RDMCONTROLLER_H_
