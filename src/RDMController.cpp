#include "RDMController.h"

#include <algorithm>

namespace qindesign {
namespace teensydmx {
namespace rdm {

namespace {
constexpr uint32_t kResponseTimeout = 35000;
constexpr uint32_t kDiscoveryTimeout = 5800;
constexpr uint32_t kBroadcastWait = 2800;
constexpr uint32_t kResponseStartTimeout = 2800;
constexpr uint32_t kReceiveDetectionAllowance = 100;
constexpr uint32_t kPacketSpacing = 3000;
constexpr uint32_t kQueuedMessagePollInterval = 100000;
constexpr uint32_t kTransactionTimeout = 30000000;
constexpr uint8_t kMaxContinuations = 64;
constexpr uint8_t kMaxQueuedRetries = 2;
constexpr size_t kStatusMessageSize = 9;

bool isQueuedMessageStatus(uint8_t status) {
  return status >= static_cast<uint8_t>(StatusType::kGetLastMessage) &&
         status <= static_cast<uint8_t>(StatusType::kError);
}

bool isQueuedMessageRequest(const Message &message) {
  return message.commandClass == CommandClass::kGet &&
         message.parameter == pid::kQueuedMessage;
}

bool matchesOperation(const Message &request, const Message &response) {
  return response.parameter == request.parameter &&
         response.subDevice == request.subDevice &&
         static_cast<uint8_t>(response.commandClass) ==
             static_cast<uint8_t>(request.commandClass) + 1;
}
}  // namespace

bool Controller::get(UID destination, uint16_t parameter, uint16_t subDevice,
                     Callback callback, void *context,
                     const uint8_t *data, size_t size) {
  if (parameter == pid::kQueuedMessage &&
      (subDevice != 0 || size != 1 || data == nullptr ||
       !isQueuedMessageStatus(data[0]))) {
    return false;
  }
  return enqueue(CommandClass::kGet, destination, parameter, subDevice,
                 data, size, callback, context);
}

void Controller::setQueuedMessageCallback(
    QueuedMessageCallback callback, void *context) {
  queuedMessageCallback_ = callback;
  queuedMessageContext_ = context;
}

bool Controller::set(UID destination, uint16_t parameter, uint16_t subDevice,
                     const uint8_t *data, size_t size, Callback callback,
                     void *context) {
  return enqueue(CommandClass::kSet, destination, parameter, subDevice,
                 data, size, callback, context);
}

bool Controller::discoveryCommand(UID destination, uint16_t parameter,
                                  const uint8_t *data, size_t size,
                                  Callback callback, void *context) {
  if ((parameter == pid::kDiscUniqueBranch &&
       (size != 12 || destination != UID::broadcast())) ||
      ((parameter == pid::kDiscMute || parameter == pid::kDiscUnMute) &&
       size != 0) ||
      (parameter != pid::kDiscUniqueBranch && parameter != pid::kDiscMute &&
       parameter != pid::kDiscUnMute)) {
    return false;
  }
  return enqueue(CommandClass::kDiscovery, destination, parameter, 0,
                 data, size, callback, context);
}

bool Controller::enqueue(CommandClass command, UID destination,
                         uint16_t parameter, uint16_t subDevice,
                         const uint8_t *data, size_t size,
                         Callback callback, void *context) {
  if (cancelling_ || queued_ == kQueueSize || size > kMaxDataSize ||
      (size > 0 && data == nullptr) || uid_.isBroadcast() || uid_.value() == 0 ||
      (subDevice > 0x0200 && subDevice != 0xffff) ||
      (command == CommandClass::kGet &&
       (destination.isBroadcast() || subDevice == 0xffff))) {
    return false;
  }
  Request &request = queue_[(head_ + queued_) % kQueueSize];
  request.message = Message{};
  Message &message = request.message;
  message.source = uid_;
  message.destination = destination;
  message.commandClass = command;
  message.parameter = parameter;
  message.subDevice = subDevice;
  message.dataLength = size;
  if (size > 0) {
    std::copy_n(data, size, message.data);
  }
  request.callback = callback;
  request.context = context;
  ++queued_;
  return true;
}

bool Controller::setDMX(const uint8_t *data, size_t size, uint32_t period) {
  if (size > sizeof(dmx_) || (size > 0 && (data == nullptr || data[0] != 0)) ||
      period < 25000 || period > 1000000) {
    return false;
  }
  if (size > 0) {
    std::copy_n(data, size, dmx_);
  }
  dmxSize_ = size;
  dmxPeriod_ = period;
  return true;
}

bool Controller::discoveryBranch() const {
  return wireRequest_.commandClass == CommandClass::kDiscovery &&
         wireRequest_.parameter == pid::kDiscUniqueBranch;
}

void Controller::sendRequest() {
  wireRequest_.transaction = transaction_++;
  transport_.listenForDiscovery(discoveryBranch());
  transport_.clear();
  size_t size = encode(wireRequest_, packet_, sizeof(packet_));
  if (size == 0 || !transport_.send(packet_, size, true)) {
    finish(Status::kTransportError);
    return;
  }
  invalid_ = false;
  yieldDMX_ = false;
  state_ = State::kTransmitting;
}

void Controller::reserveBusUntil(uint32_t deadline) {
  // All reservations are short relative to half the micros() range. Preserve
  // a later existing deadline, including one that crosses clock rollover.
  if (!guard_ || reached(deadline, notBefore_)) {
    notBefore_ = deadline;
  }
  guard_ = true;
}

void Controller::finish(Status status, bool responsePending) {
  // Logical timeout/cancellation cannot cancel an outstanding wire exchange.
  // Reserve from request EOP, or defer that reservation until TX drains.
  const bool outstanding = responsePending &&
      (state_ == State::kTransmitting || state_ == State::kWaiting);
  const bool transmitting = transport_.transmitting();
  const bool broadcast = wireRequest_.destination.isBroadcast() ||
                         wireRequest_.subDevice == 0xffff;
  uint32_t responseWindow = 0;
  if (outstanding) {
    responseWindow = discoveryBranch() ? kDiscoveryTimeout :
        broadcast ? kBroadcastWait : kResponseTimeout;
  }
  const bool reserveDiscoveryWindow = discoveryBranch() &&
      (state_ == State::kTransmitting || state_ == State::kWaiting) &&
      !transmitting;
  // A replay is useful data, but is not proof that the lost advancing request
  // reached the responder. Never turn an old cached ACK into fresh success.
  result_.status = result_.queuedReplay &&
      (status == Status::kSuccess || status == Status::kNack) ?
      Status::kUncertainResponse : status;
  Callback callback = active_.callback;
  void *context = active_.context;
  state_ = State::kIdle;
  draining_ = transmitting;
  drainResponseWindow_ = draining_ ? responseWindow : 0;
  transport_.listenForDiscovery(false);
  reserveBusUntil(transport_.now() + kPacketSpacing);
  if (outstanding && !transmitting) {
    reserveBusUntil(transport_.lastTransmitEnd() + responseWindow +
                    kPacketSpacing);
  }
  if (reserveDiscoveryWindow) {
    // An early UID or collision does not rule out later responder activity.
    // E1.20 Table 3-2 reserves 5.8ms from discovery request EOP to the next
    // controller packet, including turnaround. Preserve any longer guard.
    reserveBusUntil(transport_.lastTransmitEnd() + kDiscoveryTimeout);
  }
  if (callback != nullptr) {
    callback(result_, context);
  }
}

void Controller::requestQueuedMessage(uint32_t delay) {
  delay = std::max(delay, kPacketSpacing);
  if (++continuations_ > kMaxContinuations || delay > kTransactionTimeout ||
      transport_.now() - started_ + delay > kTransactionTimeout) {
    finish(Status::kTimeout);
    return;
  }
  wireRequest_ = active_.message;
  wireRequest_.commandClass = CommandClass::kGet;
  wireRequest_.parameter = pid::kQueuedMessage;
  wireRequest_.subDevice = 0;
  wireRequest_.dataLength = 1;
  // Explicit queue reads retain the application's status filter. Ordinary
  // deferred GET/SET operations collect all queued entries via ADVISORY.
  wireRequest_.data[0] = isQueuedMessageRequest(active_.message) ?
      active_.message.data[0] : static_cast<uint8_t>(StatusType::kAdvisory);
  queuedRetries_ = 0;
  recoveringQueue_ = false;
  due_ = transport_.now() + delay;
  state_ = State::kDelay;
}

bool Controller::recoverQueuedMessage() {
  if (!isQueuedMessageRequest(wireRequest_) || wireRequest_.subDevice != 0 ||
      wireRequest_.dataLength != 1 ||
      !isQueuedMessageStatus(wireRequest_.data[0]) ||
      queuedRetries_ == kMaxQueuedRetries) {
    return false;
  }
  if (++continuations_ > kMaxContinuations ||
      transport_.now() - started_ + kPacketSpacing > kTransactionTimeout) {
    finish(Status::kTimeout);
    return true;
  }
  ++queuedRetries_;
  recoveringQueue_ = true;
  // An advancing queue read is destructive. Repeating it could skip the very
  // entry we are trying to recover. Retries only request the cached reply.
  wireRequest_.data[0] = static_cast<uint8_t>(StatusType::kGetLastMessage);
  due_ = transport_.now() + kPacketSpacing;
  state_ = State::kDelay;
  return true;
}

void Controller::response(const Message &message) {
  if (!matchesResponse(wireRequest_, message)) {
    invalid_ = true;
    return;
  }
  const ResponseType type = static_cast<ResponseType>(message.portOrResponseType);
  const bool queuedReply = isQueuedMessageRequest(wireRequest_);
  const bool statusReply = queuedReply && message.parameter == pid::kStatusMessages &&
      (type == ResponseType::kAck || type == ResponseType::kAckOverflow);
  const bool emptyStatus = statusReply && type == ResponseType::kAck &&
      message.dataLength == 0;
  const bool replayTimer = queuedReply && type == ResponseType::kAckTimer &&
      wireRequest_.data[0] == static_cast<uint8_t>(StatusType::kGetLastMessage);
  // Validate control payloads before deciding whether a queue entry belongs to
  // this operation. A malformed unrelated entry is still a protocol error.
  if (((type == ResponseType::kAckTimer || type == ResponseType::kNackReason) &&
       message.dataLength != 2) ||
      (statusReply &&
       (message.commandClass != CommandClass::kGetResponse ||
        message.subDevice != 0 || message.dataLength % kStatusMessageSize != 0)) ||
      (type == ResponseType::kAckOverflow &&
       (message.commandClass != CommandClass::kGetResponse ||
        message.dataLength == 0))) {
    invalid_ = true;
    return;
  }
  const bool queueControl = queuedReply &&
      message.parameter == pid::kQueuedMessage;
  if (queueControl && (message.subDevice != 0 ||
                      message.commandClass != CommandClass::kGetResponse)) {
    invalid_ = true;
    return;
  }
  if (recoveringQueue_ && emptyStatus && !isQueuedMessageRequest(active_.message)) {
    // An empty replay may be cached or may indicate no cache. It cannot
    // confirm deferred work. Explicit reads instead return the uncertain
    // decoded snapshot through the normal completion path below.
    requestQueuedMessage(kQueuedMessagePollInterval);
    return;
  }
  if (queuedReply && !isQueuedMessageRequest(active_.message) &&
      !queueControl && !matchesOperation(active_.message, message)) {
    // A queue read consumes exactly one reply, which may describe another
    // operation or report status (including an empty queue). Fetch another
    // entry instead of expecting a second reply to this wire transaction.
    if (queuedMessageCallback_ != nullptr && !emptyStatus) {
      // This exchange has ended. Cancellation from the callback must not
      // reserve another response window or leave a continuation scheduled.
      state_ = State::kDelay;
      queuedMessageCallback_(message, recoveringQueue_, queuedMessageContext_);
      if (state_ != State::kDelay) {
        return;
      }
    }
    if (replayTimer) {
      // Report an unrelated cached timer once, but do not turn replay into a
      // new advancing request. The active operation remains unconfirmed.
      finish(Status::kInvalidResponse);
      return;
    }
    // With no advertised entries, wait briefly for the deferred work to finish.
    requestQueuedMessage(message.messageCount == 0 ?
                         kQueuedMessagePollInterval : kPacketSpacing);
    return;
  }
  // An ACK of QUEUED_MESSAGE itself cannot complete a different operation.
  if (queueControl && !isQueuedMessageRequest(active_.message) &&
      type != ResponseType::kAckTimer && type != ResponseType::kNackReason) {
    finish(Status::kInvalidResponse);
    return;
  }
  result_.response = message;
  if ((type == ResponseType::kAckOverflow &&
       (isQueuedMessageRequest(active_.message) || recoveringQueue_)) ||
      (overflow_ && type == ResponseType::kAckTimer) || replayTimer) {
    // An explicit queue read lacks the original PID's request parameters, so
    // it cannot safely continue that overflow transfer. A recovered fragment
    // may also belong to an older transfer. Nor may ACK_TIMER switch an
    // existing transfer to QUEUED_MESSAGE midway through its data. A timer
    // returned by GET_LAST_MESSAGE is a snapshot, not permission to advance;
    // that continuation is unsupported for both explicit and recovery reads.
    finish(Status::kInvalidResponse);
    return;
  }
  if (type != ResponseType::kAckTimer) {
    result_.queuedReplay |= recoveringQueue_;
  }
  if (type == ResponseType::kNackReason) {
    result_.nackReason = read16(message.data);
    finish(Status::kNack);
    return;
  }
  if (type == ResponseType::kAckTimer) {
    const uint16_t tenths = read16(message.data);
    // Check before conversion to microseconds, which can overflow uint32_t.
    if (tenths > kTransactionTimeout / 100000) {
      finish(Status::kTimeout);
      return;
    }
    requestQueuedMessage(uint32_t{tenths} * 100000);
    return;
  }
  if (result_.dataLength + message.dataLength > sizeof(result_.data)) {
    finish(Status::kBufferFull);
    return;
  }
  std::copy_n(message.data, message.dataLength,
              result_.data + result_.dataLength);
  result_.dataLength += message.dataLength;
  if (type == ResponseType::kAckOverflow) {
    if (active_.message.commandClass != CommandClass::kGet ||
        ++continuations_ > kMaxContinuations || message.dataLength == 0) {
      finish(Status::kInvalidResponse);
      return;
    }
    overflow_ = true;
    wireRequest_ = active_.message;
    recoveringQueue_ = false;
    due_ = transport_.now() + kPacketSpacing;
    state_ = State::kDelay;
    return;
  }
  finish(Status::kSuccess);
}

void Controller::poll() {
  if (polling_ || cancelling_) {
    return;
  }
  struct PollGuard {
    explicit PollGuard(bool &flag) : flag_(flag) { flag_ = true; }
    ~PollGuard() { flag_ = false; }
    bool &flag_;
  } pollGuard(polling_);
  const uint32_t time = transport_.now();
  if (!transport_.healthy()) {
    if (state_ != State::kIdle) {
      finish(Status::kTransportError);
    } else if (queued_ > 0) {
      active_ = queue_[head_];
      head_ = (head_ + 1) % kQueueSize;
      --queued_;
      result_ = Result{};
      finish(Status::kTransportError);
    }
    return;
  }
  if (state_ != State::kIdle && time - started_ >= kTransactionTimeout) {
    finish(Status::kTimeout, true);
    return;
  }
  if (dmxTransmitting_ || draining_) {
    if (transport_.transmitting()) {
      return;
    }
    if (dmxTransmitting_) {
      yieldDMX_ = true;
    }
    dmxTransmitting_ = false;
    draining_ = false;
    reserveBusUntil(transport_.lastTransmitEnd() + kPacketSpacing +
                    drainResponseWindow_);
    drainResponseWindow_ = 0;
  }
  if (state_ == State::kTransmitting) {
    if (transport_.transmitting()) {
      return;
    }
    waitStarted_ = transport_.lastTransmitEnd();
    state_ = State::kWaiting;
  }
  if (state_ == State::kWaiting) {
    const ReceiveResult received = transport_.receive(packet_, sizeof(packet_));
    const uint32_t handledAt = transport_.now();
    const size_t size = received.size;
    const bool late = received.startValid &&
        received.start - waitStarted_ > kResponseStartTimeout;
    const uint32_t receiveTimeout = discoveryBranch() ?
        kDiscoveryTimeout : kResponseTimeout;
    const bool missingTiming = size > 0 &&
        (!received.startValid || !received.endValid);
    const bool tooLong = size > 0 && received.endValid &&
        received.end - waitStarted_ > receiveTimeout;
    if (size > 0) {
      // Packet spacing is a bus constraint, separate from RDM eligibility.
      // Establish it before callbacks or any continuation can enable DMX.
      const uint32_t end = received.endValid ? received.end : handledAt;
      reserveBusUntil(end + kPacketSpacing);
    } else if (received.error) {
      // Raw errors need not have an end-of-packet timestamp.
      reserveBusUntil(handledAt + kPacketSpacing);
    }
    invalid_ |= received.error || late || tooLong || missingTiming;
    if (discoveryBranch()) {
      if (size > 0 || received.error) {
        UID uid;
        if (late || tooLong || missingTiming) {
          finish(Status::kInvalidResponse);
        } else if (!received.error && decodeDiscovery(packet_, size, &uid)) {
          result_.discoveredUID = uid;
          finish(Status::kSuccess);
        } else {
          finish(Status::kCollision);
        }
        return;
      }
    } else if (size > 0) {
      Message message;
      if (!received.error && !late && !tooLong && !missingTiming &&
          decode(packet_, size, &message)) {
        response(message);
        if (state_ != State::kWaiting) {
          return;
        }
      } else {
        invalid_ = true;
      }
    }
    const bool broadcast = (wireRequest_.destination.isBroadcast() ||
                            wireRequest_.subDevice == 0xffff) &&
                           !discoveryBranch();
    // Invalid activity remains activity after receive() clears the transport's
    // flags. Do not collapse an incomplete/corrupt response window to silence.
    const uint32_t timeout = broadcast ? kBroadcastWait :
        (received.activity || invalid_ ? receiveTimeout :
            kResponseStartTimeout + kReceiveDetectionAllowance);
    // Expire only an observation made strictly after the inclusive deadline.
    // An ISR may complete the packet after this snapshot, even within the
    // deadline's final microsecond. A later clock read cannot expire it.
    if (received.observedAt - waitStarted_ <= timeout) {
      return;
    }
    // Silence and incomplete/invalid activity finish collection at this
    // decision point. Both DMX and RDM must wait through the following guard.
    reserveBusUntil(handledAt + kPacketSpacing);
    if (broadcast) {
      finish(Status::kBroadcast);
    } else if (isQueuedMessageRequest(wireRequest_)) {
      if (!recoverQueuedMessage()) {
        finish(invalid_ ? Status::kInvalidResponse : Status::kTimeout);
      }
    } else if (!invalid_ && active_.message.commandClass == CommandClass::kGet &&
               continuations_ == 0 && retries_++ < 2) {
      due_ = handledAt + kPacketSpacing;
      state_ = State::kDelay;
    } else {
      finish(invalid_ ? Status::kInvalidResponse : Status::kTimeout);
    }
    return;
  }
  if (transport_.transmitting() || (guard_ && !reached(time, notBefore_))) {
    return;
  }
  guard_ = false;
  // Give overdue DMX priority, but let one ready RDM request follow each DMX
  // frame. A full universe plus the bus guard can exceed the refresh period;
  // without this yield, continuously overdue DMX would starve RDM entirely.
  const bool rdmReady = (state_ == State::kIdle && queued_ > 0) ||
      state_ == State::kSend || (state_ == State::kDelay && reached(time, due_));
  if (dmxSize_ > 0 && time - lastDMX_ >= dmxPeriod_ &&
      !(yieldDMX_ && rdmReady)) {
    transport_.listenForDiscovery(false);
    transport_.clear();
    if (transport_.send(dmx_, dmxSize_, true)) {
      lastDMX_ = time;
      dmxTransmitting_ = true;
    }
    return;
  }
  if (state_ == State::kIdle && queued_ > 0) {
    active_ = queue_[head_];
    head_ = (head_ + 1) % kQueueSize;
    --queued_;
    wireRequest_ = active_.message;
    result_ = Result{};
    retries_ = 0;
    continuations_ = 0;
    queuedRetries_ = 0;
    recoveringQueue_ = false;
    overflow_ = false;
    started_ = time;
    state_ = State::kSend;
  }
  if (state_ == State::kSend ||
      (state_ == State::kDelay && reached(time, due_))) {
    sendRequest();
  }
}

void Controller::cancel(void *context) {
  if (cancelling_) {
    return;
  }
  cancelling_ = true;
  if (state_ != State::kIdle && active_.context == context) {
    finish(Status::kCancelled, true);
  }
  const size_t count = queued_;
  for (size_t i = 0; i < count; ++i) {
    Request request = queue_[head_];
    head_ = (head_ + 1) % kQueueSize;
    --queued_;
    if (request.context == context) {
      if (request.callback != nullptr) {
        Result cancelled;
        cancelled.status = Status::kCancelled;
        request.callback(cancelled, context);
      }
    } else {
      queue_[(head_ + queued_) % kQueueSize] = request;
      ++queued_;
    }
  }
  cancelling_ = false;
}

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
