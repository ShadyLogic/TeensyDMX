#include "RDMPort.h"

#include <algorithm>
#include <Arduino.h>
#include <util/atomic.h>

namespace qindesign {
namespace teensydmx {
namespace rdm {

bool TeensyPort::begin(void (*direction)(bool)) {
  if (began_ || direction == nullptr || receiver_.serialNumber() <= 0) {
    return false;
  }
  receiver_.rdmPort_ = this;
  receiver_.setSetTXNotRXFunc(direction);
  receiver_.begin();
  receiver_.receiveHandler_->setRXEnabled(true);
  // Reserve a timer now, rather than discovering resource exhaustion while
  // driving a BREAK. The timer remains reserved until end().
  if (!timer_.begin([this]() { timerExpired(); }, uint32_t{1000000})) {
    receiver_.end();
    receiver_.rdmPort_ = nullptr;
    return false;
  }
  timer_.setPriority(receiver_.receiveHandler_->priority());
  fault_ = false;
  began_ = true;
  return true;
}

void TeensyPort::end() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    timer_.end();
    if (began_) {
      receiver_.receiveHandler_->setTXInvert(false);
      receiver_.end();
      receiver_.setTXNotRX(false);
    }
    receiver_.rdmPort_ = nullptr;
    began_ = false;
    state_ = State::kIdle;
    rxSize_ = 0;
    ready_ = false;
    error_ = false;
    inFrame_ = false;
    discovery_ = false;
    dmxSize_ = 0;
    dmxReady_ = false;
    receivingDMX_ = false;
  }
}

uint32_t TeensyPort::now() const { return micros(); }

bool TeensyPort::transmitting() const { return state_ != State::kIdle; }

void TeensyPort::arm(uint32_t delay) {
  if (!timer_.restart(std::max(uint32_t{1}, delay))) {
    fail();
  }
}

void TeensyPort::fail() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    fault_ = true;
    receiver_.receiveHandler_->abortTX();
    receiver_.receiveHandler_->setTXInvert(false);
    receiver_.setTXNotRX(false);
    receiver_.receiveHandler_->setRXEnabled(true);
    rxSize_ = 0;
    ready_ = false;
    inFrame_ = false;
    receivingDMX_ = false;
    state_ = State::kIdle;
  }
}

bool TeensyPort::send(const uint8_t *data, size_t size, bool withBreak) {
  if (data == nullptr || size == 0 || size > sizeof(tx_)) {
    return false;
  }
  bool accepted = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (healthy() && !transmitting()) {
      std::copy_n(data, size, tx_);
      txSize_ = size;
      txBreak_ = withBreak;
      startTransmit();
      accepted = !fault_;
    }
  }
  return accepted;
}

void TeensyPort::startTransmit() {
  receivingDMX_ = false;
  receiver_.receiveHandler_->setRXEnabled(false);
  receiver_.setTXNotRX(true);
  state_ = State::kDriverSettle;
  arm(4);  // Allow the external transceiver to enable before changing TX.
}

void TeensyPort::timerExpired() {
  if (!healthy()) {
    return;
  }
  switch (state_) {
    case State::kResponseDelay:
      startTransmit();
      break;
    case State::kDriverSettle:
      if (txBreak_) {
        receiver_.receiveHandler_->setTXInvert(true);
        state_ = State::kBreak;
        arm(176);
        break;
      }
      state_ = State::kData;
      arm(1000000);
      if (!fault_) {
        receiver_.receiveHandler_->startTX(tx_, txSize_);
      }
      break;
    case State::kBreak:
      receiver_.receiveHandler_->setTXInvert(false);
      state_ = State::kMAB;
      arm(12);
      break;
    case State::kMAB:
      state_ = State::kData;
      arm(1000000);
      if (!fault_) {
        receiver_.receiveHandler_->startTX(tx_, txSize_);
      }
      break;
    case State::kData:
      // TC normally parks the timer after the last stop bit. If it never
      // arrives, stop the UART and release the bus rather than driving forever.
      fail();
      break;
    case State::kIdle:
      if (discovery_ && rxSize_ > 0 && !ready_) {
        packetComplete(micros());
        arm(1000000);
      } else if (receivingDMX_) {
        completeDMX();
      }
      break;
    default:
      break;
  }
}

void TeensyPort::transmitComplete() {
  if (!healthy() || state_ != State::kData) {
    return;  // Ignore a completion left pending after an abort or shutdown.
  }
  // The UART TC flag guarantees that the final stop bit has left the pin.
  transmitEnd_ = micros();
  receiver_.setTXNotRX(false);
  receiver_.receiveHandler_->setRXEnabled(true);
  rxSize_ = 0;
  inFrame_ = false;
  state_ = State::kIdle;
  arm(1000000);
}

void TeensyPort::clear() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    rxSize_ = 0;
    ready_ = false;
    error_ = false;
    inFrame_ = false;
    receivingDMX_ = false;
  }
}

void TeensyPort::listenForDiscovery(bool enabled) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    discovery_ = enabled;
    rxSize_ = 0;
    ready_ = false;
    error_ = false;
    inFrame_ = false;
    receivingDMX_ = false;
  }
}

ReceiveResult TeensyPort::receive(uint8_t *out, size_t capacity) {
  ReceiveResult result;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    result.observedAt = micros();
    result.error = error_;
    result.activity = ready_ || inFrame_ || rxSize_ > 0 || error_;
    result.startValid = ready_ || inFrame_ || rxSize_ > 0;
    result.endValid = ready_;
    result.start = ready_ ? packetStart_ : receiveStart_;
    result.end = ready_ ? packetEnd_ : 0;
    if (ready_) {
      if (out != nullptr && capacity >= rxSize_) {
        result.size = rxSize_;
        std::copy_n(rx_, result.size, out);
      } else {
        result.error = true;
      }
      rxSize_ = 0;
      ready_ = false;
    }
    error_ = false;
  }
  return result;
}

size_t TeensyPort::readDMX(uint8_t *out, size_t capacity, size_t startChannel) {
  size_t size = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (dmxReady_ && out != nullptr && startChannel < dmxSize_) {
      size = std::min(capacity, dmxSize_ - startChannel);
      std::copy_n(dmx_ + startChannel, size, out);
    }
    dmxReady_ = false;
  }
  return size;
}

void TeensyPort::completeDMX() {
  if (receivingDMX_ && !discardDMX_) {
    dmxReady_ = dmxSize_ > 0;
  }
  receivingDMX_ = false;
}

void TeensyPort::setRequestHandler(RequestHandler handler, void *context) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    requestHandler_ = handler;
    requestContext_ = context;
  }
}

void TeensyPort::receiveBreak(uint32_t time) {
  if (!healthy() || transmitting()) {
    return;
  }
  if (discovery_) {
    receiveError();
    return;
  }
  completeDMX();
  if (!ready_) {
    if (!inFrame_ || rxSize_ > 0) {
      receiveStart_ = time - 44;
    }
    rxSize_ = 0;
    inFrame_ = true;
  }
}

void TeensyPort::receiveError() {
  if (healthy() && !transmitting()) {
    error_ = true;
    if (!discovery_ && !ready_) {
      rxSize_ = 0;
      inFrame_ = false;
      receivingDMX_ = false;
    }
  }
}

void TeensyPort::receiveIdle(uint32_t time) {
  if (healthy() && discovery_ && !transmitting() && rxSize_ > 0 && !ready_ &&
      time - lastByteTime_ >= 2100) {
    packetComplete(time);
  }
}

void TeensyPort::receiveByte(uint8_t value, uint32_t time) {
  if (!healthy() || transmitting()) {
    return;
  }
  if (receivingDMX_) {
    if (!discardDMX_ && dmxSize_ < sizeof(dmx_)) {
      dmx_[dmxSize_++] = value;
    }
    // Completion at the next BREAK preserves legal inter-slot gaps. A frame
    // with no following BREAK becomes available after a one-second idle.
    arm(1000000);
    return;
  }
  if (ready_) {
    error_ = true;
    return;
  }
  if (!discovery_ && !inFrame_) {
    return;
  }
  if (rxSize_ == sizeof(rx_)) {
    receiveError();
    return;
  }
  if (!discovery_ && rxSize_ == 0 && time - receiveStart_ < 140) {
    receiveError();
    return;
  }
  if (!discovery_ && rxSize_ > 0 && time - lastByteTime_ > 2144) {
    receiveError();
    return;
  }
  if (discovery_ && rxSize_ == 0) {
    receiveStart_ = time - 44;
  }
  if (!discovery_ && rxSize_ == 0 && value == 0) {
    receivingDMX_ = true;
    discardDMX_ = dmxReady_;
    if (!discardDMX_) {
      dmx_[0] = 0;
      dmxSize_ = 1;
    }
    inFrame_ = false;
    arm(1000000);
    return;
  }
  if (!discovery_ && rxSize_ == 0 && value != kStartCode) {
    inFrame_ = false;  // Ignore normal DMX and other alternate start codes.
    return;
  }
  rx_[rxSize_++] = value;
  lastByteTime_ = time;
  if (discovery_) {
    UID uid;
    if (decodeDiscovery(rx_, rxSize_, &uid)) {
      packetComplete(time);
      arm(1000000);
    } else {
      // Allow legal discovery inter-slot gaps, but bound the entire receive
      // window even when a collision creates a stream of undecodable bytes.
      const uint32_t elapsed = micros() - receiveStart_;
      arm(elapsed < 3000 ? std::min(uint32_t{2100}, 3000 - elapsed) : 1);
    }
  } else if (rxSize_ >= 3) {
    if (rx_[2] < kHeaderSize) {
      receiveError();
    } else if (rxSize_ == size_t{rx_[2]} + 2) {
      packetComplete(time);
    }
  }
}

void TeensyPort::packetComplete(uint32_t time) {
  inFrame_ = false;
  if (requestHandler_ != nullptr && !discovery_) {
    bool withBreak = true;
    txSize_ = requestHandler_(rx_, rxSize_, tx_, sizeof(tx_),
                             &withBreak, requestContext_);
    rxSize_ = 0;
    if (txSize_ > 0 && txSize_ <= sizeof(tx_)) {
      const uint32_t elapsed = micros() - time;
      if (elapsed > 1900) {
        error_ = true;  // A slow processor must not send a late response.
        return;
      }
      txBreak_ = withBreak;
      state_ = State::kResponseDelay;
      arm(elapsed < 176 ? 176 - elapsed : 1);
    }
  } else {
    // Freeze the packet's timing before publishing the mailbox. Idle/collision
    // detection may occur later than the final byte actually received.
    packetStart_ = receiveStart_;
    packetEnd_ = lastByteTime_;
    ready_ = true;
  }
}

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
