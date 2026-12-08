#include "RDMResponder.h"

#include <algorithm>
#include <atomic>

namespace qindesign {
namespace teensydmx {
namespace rdm {

namespace {
constexpr uint16_t kParameters[] = {
  pid::kQueuedMessage, pid::kStatusMessages, pid::kSupportedParameters,
  pid::kDeviceInfo, pid::kDeviceModelDescription, pid::kManufacturerLabel,
  pid::kDeviceLabel, pid::kSoftwareVersionLabel, pid::kDMXStartAddress,
  pid::kIdentifyDevice,
};
}  // namespace

bool Responder::begin() {
  if (began_ || info_.uid.isBroadcast() || info_.uid.value() == 0 ||
      info_.footprint > 512 ||
      (info_.footprint > 0 && (info_.startAddress == 0 ||
       info_.startAddress > 513 - info_.footprint))) {
    return false;
  }
  address_ = info_.footprint == 0 ? 0xffff : info_.startAddress;
  began_ = true;
  return true;
}

bool Responder::builtInPID(uint16_t parameter) {
  return std::find(std::begin(kParameters), std::end(kParameters), parameter) !=
         std::end(kParameters) || parameter <= pid::kDiscUnMute;
}

bool Responder::addHandler(uint16_t parameter, bool get, bool set,
                           Handler handler, void *context) {
  if (began_ || handler == nullptr || (!get && !set) ||
      handlerCount_ == kMaxHandlers || builtInPID(parameter)) {
    return false;
  }
  for (size_t i = 0; i < handlerCount_; ++i) {
    if (handlers_[i].parameter == parameter) {
      return false;
    }
  }
  handlers_[handlerCount_++] = Entry{parameter, get, set, handler, context};
  return true;
}

void Responder::setChangeCallback(ChangeCallback callback, void *context) {
  // Configure before attaching the responder to an active UART.
  changedCallback_ = callback;
  changedContext_ = context;
}

void Responder::nack(Message *response, NackReason reason) {
  response->portOrResponseType = static_cast<uint8_t>(ResponseType::kNackReason);
  response->dataLength = 2;
  write16(response->data, static_cast<uint16_t>(reason));
}

void Responder::ackTimer(Message *response) {
  response->portOrResponseType = static_cast<uint8_t>(ResponseType::kAckTimer);
  response->dataLength = 2;
  write16(response->data, 1);  // Retry after 100ms; application work is deferred.
}

void Responder::text(Message *response, const char *value) {
  size_t size = 0;
  while (size < 32 && value[size] != '\0') {
    response->data[size] = value[size];
    ++size;
  }
  response->dataLength = size;
}

bool Responder::addressed(UID destination) const {
  return destination == info_.uid ||
         (destination.isBroadcast() &&
          (destination.manufacturer() == 0xffff ||
           destination.manufacturer() == info_.uid.manufacturer()));
}

void Responder::queued(const Message &request, Message *response) {
  if (request.dataLength != 1 || request.data[0] < 1 || request.data[0] > 4) {
    nack(response, NackReason::kFormatError);
    return;
  }
  if (request.data[0] == static_cast<uint8_t>(StatusType::kGetLastMessage)) {
    if (haveLastQueuedResponse_ &&
        lastQueuedResponse_.destination == request.source) {
      *response = lastQueuedResponse_;
      response->transaction = request.transaction;
    } else {
      response->parameter = pid::kStatusMessages;
      response->dataLength = 0;
    }
    return;
  }
  if (pending_ != Pending::kEmpty && pendingRequest_.source == request.source) {
    std::atomic_signal_fence(std::memory_order_acquire);
    if (pending_ != Pending::kReady) {
      ackTimer(response);
    } else {
      *response = pendingResponse_;
      response->transaction = request.transaction;
      response->destination = request.source;
      pending_ = Pending::kEmpty;
    }
  } else {
    response->parameter = pid::kStatusMessages;
    response->dataLength = 0;
  }
  lastQueuedResponse_ = *response;
  haveLastQueuedResponse_ = true;
}

bool Responder::builtIn(const Message &request, Message *response) {
  if (!builtInPID(request.parameter)) {
    return false;
  }
  const bool set = request.commandClass == CommandClass::kSet;
  if (request.parameter == pid::kQueuedMessage && !set) {
    queued(request, response);
    return true;
  }
  if (set && request.parameter != pid::kDeviceLabel &&
      request.parameter != pid::kDMXStartAddress &&
      request.parameter != pid::kIdentifyDevice) {
    nack(response, NackReason::kUnsupportedCommandClass);
    return true;
  }
  if (!set && request.parameter != pid::kStatusMessages && request.dataLength != 0) {
    nack(response, NackReason::kFormatError);
    return true;
  }
  switch (request.parameter) {
    case pid::kSupportedParameters: {
      size_t size = 0;
      for (uint16_t parameter : kParameters) {
        if (parameter == pid::kDMXStartAddress && info_.footprint == 0) {
          continue;
        }
        write16(response->data + size, parameter);
        size += 2;
      }
      for (size_t i = 0; i < handlerCount_; ++i) {
        write16(response->data + size, handlers_[i].parameter);
        size += 2;
      }
      response->dataLength = size;
      break;
    }
    case pid::kStatusMessages:
      if (request.dataLength != 1 || request.data[0] > 4) {
        nack(response, NackReason::kFormatError);
      }
      break;
    case pid::kDeviceInfo:
      response->dataLength = 19;
      write16(response->data, 0x0100);
      write16(response->data + 2, info_.model);
      write16(response->data + 4, info_.productCategory);
      response->data[6] = info_.softwareVersion >> 24;
      response->data[7] = info_.softwareVersion >> 16;
      response->data[8] = info_.softwareVersion >> 8;
      response->data[9] = info_.softwareVersion;
      write16(response->data + 10, info_.footprint);
      response->data[12] = 1;
      response->data[13] = 1;
      write16(response->data + 14, address_);
      write16(response->data + 16, 0);
      response->data[18] = 0;
      break;
    case pid::kDeviceModelDescription:
      text(response, info_.modelDescription);
      break;
    case pid::kManufacturerLabel:
      text(response, info_.manufacturerLabel);
      break;
    case pid::kSoftwareVersionLabel:
      text(response, info_.softwareVersionLabel);
      break;
    case pid::kDeviceLabel:
      if (set) {
        if (request.dataLength > 32) {
          nack(response, NackReason::kFormatError);
          break;
        }
        std::copy_n(request.data, request.dataLength, info_.deviceLabel);
        info_.deviceLabel[request.dataLength] = '\0';
        ++changeGeneration_;
      } else {
        text(response, info_.deviceLabel);
      }
      break;
    case pid::kDMXStartAddress:
      if (info_.footprint == 0) {
        nack(response, NackReason::kUnknownPID);
      } else if (!set) {
        response->dataLength = 2;
        write16(response->data, address_);
      } else if (request.dataLength != 2) {
        nack(response, NackReason::kFormatError);
      } else {
        uint16_t address = read16(request.data);
        if (address == 0 || address > 513 - info_.footprint) {
          nack(response, NackReason::kDataOutOfRange);
        } else {
          address_ = address;
          ++changeGeneration_;
        }
      }
      break;
    case pid::kIdentifyDevice:
      if (!set) {
        response->dataLength = 1;
        response->data[0] = identify_;
      } else if (request.dataLength != 1) {
        nack(response, NackReason::kFormatError);
      } else if (request.data[0] > 1) {
        nack(response, NackReason::kDataOutOfRange);
      } else {
        identify_ = request.data[0] != 0;
        ++changeGeneration_;
      }
      break;
    default:
      nack(response, NackReason::kUnsupportedCommandClass);
      break;
  }
  return true;
}

size_t Responder::processPacket(const uint8_t *data, size_t size, uint8_t *out,
                                size_t capacity, bool *withBreak, void *context) {
  if (context == nullptr) {
    return 0;
  }
  return static_cast<Responder *>(context)->process(data, size, out,
                                                    capacity, withBreak);
}

size_t Responder::process(const uint8_t *data, size_t size, uint8_t *out,
                          size_t capacity, bool *withBreak) {
  Message request;
  if (!began_ || withBreak == nullptr || !decode(data, size, &request) ||
      !addressed(request.destination) || request.source.isBroadcast() ||
      request.source.value() == 0 || request.portOrResponseType == 0 ||
      (request.commandClass != CommandClass::kDiscovery &&
       request.commandClass != CommandClass::kGet &&
       request.commandClass != CommandClass::kSet)) {
    return 0;
  }
  const bool broadcast = request.destination.isBroadcast();
  if ((broadcast && request.commandClass == CommandClass::kGet) ||
      request.subDevice == 0xffff) {
    return 0;  // This responder has no subdevices.
  }
  Message response;
  response.source = info_.uid;
  response.destination = request.source;
  response.transaction = request.transaction;
  response.subDevice = request.subDevice;
  response.parameter = request.parameter;
  response.commandClass = static_cast<CommandClass>(
      static_cast<uint8_t>(request.commandClass) + 1);
  response.portOrResponseType = static_cast<uint8_t>(ResponseType::kAck);
  *withBreak = true;

  if (request.subDevice != 0) {
    nack(&response, NackReason::kSubDeviceOutOfRange);
  } else if (request.commandClass == CommandClass::kDiscovery) {
    if (request.parameter == pid::kDiscUniqueBranch) {
      if (muted_ || request.dataLength != 12 ||
          info_.uid < UID::read(request.data) ||
          UID::read(request.data + 6) < info_.uid) {
        return 0;
      }
      *withBreak = false;
      return encodeDiscovery(info_.uid, out, capacity);
    }
    if ((request.parameter != pid::kDiscMute &&
         request.parameter != pid::kDiscUnMute) || request.dataLength != 0) {
      return 0;
    }
    muted_ = request.parameter == pid::kDiscMute;
    response.dataLength = 2;
    write16(response.data, 0);  // No proxy or managed-proxy flags.
  } else if (!builtIn(request, &response)) {
    Entry *entry = nullptr;
    for (size_t i = 0; i < handlerCount_; ++i) {
      if (handlers_[i].parameter == request.parameter) {
        entry = &handlers_[i];
        break;
      }
    }
    if (entry == nullptr) {
      nack(&response, NackReason::kUnknownPID);
    } else if ((request.commandClass == CommandClass::kGet && !entry->get) ||
               (request.commandClass == CommandClass::kSet && !entry->set)) {
      nack(&response, NackReason::kUnsupportedCommandClass);
    } else if (pending_ != Pending::kEmpty) {
      nack(&response, NackReason::kBufferFull);
    } else {
      pendingRequest_ = request;
      pendingResponse_ = response;
      pendingHandler_ = entry;
      std::atomic_signal_fence(std::memory_order_release);
      pending_ = Pending::kWaiting;
      ackTimer(&response);
    }
  }
  if (broadcast) {
    return 0;
  }
  response.messageCount = pending_ == Pending::kReady ? 1 : 0;
  return encode(response, out, capacity);
}

void Responder::poll() {
  if (pending_ == Pending::kWaiting) {
    pending_ = Pending::kRunning;
    std::atomic_signal_fence(std::memory_order_acquire);
    pendingHandler_->handler(pendingRequest_, &pendingResponse_,
                              pendingHandler_->context);
    pendingResponse_.source = info_.uid;
    pendingResponse_.destination = pendingRequest_.source;
    pendingResponse_.subDevice = pendingRequest_.subDevice;
    pendingResponse_.parameter = pendingRequest_.parameter;
    pendingResponse_.commandClass = static_cast<CommandClass>(
        static_cast<uint8_t>(pendingRequest_.commandClass) + 1);
    if (pendingResponse_.dataLength > kMaxDataSize ||
        pendingResponse_.portOrResponseType >
            static_cast<uint8_t>(ResponseType::kAckOverflow) ||
        pendingResponse_.portOrResponseType ==
            static_cast<uint8_t>(ResponseType::kAckTimer) ||
        (pendingResponse_.portOrResponseType ==
             static_cast<uint8_t>(ResponseType::kNackReason) &&
         pendingResponse_.dataLength != 2)) {
      nack(&pendingResponse_, NackReason::kHardwareFault);
    }
    std::atomic_signal_fence(std::memory_order_release);
    // Broadcast operations execute but never leave a queued unicast result.
    pending_ = pendingRequest_.destination.isBroadcast() ?
               Pending::kEmpty : Pending::kReady;
  }
  const uint32_t generation = changeGeneration_;
  if (generation != notifiedGeneration_) {
    notifiedGeneration_ = generation;
    if (changedCallback_ != nullptr) {
      changedCallback_(changedContext_);
    }
  }
}

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
