// Hardware-independent protocol and state-machine tests.
#include "RDM.h"
#include "RDMController.h"
#include "RDMDiscovery.h"
#include "RDMResponder.h"
#include "RDMPort.h"
#include <util/atomic.h>

#include <algorithm>
#include <cstring>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace rdm = qindesign::teensydmx::rdm;

#define CHECK(condition) do { if (!(condition)) { \
  throw std::runtime_error(std::string(__FILE__) + ":" + \
                           std::to_string(__LINE__) + ": " #condition); \
} } while (false)

const rdm::UID kController(0x1234, 1);
const rdm::UID kDevice(0x5678, 0x12345678);

rdm::Responder::DeviceInfo deviceInfo(rdm::UID uid = kDevice) {
  rdm::Responder::DeviceInfo info;
  info.uid = uid;
  info.footprint = 16;
  info.startAddress = 1;
  std::strcpy(info.manufacturerLabel, "Test manufacturer");
  std::strcpy(info.modelDescription, "Test fixture");
  std::strcpy(info.softwareVersionLabel, "1.0");
  std::strcpy(info.deviceLabel, "Fixture");
  return info;
}

rdm::Message reply(const rdm::Message &request) {
  rdm::Message response;
  response.destination = request.source;
  response.source = request.destination;
  response.transaction = request.transaction;
  response.subDevice = request.subDevice;
  response.commandClass = static_cast<rdm::CommandClass>(
      static_cast<uint8_t>(request.commandClass) + 1);
  response.parameter = request.parameter;
  response.portOrResponseType = 0;
  return response;
}

rdm::Message timerReply(const rdm::Message &request, uint16_t delay = 0) {
  auto response = reply(request);
  response.portOrResponseType =
      static_cast<uint8_t>(rdm::ResponseType::kAckTimer);
  response.dataLength = 2;
  rdm::write16(response.data, delay);
  return response;
}

class FakeTransport final : public rdm::Transport {
 public:
  uint32_t time = 0;
  bool good = true;
  bool discovery = false;
  std::vector<std::vector<uint8_t>> sent;
  std::vector<uint32_t> sentAt;
  std::vector<rdm::Responder *> devices;
  std::function<void(const rdm::Message &)> onRequest;
  std::function<void()> beforeReceive;
  std::function<void()> afterReceive;
  bool receiveStartValid = true;
  bool receiveEndValid = true;
  bool receiveReady = true;

  bool send(const uint8_t *data, size_t size, bool withBreak) override {
    if (busy_ || !good) {
      return false;
    }
    sent.emplace_back(data, data + size);
    sentAt.push_back(time);
    busy_ = true;
    transmitDue_ = time + size*44 + (withBreak ? 192 : 4);
    return true;
  }
  bool transmitting() const override { return busy_; }
  bool healthy() const override { return good; }
  uint32_t now() const override { return time; }
  uint32_t lastTransmitEnd() const override { return transmitEnd_; }
  bool receiveStarted() const {
    return (!incoming_.empty() || collision_) && reached(time, receiveStart_);
  }
  uint32_t receiveStart() const { return receiveStart_; }
  uint32_t lastReceiveEnd() const { return receiveDue_; }
  void listenForDiscovery(bool enabled) override { discovery = enabled; clear(); }
  void clear() override { incoming_.clear(); collision_ = false; }
  rdm::ReceiveResult receive(uint8_t *out, size_t capacity) override {
    if (beforeReceive) {
      auto callback = std::move(beforeReceive);
      callback();
    }
    rdm::ReceiveResult result;
    result.observedAt = time;
    result.activity = receiveStarted();
    result.startValid = result.activity && receiveStartValid;
    result.start = result.startValid ? receiveStart_ : 0;
    if (result.activity && receiveReady && reached(time, receiveDue_)) {
      result.error = collision_;
      result.endValid = !incoming_.empty() && receiveEndValid;
      result.end = result.endValid ? receiveDue_ : 0;
      if (out != nullptr && capacity >= incoming_.size()) {
        result.size = incoming_.size();
        std::copy_n(incoming_.data(), result.size, out);
      } else {
        result.error = true;
      }
      clear();
    }
    if (afterReceive) {
      auto callback = std::move(afterReceive);
      callback();
    }
    return result;
  }
  void inject(const rdm::Message &message, uint32_t startDelay = 176) {
    uint8_t packet[rdm::kMaxPacketSize];
    size_t size = rdm::encode(message, packet, sizeof(packet));
    incoming_.assign(packet, packet + size);
    receiveStart_ = transmitEnd_ + startDelay;
    receiveDue_ = receiveStart_ + 188 + size*44;
  }
  void injectDiscovery(rdm::UID uid) {
    uint8_t packet[rdm::kDiscoverySize];
    size_t size = rdm::encodeDiscovery(uid, packet, sizeof(packet));
    incoming_.assign(packet, packet + size);
    receiveStart_ = transmitEnd_ + 176;
    receiveDue_ = receiveStart_ + size*44;
  }
  void injectCollision() {
    incoming_.clear();
    collision_ = true;
    receiveStart_ = transmitEnd_ + 176;
    receiveDue_ = transmitEnd_ + 200;
  }
  void delayCompletion(uint32_t delay) { receiveDue_ += delay; }
  void corruptReply() {
    CHECK(!incoming_.empty());
    incoming_.back() ^= 1;  // Damage the checksum without changing the header.
  }
  void advance(uint32_t elapsed = 100) {
    time += elapsed;
    if (!busy_ || !reached(time, transmitDue_)) {
      return;
    }
    busy_ = false;
    transmitEnd_ = transmitDue_;
    rdm::Message request;
    if (!rdm::decode(sent.back().data(), sent.back().size(), &request)) {
      return;
    }
    if (onRequest) {
      onRequest(request);
      return;
    }
    for (auto *device : devices) {
      uint8_t packet[rdm::kMaxPacketSize];
      bool withBreak = true;
      size_t size = device->process(sent.back().data(), sent.back().size(),
                                    packet, sizeof(packet), &withBreak);
      if (size == 0) {
        continue;
      }
      if (!incoming_.empty()) {
        collision_ = true;
      } else {
        incoming_.assign(packet, packet + size);
        receiveStart_ = transmitEnd_ + 176;
        receiveDue_ = receiveStart_ + (withBreak ? 188 : 0) + size*44;
      }
    }
  }

 private:
  static bool reached(uint32_t time, uint32_t deadline) {
    return static_cast<int32_t>(time - deadline) >= 0;
  }
  bool busy_ = false;
  uint32_t transmitDue_ = 0;
  uint32_t transmitEnd_ = 0;
  uint32_t receiveStart_ = 0;
  uint32_t receiveDue_ = 0;
  bool collision_ = false;
  std::vector<uint8_t> incoming_;
};

struct Completion {
  int calls = 0;
  rdm::Controller::Result result;
  static void completed(const rdm::Controller::Result &result, void *context) {
    auto *completion = static_cast<Completion *>(context);
    completion->result = result;
    ++completion->calls;
  }
};

struct QueuedNotifications {
  std::vector<rdm::Message> messages;
  std::vector<bool> replays;
  static void received(const rdm::Message &message, bool queuedReplay,
                       void *context) {
    auto *notifications = static_cast<QueuedNotifications *>(context);
    notifications->messages.push_back(message);
    notifications->replays.push_back(queuedReplay);
  }
};

void run(FakeTransport &transport, rdm::Controller &controller,
         size_t iterations = 1000, rdm::Responder *responder = nullptr) {
  for (size_t i = 0; i < iterations; ++i) {
    transport.advance();
    if (responder != nullptr) {
      responder->poll();
    }
    controller.poll();
  }
}

void testCodec() {
  rdm::Message message;
  message.source = kController;
  message.destination = kDevice;
  message.parameter = rdm::pid::kDeviceInfo;
  uint8_t packet[rdm::kMaxPacketSize];
  size_t size = rdm::encode(message, packet, sizeof(packet));
  CHECK(size == 26);
  CHECK(packet[0] == 0xcc && packet[1] == 1 && packet[2] == 24);
  CHECK(packet[3] == 0x56 && packet[4] == 0x78 && packet[8] == 0x78);
  CHECK(packet[9] == 0x12 && packet[10] == 0x34 && packet[14] == 1);
  rdm::Message decoded;
  CHECK(rdm::decode(packet, size, &decoded));
  CHECK(decoded.source == kController && decoded.destination == kDevice);
  CHECK(!rdm::decode(packet, size - 1, &decoded));
  packet[24] ^= 1;
  CHECK(!rdm::decode(packet, size, &decoded));
  packet[24] ^= 1;
  packet[23] = 1;
  rdm::write16(packet + 24, rdm::checksum(packet, 24));
  CHECK(!rdm::decode(packet, size, &decoded));
  message.dataLength = rdm::kMaxDataSize;
  std::fill_n(message.data, message.dataLength, 0xff);
  CHECK(rdm::encode(message, packet, sizeof(packet)) == 257);
  CHECK(rdm::decode(packet, sizeof(packet), &decoded));
  CHECK(decoded.dataLength == 231 && decoded.data[230] == 0xff);
  CHECK(rdm::encode(message, packet, 256) == 0);
  message.dataLength = 232;
  CHECK(rdm::encode(message, packet, sizeof(packet)) == 0);
  CHECK(!rdm::decode(nullptr, 26, &decoded));
  CHECK(rdm::UID(0x1234, 0xffffffff).isBroadcast());
}

void testDiscoveryCodec() {
  const uint8_t expected[] = {
    0xfe, 0xfe, 0xfe, 0xfe, 0xfe, 0xfe, 0xfe, 0xaa,
    0xba, 0x57, 0xbe, 0x75, 0xfe, 0x57, 0xfa, 0x7d,
    0xba, 0xdf, 0xbe, 0xfd, 0xaa, 0x5d, 0xee, 0x75,
  };
  rdm::UID uid(0x1234, 0x56789abc);
  uint8_t packet[24];
  CHECK(rdm::encodeDiscovery(uid, packet, sizeof(packet)) == 24);
  CHECK(std::equal(packet, packet + 24, expected));
  rdm::UID decoded;
  CHECK(rdm::decodeDiscovery(expected, sizeof(expected), &decoded));
  CHECK(decoded == uid);
  CHECK(rdm::decodeDiscovery(expected + 7, 17, &decoded));
  CHECK(!rdm::decodeDiscovery(expected, 23, &decoded));
  packet[10] ^= 2;
  CHECK(!rdm::decodeDiscovery(packet, sizeof(packet), &decoded));
}

void testGetSetAndNack() {
  FakeTransport transport;
  rdm::Responder responder(deviceInfo());
  CHECK(responder.begin());
  transport.devices.push_back(&responder);
  rdm::Controller controller(transport, kController);
  Completion completion;
  CHECK(controller.get(kDevice, rdm::pid::kDeviceInfo, 0,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.calls == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.dataLength == 19);
  CHECK(rdm::read16(completion.result.data + 10) == 16);
  uint8_t address[] = {0, 42};
  CHECK(controller.set(kDevice, rdm::pid::kDMXStartAddress, 0, address, 2,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(responder.startAddress() == 42 && completion.calls == 2);
  CHECK(controller.get(kDevice, 0x9999, 0, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kNack);
  CHECK(completion.result.nackReason == 0);
  CHECK(controller.get(kDevice, rdm::pid::kDeviceInfo, 1,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.nackReason == 9);
}

void testRetriesAndBroadcast() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  CHECK(controller.get(kDevice, rdm::pid::kDeviceInfo, 0,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(transport.sent.size() == 3 && completion.calls == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
  uint8_t identify = 1;
  CHECK(controller.set(kDevice, rdm::pid::kIdentifyDevice, 0, &identify, 1,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(transport.sent.size() == 4 && completion.calls == 2);
  CHECK(controller.set(rdm::UID::broadcast(), rdm::pid::kIdentifyDevice, 0,
                        &identify, 1, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kBroadcast);
  CHECK(!controller.get(rdm::UID::broadcast(), 1, 0, nullptr));
}

void testValidationAndWrap() {
  FakeTransport transport;
  transport.time = 0xfffff000;
  rdm::Controller controller(transport, kController);
  Completion completion;
  transport.onRequest = [&](const rdm::Message &request) {
    auto response = reply(request);
    response.transaction++;
    transport.inject(response);
  };
  CHECK(controller.get(kDevice, 1, 0, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
  CHECK(transport.sent.size() == 1);
  transport.onRequest = [&](const rdm::Message &request) {
    transport.inject(reply(request), 2900);
  };
  CHECK(controller.get(kDevice, 1, 0, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status != rdm::Controller::Status::kSuccess);
  transport.onRequest = [&](const rdm::Message &request) {
    transport.inject(reply(request));
  };
  CHECK(controller.get(kDevice, 1, 0, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  transport.onRequest = [&](const rdm::Message &request) {
    auto response = reply(request);
    response.dataLength = 231;
    transport.inject(response);
    transport.delayCompletion(19000);  // A timely start with a long packet.
  };
  CHECK(controller.get(kDevice, 1, 0, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  transport.onRequest = [&](const rdm::Message &request) {
    transport.inject(reply(request));
    transport.delayCompletion(40000);
  };
  CHECK(controller.get(kDevice, 1, 0, Completion::completed, &completion));
  run(transport, controller, 2000);
  CHECK(completion.result.status != rdm::Controller::Status::kSuccess);
}

void testOverflow() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  int responses = 0;
  transport.onRequest = [&](const rdm::Message &request) {
    auto response = reply(request);
    response.dataLength = 2;
    response.data[0] = ++responses;
    response.data[1] = 0xaa;
    response.portOrResponseType = responses == 1 ? 3 : 0;
    transport.inject(response);
  };
  CHECK(controller.get(kDevice, 0x9999, 0, Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.dataLength == 4);
  CHECK(completion.result.data[0] == 1 && completion.result.data[2] == 2);
  transport.onRequest = [&](const rdm::Message &request) {
    auto response = reply(request);
    response.portOrResponseType = 3;
    response.dataLength = 231;
    transport.inject(response);
  };
  CHECK(controller.get(kDevice, 0x9999, 0, Completion::completed, &completion));
  run(transport, controller, 2000);
  CHECK(completion.result.status == rdm::Controller::Status::kBufferFull);
}

void testDeferredResponder() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  rdm::Responder responder(deviceInfo());
  int calls = 0;
  CHECK(responder.addHandler(0x8000, true, true,
      [](const rdm::Message &, rdm::Message *response, void *context) {
        ++*static_cast<int *>(context);
        response->dataLength = 1;
        response->data[0] = 42;
      }, &calls));
  CHECK(responder.begin());
  transport.devices.push_back(&responder);
  Completion completion;
  CHECK(controller.set(kDevice, 0x8000, 0, nullptr, 0,
                        Completion::completed, &completion));
  run(transport, controller, 2500, &responder);
  CHECK(calls == 1 && completion.calls == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.response.commandClass == rdm::CommandClass::kSetResponse);
  CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
  uint8_t status = 1;
  CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                        Completion::completed, &completion, &status, 1));
  run(transport, controller, 1000, &responder);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.response.parameter == 0x8000);
  CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
  status = 2;
  CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                        Completion::completed, &completion, &status, 1));
  run(transport, controller, 1000, &responder);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.response.parameter == rdm::pid::kStatusMessages);
}

void testQueuedResponseMatching() {
  rdm::Message request;
  request.source = kController;
  request.destination = kDevice;
  request.parameter = rdm::pid::kQueuedMessage;
  request.transaction = 23;
  auto response = reply(request);
  response.parameter = 0x8000;
  response.subDevice = 512;
  CHECK(rdm::matchesResponse(request, response));
  response.commandClass = rdm::CommandClass::kSetResponse;
  CHECK(rdm::matchesResponse(request, response));
  response.subDevice = 513;
  CHECK(!rdm::matchesResponse(request, response));
  response.subDevice = 0xffff;
  CHECK(!rdm::matchesResponse(request, response));
  response.subDevice = 7;
  response.transaction++;
  CHECK(!rdm::matchesResponse(request, response));
  response.transaction = request.transaction;
  response.source = kController;
  CHECK(!rdm::matchesResponse(request, response));
  response.source = kDevice;
  response.destination = kDevice;
  CHECK(!rdm::matchesResponse(request, response));
  response.destination = kController;
  response.commandClass = rdm::CommandClass::kDiscoveryResponse;
  CHECK(!rdm::matchesResponse(request, response));
  response.commandClass = rdm::CommandClass::kGetResponse;
  response.portOrResponseType = 4;
  CHECK(!rdm::matchesResponse(request, response));

  // The queued-message exception applies only to GET:QUEUED_MESSAGE.
  request.commandClass = rdm::CommandClass::kSet;
  response = reply(request);
  response.parameter = 0x8000;
  CHECK(!rdm::matchesResponse(request, response));
  request.commandClass = rdm::CommandClass::kGet;
  request.parameter = 0x8000;
  response = reply(request);
  response.subDevice = 7;
  CHECK(!rdm::matchesResponse(request, response));
  response.subDevice = 0;
  CHECK(rdm::matchesResponse(request, response));
}

void testQueuedRequestValidation() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  const uint8_t advisory[] = {2, 2};
  const uint8_t none = 0, reserved = 5, cleared = 0x12, invalid = 0xff;
  const struct InvalidRead {
    uint16_t subDevice;
    const uint8_t *data;
    size_t size;
  } invalidReads[] = {
    {37, advisory, 1}, {512, advisory, 1}, {513, advisory, 1},
    {0xffff, advisory, 1}, {0, nullptr, 0}, {0, nullptr, 1},
    {0, nullptr, 2}, {0, advisory, 0}, {0, advisory, 2},
    {0, advisory, 232}, {0, &none, 1}, {0, &reserved, 1},
    {0, &cleared, 1}, {0, &invalid, 1},
  };
  for (const auto &request : invalidReads) {
    CHECK(!controller.get(kDevice, rdm::pid::kQueuedMessage, request.subDevice,
                           Completion::completed, &completion,
                           request.data, request.size));
    CHECK(!controller.busy());
  }
  run(transport, controller);
  CHECK(completion.calls == 0 && transport.sent.empty());

  // Rejected calls leave every queue slot available. Valid selectors and
  // caller-supplied fields must reach the wire unchanged.
  uint8_t status = 1;
  transport.onRequest = [&](const rdm::Message &request) {
    CHECK(request.parameter == rdm::pid::kQueuedMessage);
    CHECK(request.subDevice == 0 && request.dataLength == 1);
    CHECK(request.data[0] == status);
    transport.inject(reply(request));
  };
  for (size_t i = 0; i < rdm::Controller::kQueueSize; ++i) {
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &status, 1));
  }
  CHECK(!controller.get(kDevice, rdm::pid::kQueuedMessage, 0, nullptr,
                         nullptr, &status, 1));
  run(transport, controller, 2000);
  CHECK(completion.calls == static_cast<int>(rdm::Controller::kQueueSize));
  for (status = 2; status <= 4; ++status) {
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &status, 1));
    run(transport, controller);
    CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  }

  // PID-specific validation must not restrict other GET parameters/subdevices.
  transport.onRequest = [&](const rdm::Message &request) {
    CHECK(request.parameter == 0x8000 && request.subDevice == 37);
    CHECK(request.dataLength == 2 && request.data[0] == 2 && request.data[1] == 2);
    transport.inject(reply(request));
  };
  CHECK(controller.get(kDevice, 0x8000, 37, Completion::completed,
                        &completion, advisory, sizeof(advisory)));
  run(transport, controller);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
}

void testDeferredSubdevices() {
  for (auto command : {rdm::CommandClass::kGet, rdm::CommandClass::kSet}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    int queuedRequests = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        CHECK(request.subDevice == 37 && request.commandClass == command);
        transport.inject(timerReply(request));
        return;
      }
      CHECK(request.commandClass == rdm::CommandClass::kGet);
      CHECK(request.subDevice == 0);
      CHECK(request.dataLength == 1 && request.data[0] == 2);
      CHECK(completion.calls == 0);
      auto response = reply(request);
      response.parameter = 0x8000;
      response.commandClass = static_cast<rdm::CommandClass>(
          static_cast<uint8_t>(command) + 1);
      // A reply for a different subdevice must not complete this request.
      response.subDevice = ++queuedRequests == 1 ? 38 : 37;
      response.messageCount = queuedRequests == 1 ? 1 : 0;
      response.dataLength = 1;
      response.data[0] = queuedRequests == 1 ? 0xee : 42;
      transport.inject(response);
    };
    if (command == rdm::CommandClass::kGet) {
      CHECK(controller.get(kDevice, 0x8000, 37,
                            Completion::completed, &completion));
    } else {
      CHECK(controller.set(kDevice, 0x8000, 37, nullptr, 0,
                            Completion::completed, &completion));
    }
    run(transport, controller, 2000);
    CHECK(queuedRequests == 2 && completion.calls == 1);
    CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
    CHECK(completion.result.response.subDevice == 37);
    CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
  }
}

void testUnrelatedQueuedResponses() {
  enum class Entry { kGet, kSet, kStatus, kEmptyStatus, kNack, kTimer, kOverflow };
  for (auto entry : {Entry::kGet, Entry::kSet, Entry::kStatus,
                     Entry::kEmptyStatus, Entry::kNack, Entry::kTimer,
                     Entry::kOverflow}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    QueuedNotifications notifications;
    controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
    int queuedRequests = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        transport.inject(timerReply(request));
        return;
      }
      CHECK(request.subDevice == 0 && completion.calls == 0);
      CHECK(request.transaction == queuedRequests + 1);
      auto response = reply(request);
      response.parameter = 0x8000;
      response.dataLength = 1;
      response.data[0] = 42;
      if (++queuedRequests == 1) {
        response.messageCount = 1;
        response.parameter = 0x8001;
        response.data[0] = 0xee;
        switch (entry) {
          case Entry::kGet:
            break;
          case Entry::kSet:
            response.parameter = 0x8000;
            response.commandClass = rdm::CommandClass::kSetResponse;
            break;
          case Entry::kStatus:
          case Entry::kEmptyStatus:
            response.parameter = rdm::pid::kStatusMessages;
            response.dataLength = entry == Entry::kStatus ? 9 : 0;
            response.messageCount = 0;
            break;
          case Entry::kNack:
          case Entry::kTimer:
          case Entry::kOverflow:
            response.portOrResponseType = static_cast<uint8_t>(
                entry == Entry::kNack ? rdm::ResponseType::kNackReason :
                (entry == Entry::kTimer ? rdm::ResponseType::kAckTimer :
                                         rdm::ResponseType::kAckOverflow));
            response.dataLength = 2;
            rdm::write16(response.data, 1);
            break;
        }
      }
      transport.inject(response);
    };
    CHECK(controller.get(kDevice, 0x8000, 0,
                          Completion::completed, &completion));
    run(transport, controller, 4000);
    CHECK(queuedRequests == 2 && transport.sent.size() == 3);
    const bool status = entry == Entry::kStatus || entry == Entry::kEmptyStatus;
    CHECK(transport.sentAt[2] - transport.sentAt[1] >= (status ? 100000 : 3000));
    CHECK(completion.calls == 1);
    CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
    CHECK(completion.result.response.parameter == 0x8000);
    CHECK(completion.result.response.commandClass == rdm::CommandClass::kGetResponse);
    CHECK(completion.result.nackReason == 0);
    CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
    CHECK(notifications.messages.size() == (entry == Entry::kEmptyStatus ? 0 : 1));
    if (!notifications.messages.empty()) {
      CHECK(!notifications.replays[0]);
      CHECK(notifications.messages[0].source == kDevice);
    }
  }

  // An explicit queue read returns the queued reply, including its subdevice.
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  transport.onRequest = [&](const rdm::Message &request) {
    auto response = reply(request);
    response.parameter = 0x8001;
    response.commandClass = rdm::CommandClass::kSetResponse;
    response.subDevice = 512;
    transport.inject(response);
  };
  const uint8_t status = 2;
  CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                        Completion::completed, &completion, &status, 1));
  run(transport, controller);
  CHECK(completion.calls == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.response.subDevice == 512);
}

void testQueuedNotifications() {
  for (bool registered : {false, true}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    QueuedNotifications notifications;
    std::vector<rdm::Message> expected;
    if (registered) {
      controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
    }
    int reads = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        transport.inject(timerReply(request));
        return;
      }
      auto response = reply(request);
      response.parameter = 0x8000;
      response.dataLength = 1;
      response.data[0] = 42;
      if (++reads == 1) {
        response.parameter = 0x8001;
        response.subDevice = 7;
        response.data[0] = 0xee;
      } else if (reads == 2) {
        response.parameter = 0x8002;
        response.commandClass = rdm::CommandClass::kSetResponse;
        response.dataLength = 0;  // A zero-length SET ACK is meaningful.
      } else if (reads == 3 || reads == 4) {
        response.parameter = rdm::pid::kStatusMessages;
        response.dataLength = reads == 3 ? 9 : 0;
        std::fill_n(response.data, response.dataLength, 0);
        if (reads == 3) { response.data[2] = 3; }  // Warning status record.
      }
      response.messageCount = reads < 4 ? 1 : 0;
      if (reads <= 3) { expected.push_back(response); }
      transport.inject(response);
    };
    CHECK(controller.get(kDevice, 0x8000, 0,
                          Completion::completed, &completion));
    run(transport, controller, 4000);
    CHECK(reads == 5 && completion.calls == 1);
    CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
    CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
    CHECK(completion.result.nackReason == 0 && !completion.result.queuedReplay);
    CHECK(notifications.messages.size() == (registered ? 3 : 0));
    for (size_t i = 0; i < notifications.messages.size(); ++i) {
      uint8_t actualPacket[rdm::kMaxPacketSize], expectedPacket[rdm::kMaxPacketSize];
      const size_t size = rdm::encode(expected[i], expectedPacket, sizeof(expectedPacket));
      CHECK(rdm::encode(notifications.messages[i], actualPacket, sizeof(actualPacket)) == size);
      CHECK(std::equal(expectedPacket, expectedPacket + size, actualPacket));
      CHECK(!notifications.replays[i]);
    }

    // An explicit queue read owns its result and must not also notify.
    const uint8_t status = 2;
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &status, 1));
    run(transport, controller);
    CHECK(reads == 6 && completion.calls == 2);
    CHECK(notifications.messages.size() == (registered ? 3 : 0));
  }
}

void testQueuedNotificationReentrancy() {
  enum class Action { kClear, kReplace, kCancel };
  for (auto action : {Action::kClear, Action::kReplace, Action::kCancel}) {
    const bool cancel = action == Action::kCancel;
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion active, next;
    QueuedNotifications replacement;
    struct Context {
      rdm::Controller *controller;
      FakeTransport *transport;
      Completion *active;
      Completion *next;
      QueuedNotifications *replacement;
      bool cancel;
      int notifications;
    } context{&controller, &transport, &active, &next,
              action == Action::kReplace ? &replacement : nullptr, cancel, 0};
    controller.setQueuedMessageCallback(
        [](const rdm::Message &message, bool replay, void *data) {
          auto &context = *static_cast<Context *>(data);
          CHECK(message.parameter == 0x8001 && !replay);
          ++context.notifications;
          if (context.cancel) { context.controller->cancel(context.active); }
          CHECK(context.controller->get(kDevice, 0x8002, 0,
                                         Completion::completed, context.next));
          context.controller->setQueuedMessageCallback(
              context.replacement != nullptr ? QueuedNotifications::received : nullptr,
              context.replacement);
          const size_t sent = context.transport->sent.size();
          context.controller->poll();
          CHECK(context.transport->sent.size() == sent);
          CHECK(context.active->calls == (context.cancel ? 1 : 0));
        }, &context);
    int reads = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter == 0x8000) {
        transport.inject(timerReply(request));
        return;
      }
      auto response = reply(request);
      response.dataLength = 1;
      response.data[0] = 99;
      if (request.parameter == rdm::pid::kQueuedMessage) {
        ++reads;
        response.parameter = reads == 1 ? 0x8001 : (reads == 2 ? 0x8003 : 0x8000);
        response.messageCount = reads < 3 ? 1 : 0;
        response.data[0] = 42;
      }
      transport.inject(response);
    };
    CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &active));
    run(transport, controller, 4000);
    CHECK(context.notifications == 1 && reads == (cancel ? 1 : 3));
    CHECK(active.calls == 1 && next.calls == 1);
    CHECK(active.result.status == (cancel ? rdm::Controller::Status::kCancelled :
                                           rdm::Controller::Status::kSuccess));
    CHECK(active.result.dataLength == (cancel ? 0 : 1));
    CHECK(next.result.status == rdm::Controller::Status::kSuccess);
    CHECK(next.result.dataLength == 1 && next.result.data[0] == 99);
    CHECK(replacement.messages.size() == (action == Action::kReplace ? 1 : 0));
    if (!replacement.messages.empty()) {
      CHECK(replacement.messages[0].parameter == 0x8003 && !replacement.replays[0]);
    }
  }
}

void testQueuedNotificationBounds() {
  for (bool deadline : {false, true}) {
    FakeTransport transport;
    transport.time = 0xfffff000;
    rdm::Controller controller(transport, kController);
    Completion completion;
    struct Context {
      FakeTransport *transport;
      bool deadline;
      int calls;
    } context{&transport, deadline, 0};
    controller.setQueuedMessageCallback(
        [](const rdm::Message &message, bool replay, void *data) {
          auto &context = *static_cast<Context *>(data);
          CHECK(message.parameter == 0x8001 && !replay);
          ++context.calls;
          if (context.deadline) { context.transport->advance(30000000); }
        }, &context);
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        transport.inject(timerReply(request));
      } else {
        auto response = reply(request);
        response.parameter = 0x8001;
        response.messageCount = 255;
        transport.inject(response);
      }
    };
    CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
    run(transport, controller, 10000);
    CHECK(completion.calls == 1 && !controller.busy());
    CHECK(context.calls == (deadline ? 1 : 64));
    CHECK(transport.sent.size() == (deadline ? 2 : 65));
    CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
    CHECK(completion.result.dataLength == 0 && !completion.result.queuedReplay);
  }
}

void testQueuedNotificationValidation() {
  enum class Invalid { kChecksum, kSource, kTransaction, kStatusLength,
                       kStatusSubdevice, kStatusClass, kTimer, kNack, kOverflow };
  for (auto invalid : {Invalid::kChecksum, Invalid::kSource, Invalid::kTransaction,
                        Invalid::kStatusLength, Invalid::kStatusSubdevice,
                        Invalid::kStatusClass, Invalid::kTimer, Invalid::kNack,
                        Invalid::kOverflow}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    QueuedNotifications notifications;
    controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        transport.inject(timerReply(request));
        return;
      }
      auto response = reply(request);
      response.parameter = 0x8001;
      switch (invalid) {
        case Invalid::kChecksum:
          break;
        case Invalid::kSource:
          response.source = kController;
          break;
        case Invalid::kTransaction:
          ++response.transaction;
          break;
        case Invalid::kStatusLength:
        case Invalid::kStatusSubdevice:
        case Invalid::kStatusClass:
          response.parameter = rdm::pid::kStatusMessages;
          response.dataLength = invalid == Invalid::kStatusLength ? 8 : 9;
          if (invalid == Invalid::kStatusSubdevice) { response.subDevice = 7; }
          if (invalid == Invalid::kStatusClass) {
            response.commandClass = rdm::CommandClass::kSetResponse;
          }
          break;
        case Invalid::kTimer:
        case Invalid::kNack:
          response.portOrResponseType = invalid == Invalid::kTimer ? 1 : 2;
          response.dataLength = 1;
          break;
        case Invalid::kOverflow:
          response.portOrResponseType = 3;  // Empty overflow payload.
          break;
      }
      transport.inject(response);
      if (invalid == Invalid::kChecksum) { transport.corruptReply(); }
    };
    CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
    run(transport, controller, 3000);
    CHECK(completion.calls == 1 && transport.sent.size() == 4);
    CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
    CHECK(completion.result.dataLength == 0 && notifications.messages.empty());
  }
}

void testQueuedResponseLimits() {
  for (bool empty : {false, true}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        transport.inject(timerReply(request));
      } else {
        auto response = reply(request);
        response.parameter = empty ? rdm::pid::kStatusMessages : 0x8001;
        response.messageCount = empty ? 0 : 255;
        transport.inject(response);
      }
    };
    CHECK(controller.get(kDevice, 0x8000, 0,
                          Completion::completed, &completion));
    run(transport, controller, 100000);
    CHECK(completion.calls == 1 && !controller.busy());
    CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
    CHECK(completion.result.dataLength == 0);
    CHECK(transport.sent.size() == 65);  // Original request plus 64 queue reads.
  }

  // Repeated timer estimates must share the original 30-second deadline,
  // including across micros() rollover, rather than restarting it each poll.
  FakeTransport transport;
  transport.time = 0xfff00000;
  rdm::Controller controller(transport, kController);
  Completion completion;
  const uint32_t started = transport.time;
  transport.onRequest = [&](const rdm::Message &request) {
    transport.inject(timerReply(request, 100));
  };
  CHECK(controller.get(kDevice, 0x8000, 0,
                        Completion::completed, &completion));
  for (size_t i = 0; i < 310000 && controller.busy(); ++i) {
    run(transport, controller, 1);
  }
  CHECK(completion.calls == 1 && !controller.busy());
  CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
  CHECK(transport.time - started <= 30000000);
  CHECK(transport.sent.size() == 3);

  // A long estimate must be rejected before converting tenths to uint32_t
  // microseconds; 42950 tenths would otherwise wrap to only 32704us.
  completion = Completion{};
  transport.sent.clear();
  transport.onRequest = [&](const rdm::Message &request) {
    transport.inject(timerReply(request, 42950));
  };
  CHECK(controller.get(kDevice, 0x8000, 0,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.calls == 1 && transport.sent.size() == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
}

void testQueuedResponseFailures() {
  // Silence, bad correlation and malformed control payloads are failures,
  // whereas a valid NACK of the deferred operation is returned to the caller.
  enum class Failure {
    kSilence, kTransaction, kSource, kBadTimer, kBadNack, kNack, kQueueNack
  };
  for (auto failure : {Failure::kSilence, Failure::kTransaction, Failure::kSource,
                       Failure::kBadTimer, Failure::kBadNack, Failure::kNack,
                       Failure::kQueueNack}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    transport.onRequest = [&](const rdm::Message &request) {
      if (request.parameter != rdm::pid::kQueuedMessage) {
        transport.inject(timerReply(request));
        return;
      }
      if (failure == Failure::kSilence) {
        return;
      }
      auto response = reply(request);
      response.parameter = 0x8000;
      if (failure == Failure::kTransaction) {
        response.transaction++;
      } else if (failure == Failure::kSource) {
        response.source = kController;
      } else if (failure == Failure::kBadTimer || failure == Failure::kBadNack) {
        response.parameter = 0x8001;  // Malformed unrelated messages still fail.
        response.portOrResponseType = static_cast<uint8_t>(
            failure == Failure::kBadTimer ? rdm::ResponseType::kAckTimer :
                                           rdm::ResponseType::kNackReason);
        response.dataLength = 1;
      } else {
        response.portOrResponseType = 2;
        response.dataLength = 2;
        rdm::write16(response.data, 9);
        if (failure == Failure::kQueueNack) {
          response.parameter = rdm::pid::kQueuedMessage;  // Queue read rejected.
        }
      }
      transport.inject(response);
    };
    CHECK(controller.get(kDevice, 0x8000, 0,
                          Completion::completed, &completion));
    run(transport, controller, 2000);
    const bool nack = failure == Failure::kNack || failure == Failure::kQueueNack;
    CHECK(completion.calls == 1 && transport.sent.size() == (nack ? 2 : 4));
    const auto expected = failure == Failure::kSilence ?
        rdm::Controller::Status::kTimeout : (nack ?
        rdm::Controller::Status::kNack : rdm::Controller::Status::kInvalidResponse);
    CHECK(completion.result.status == expected);
    if (nack) {
      CHECK(completion.result.nackReason == 9);
    }
  }
}

void testQueuedResponseCancellation() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  int queuedRequests = 0;
  transport.onRequest = [&](const rdm::Message &request) {
    if (request.parameter != rdm::pid::kQueuedMessage) {
      transport.inject(timerReply(request));
    } else {
      ++queuedRequests;
      auto response = reply(request);
      response.parameter = rdm::pid::kStatusMessages;
      transport.inject(response);
    }
  };
  CHECK(controller.get(kDevice, 0x8000, 0,
                        Completion::completed, &completion));
  run(transport, controller, 200);  // Empty status received; next poll pending.
  CHECK(queuedRequests == 1 && completion.calls == 0 && controller.busy());
  controller.cancel(&completion);
  run(transport, controller, 3000);
  CHECK(completion.calls == 1 && !controller.busy());
  CHECK(completion.result.status == rdm::Controller::Status::kCancelled);
  CHECK(queuedRequests == 1 && completion.result.dataLength == 0);
}

void testQueuedRecovery() {
  enum class Operation { kExplicitQueue, kDeferredGet, kDeferredSet };
  for (auto operation : {Operation::kExplicitQueue, Operation::kDeferredGet,
                         Operation::kDeferredSet}) {
    for (bool corrupt : {false, true}) {
      FakeTransport transport;
      rdm::Controller controller(transport, kController);
      Completion completion;
      int operations = 0, advances = 0, replays = 0;
      rdm::Message cached;
      transport.onRequest = [&](const rdm::Message &request) {
        if (request.parameter != rdm::pid::kQueuedMessage) {
          ++operations;
          transport.inject(timerReply(request));
          return;
        }
        CHECK(request.subDevice == 0 && request.dataLength == 1);
        if (request.data[0] == 1) {
          ++replays;
          CHECK(advances == 1);
          auto response = cached;
          response.transaction = request.transaction;
          transport.inject(response);
          return;
        }
        CHECK(request.data[0] == 2);
        ++advances;
        cached = reply(request);
        cached.parameter = advances == 1 ? 0x8000 : 0x8001;
        cached.subDevice = 37;
        cached.commandClass = operation == Operation::kDeferredSet ?
            rdm::CommandClass::kSetResponse : rdm::CommandClass::kGetResponse;
        cached.dataLength = 1;
        cached.data[0] = advances == 1 ? 42 : 99;
        if (advances == 1 && !corrupt) {
          return;  // The responder consumed A, but its reply was lost.
        }
        transport.inject(cached);
        if (advances == 1) {
          transport.corruptReply();
        }
      };
      const uint8_t status = 2;
      if (operation == Operation::kExplicitQueue) {
        CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                              Completion::completed, &completion, &status, 1));
      } else if (operation == Operation::kDeferredGet) {
        CHECK(controller.get(kDevice, 0x8000, 37,
                              Completion::completed, &completion));
      } else {
        CHECK(controller.set(kDevice, 0x8000, 37, nullptr, 0,
                              Completion::completed, &completion));
      }
      run(transport, controller, 3000);
      CHECK(completion.calls == 1 && advances == 1 && replays == 1);
      CHECK(operations == (operation == Operation::kExplicitQueue ? 0 : 1));
      // Recovery supplies the snapshot, but cannot prove its freshness.
      CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
      CHECK(completion.result.queuedReplay);
      CHECK(completion.result.response.parameter == 0x8000);
      CHECK(completion.result.response.subDevice == 37);
      CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);

      CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                            Completion::completed, &completion, &status, 1));
      run(transport, controller);
      CHECK(completion.calls == 2 && advances == 2 && replays == 1);
      CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
      CHECK(!completion.result.queuedReplay);
      CHECK(completion.result.response.parameter == 0x8001);
      CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 99);
    }
  }
}

void testQueuedRecoveryCache() {
  enum class Cache { kEmpty, kSameOperation, kOtherOperation };
  for (auto cache : {Cache::kEmpty, Cache::kSameOperation, Cache::kOtherOperation}) {
    for (bool deferred : {false, true}) {
      FakeTransport transport;
      rdm::Controller controller(transport, kController);
      Completion completion;
      QueuedNotifications notifications;
      controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
      int advances = 0, replays = 0, sets = 0;
      transport.onRequest = [&](const rdm::Message &request) {
        if (request.parameter != rdm::pid::kQueuedMessage) {
          ++sets;
          transport.inject(timerReply(request));
          return;
        }
        auto response = reply(request);
        response.parameter = 0x8000;
        response.commandClass = deferred ? rdm::CommandClass::kSetResponse :
                                          rdm::CommandClass::kGetResponse;
        response.dataLength = 1;
        response.data[0] = 42;
        if (request.data[0] != 1) {
          if (++advances == 1) {
            return;  // The advancing request itself did not reach the device.
          }
        } else {
          ++replays;
          response.data[0] = 7;  // Cached data from an earlier operation.
          if (cache == Cache::kEmpty) {
            response.parameter = rdm::pid::kStatusMessages;
            response.commandClass = rdm::CommandClass::kGetResponse;
            response.dataLength = 0;
          } else if (cache == Cache::kOtherOperation) {
            response.parameter = 0x8001;
          }
        }
        transport.inject(response);
      };
      const uint8_t status = 2;
      if (deferred) {
        CHECK(controller.set(kDevice, 0x8000, 0, nullptr, 0,
                              Completion::completed, &completion));
      } else {
        CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                              Completion::completed, &completion, &status, 1));
      }
      run(transport, controller, 4000);
      CHECK(completion.calls == 1 && replays == 1);
      CHECK(sets == (deferred ? 1 : 0));
      CHECK(notifications.messages.size() ==
            (deferred && cache == Cache::kOtherOperation ? 1 : 0));
      if (!notifications.messages.empty()) { CHECK(notifications.replays[0]); }
      if (deferred && cache != Cache::kSameOperation) {
        CHECK(advances == 2);
        CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
        CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
      } else if (cache == Cache::kEmpty) {
        CHECK(advances == 1);
        CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
        CHECK(completion.result.queuedReplay);
        CHECK(completion.result.response.parameter == rdm::pid::kStatusMessages);
        CHECK(completion.result.dataLength == 0);
      } else {
        CHECK(advances == 1);
        CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
        CHECK(completion.result.queuedReplay);
        CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 7);
      }
    }
  }
}

void testQueuedRecoveryBounds() {
  for (bool corrupt : {false, true}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    int advances = 0, replays = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      CHECK(request.parameter == rdm::pid::kQueuedMessage);
      if (request.data[0] == 1) {
        ++replays;
      } else {
        ++advances;
      }
      if (corrupt) {
        transport.inject(reply(request));
        transport.corruptReply();
      }
    };
    const uint8_t status = 2;
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &status, 1));
    run(transport, controller, 3000);
    CHECK(advances == 1 && replays == 2 && completion.calls == 1);
    CHECK(completion.result.status == (corrupt ?
        rdm::Controller::Status::kInvalidResponse : rdm::Controller::Status::kTimeout));
  }

  for (bool cancel : {false, true}) {
    FakeTransport transport;
    transport.time = 0xfffff000;
    rdm::Controller controller(transport, kController);
    Completion completion;
    const uint8_t status = 2;
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &status, 1));
    run(transport, controller, 90);  // First replay is in flight.
    CHECK(transport.sent.size() == 2 && completion.calls == 0);
    if (cancel) {
      controller.cancel(&completion);
    } else {
      transport.advance(30000000);
    }
    run(transport, controller, 3000);
    CHECK(completion.calls == 1 && transport.sent.size() == 2);
    CHECK(completion.result.status == (cancel ?
        rdm::Controller::Status::kCancelled : rdm::Controller::Status::kTimeout));
  }

  // Losing the first replay still permits one more cached read, never another
  // advancing read. The second recovery response must be delivered once.
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  int requests = 0;
  transport.onRequest = [&](const rdm::Message &request) {
    CHECK(request.data[0] == (++requests == 1 ? 2 : 1));
    if (requests == 3) {
      auto response = reply(request);
      response.parameter = 0x8000;
      response.dataLength = 1;
      response.data[0] = 42;
      transport.inject(response);
    }
  };
  const uint8_t status = 2;
  CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                        Completion::completed, &completion, &status, 1));
  run(transport, controller, 3000);
  CHECK(completion.calls == 1 && requests == 3);
  CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
  CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);

  // A lost original SET has no ACK_TIMER to follow. It must not be retried or
  // guessed from a cached queue response.
  completion = Completion{};
  requests = 0;
  transport.onRequest = [&](const rdm::Message &request) {
    CHECK(request.commandClass == rdm::CommandClass::kSet);
    ++requests;
  };
  CHECK(controller.set(kDevice, 0x8000, 0, nullptr, 0,
                        Completion::completed, &completion));
  run(transport, controller);
  CHECK(completion.calls == 1 && requests == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
}

void testQueuedRecoveryLimits() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  QueuedNotifications notifications;
  controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
  int advances = 0, replays = 0;
  transport.onRequest = [&](const rdm::Message &request) {
    if (request.parameter != rdm::pid::kQueuedMessage) {
      transport.inject(timerReply(request));
    } else if (request.data[0] != 1) {
      ++advances;  // Every advancing read loses its reply.
    } else {
      ++replays;
      auto response = reply(request);
      response.parameter = 0x8001;  // Recovered entry belongs to another PID.
      response.messageCount = 255;
      transport.inject(response);
    }
  };
  CHECK(controller.get(kDevice, 0x8000, 0,
                        Completion::completed, &completion));
  run(transport, controller, 10000);
  CHECK(completion.calls == 1 && !controller.busy());
  CHECK(advances == 32 && replays == 32 && transport.sent.size() == 65);
  CHECK(completion.result.status == rdm::Controller::Status::kTimeout);
  CHECK(!completion.result.queuedReplay && completion.result.dataLength == 0);
  CHECK(notifications.messages.size() == 32);
  CHECK(std::all_of(notifications.replays.begin(), notifications.replays.end(),
                     [](bool replay) { return replay; }));
}

void testQueuedRecoveryResponder() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  rdm::Responder responder(deviceInfo());
  Completion completion;
  int handlers = 0, advances = 0, replays = 0;
  CHECK(responder.addHandler(0x8000, false, true,
      [](const rdm::Message &, rdm::Message *response, void *context) {
        ++*static_cast<int *>(context);
        response->dataLength = 1;
        response->data[0] = 42;
      }, &handlers));
  CHECK(responder.begin());
  transport.onRequest = [&](const rdm::Message &request) {
    uint8_t incoming[rdm::kMaxPacketSize], outgoing[rdm::kMaxPacketSize];
    const size_t requestSize = rdm::encode(request, incoming, sizeof(incoming));
    bool withBreak = true;
    const size_t size = responder.process(incoming, requestSize, outgoing,
                                          sizeof(outgoing), &withBreak);
    CHECK(size > 0 && withBreak);
    if (request.parameter == rdm::pid::kQueuedMessage) {
      if (request.data[0] == 1) {
        ++replays;
      } else {
        ++advances;
        return;  // Real responder has cached the entry, but it is lost on wire.
      }
    }
    rdm::Message response;
    CHECK(rdm::decode(outgoing, size, &response));
    transport.inject(response);
  };
  CHECK(controller.set(kDevice, 0x8000, 0, nullptr, 0,
                        Completion::completed, &completion));
  run(transport, controller, 3000, &responder);
  CHECK(handlers == 1 && advances == 1 && replays == 1 && completion.calls == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
  CHECK(completion.result.response.commandClass == rdm::CommandClass::kSetResponse);
  CHECK(completion.result.queuedReplay);
  CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
}

void testQueuedRecoveryResponseTypes() {
  for (auto type : {rdm::ResponseType::kNackReason, rdm::ResponseType::kAckOverflow}) {
    for (bool deferred : {false, true}) {
      FakeTransport transport;
      rdm::Controller controller(transport, kController);
      Completion completion;
      int reads = 0;
      transport.onRequest = [&](const rdm::Message &request) {
        if (request.parameter != rdm::pid::kQueuedMessage) {
          transport.inject(timerReply(request));
          return;
        }
        if (++reads == 1) { return; }
        CHECK(request.subDevice == 0 && request.data[0] == 1);
        auto response = reply(request);
        response.parameter = 0x8000;
        response.portOrResponseType = static_cast<uint8_t>(type);
        response.dataLength = 2;
        rdm::write16(response.data, 9);
        transport.inject(response);
      };
      const uint8_t status = 2;
      CHECK(controller.get(kDevice, deferred ? 0x8000 : rdm::pid::kQueuedMessage,
                            0, Completion::completed, &completion,
                            deferred ? nullptr : &status, deferred ? 0 : 1));
      run(transport, controller, 3000);
      CHECK(completion.calls == 1 && reads == 2);
      CHECK(completion.result.dataLength == 0);
      CHECK(completion.result.response.parameter == 0x8000);
      if (type == rdm::ResponseType::kNackReason) {
        CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
        CHECK(completion.result.queuedReplay && completion.result.nackReason == 9);
      } else {
        CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
        CHECK(!completion.result.queuedReplay);
      }
    }
  }
}

void testQueuedTimerSelectors() {
  for (uint8_t selector = 1; selector <= 4; ++selector) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    int reads = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      CHECK(request.parameter == rdm::pid::kQueuedMessage);
      CHECK(request.subDevice == 0 && request.dataLength == 1);
      CHECK(request.data[0] == selector);
      if (++reads == 1) {
        transport.inject(timerReply(request));
      } else {
        auto response = reply(request);
        response.parameter = 0x8000;
        response.dataLength = 1;
        response.data[0] = 42;
        transport.inject(response);
      }
    };
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &selector, 1));
    run(transport, controller, 3000);
    CHECK(completion.calls == 1);
    if (selector == 1) {
      CHECK(reads == 1);
      CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
      CHECK(completion.result.response.portOrResponseType == 1);
    } else {
      CHECK(reads == 2);
      CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
      CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
    }
  }

  // A lost advancing request can leave an old timer in the replay cache.
  // A cached timer must never authorize a new advancing read or resend a SET.
  for (bool deferred : {false, true}) {
    for (bool unrelated : {false, true}) {
      FakeTransport transport;
      rdm::Controller controller(transport, kController);
      Completion completion;
      QueuedNotifications notifications;
      controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
      int reads = 0, sets = 0;
      transport.onRequest = [&](const rdm::Message &request) {
        if (request.parameter != rdm::pid::kQueuedMessage) {
          ++sets;
          transport.inject(timerReply(request));
          return;
        }
        if (++reads == 1) { return; }
        CHECK(reads == 2 && request.data[0] == 1 && request.subDevice == 0);
        auto response = timerReply(request, 1);
        if (unrelated) { response.parameter = 0x8001; }
        transport.inject(response);
      };
      const uint8_t selector = 4;
      if (deferred) {
        CHECK(controller.set(kDevice, 0x8000, 0, nullptr, 0,
                              Completion::completed, &completion));
      } else {
        CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                              Completion::completed, &completion, &selector, 1));
      }
      run(transport, controller, 4000);
      CHECK(completion.calls == 1 && reads == 2 && sets == (deferred ? 1 : 0));
      CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
      CHECK(completion.result.dataLength == 0);
      CHECK(notifications.messages.size() == (deferred && unrelated ? 1 : 0));
      if (!notifications.messages.empty()) { CHECK(notifications.replays[0]); }
    }
  }
}

void testEmptyQueuedReplay() {
  // The real responder emits identical empty status replies for a cached
  // empty entry and for an unavailable cache. Both must expose uncertainty.
  for (bool cached : {false, true}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    rdm::Responder responder(deviceInfo());
    CHECK(responder.begin());
    Completion completion;
    QueuedNotifications notifications;
    controller.setQueuedMessageCallback(QueuedNotifications::received, &notifications);
    int reads = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      CHECK(request.subDevice == 0 && request.dataLength == 1);
      ++reads;
      if (reads == 1 && !cached) { return; }  // Lost request: cache is unavailable.
      uint8_t incoming[rdm::kMaxPacketSize], outgoing[rdm::kMaxPacketSize];
      const size_t size = rdm::encode(request, incoming, sizeof(incoming));
      bool withBreak = true;
      const size_t responseSize = responder.process(incoming, size, outgoing,
                                                    sizeof(outgoing), &withBreak);
      CHECK(responseSize > 0 && withBreak);
      rdm::Message response;
      CHECK(rdm::decode(outgoing, responseSize, &response));
      CHECK(response.parameter == rdm::pid::kStatusMessages && response.dataLength == 0);
      if (reads == 1) { return; }  // Lost reply: empty entry is now cached.
      CHECK(request.data[0] == 1);
      transport.inject(response);
    };
    uint8_t selector = 2;
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &selector, 1));
    run(transport, controller, 3000);
    CHECK(completion.calls == 1 && reads == 2);
    CHECK(completion.result.status == rdm::Controller::Status::kUncertainResponse);
    CHECK(completion.result.queuedReplay && completion.result.dataLength == 0);
    CHECK(completion.result.response.parameter == rdm::pid::kStatusMessages);
    CHECK(completion.result.response.source == kDevice);
    CHECK(completion.result.response.destination == kController);
    CHECK(completion.result.response.portOrResponseType == 0);
    CHECK(notifications.messages.empty());

    // A timely intentional snapshot remains a successful snapshot read.
    selector = 1;
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &selector, 1));
    run(transport, controller);
    CHECK(completion.calls == 2 && reads == 3);
    CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
    CHECK(!completion.result.queuedReplay);
    CHECK(completion.result.response.parameter == rdm::pid::kStatusMessages);
    CHECK(completion.result.dataLength == 0 && notifications.messages.empty());
  }
}

void testExplicitQueuedOverflow() {
  enum class Change { kNone, kPID, kSubdevice, kClass, kSource };
  for (auto change : {Change::kNone, Change::kPID, Change::kSubdevice,
                      Change::kClass, Change::kSource}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    int requests = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      auto response = reply(request);
      response.parameter = 0x8000;
      response.dataLength = 1;
      response.data[0] = 42;
      if (++requests == 1) {
        response.portOrResponseType = 3;
      } else {
        if (change == Change::kPID) { response.parameter++; }
        if (change == Change::kSubdevice) { response.subDevice++; }
        if (change == Change::kClass) {
          response.commandClass = rdm::CommandClass::kSetResponse;
        }
        if (change == Change::kSource) { response.source = kController; }
      }
      transport.inject(response);
    };
    const uint8_t status = 2;
    CHECK(controller.get(kDevice, rdm::pid::kQueuedMessage, 0,
                          Completion::completed, &completion, &status, 1));
    run(transport, controller);
    CHECK(completion.calls == 1);
    CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
    CHECK(completion.result.dataLength == 0 && requests == 1);
    CHECK(completion.result.response.parameter == 0x8000);
  }
}

void testDeferredOverflow() {
  enum class Ending { kAck, kPID, kSubdevice, kClass, kSource, kTimer, kEmptyOverflow,
                      kBufferFull, kCancel, kLimit };
  for (auto ending : {Ending::kAck, Ending::kPID, Ending::kSubdevice,
                      Ending::kClass, Ending::kSource, Ending::kTimer, Ending::kEmptyOverflow,
                      Ending::kBufferFull, Ending::kCancel, Ending::kLimit}) {
    FakeTransport transport;
    rdm::Controller controller(transport, kController);
    Completion completion;
    int requests = 0;
    transport.onRequest = [&](const rdm::Message &request) {
      if (++requests == 1) {
        transport.inject(timerReply(request));
        return;
      }
      auto response = reply(request);
      if (requests == 2) {
        CHECK(request.parameter == rdm::pid::kQueuedMessage && request.subDevice == 0);
        response.parameter = 0x8000;
        response.subDevice = 37;
      } else {
        CHECK(request.parameter == 0x8000 && request.subDevice == 37);
        CHECK(request.dataLength == 1 && request.data[0] == 9);
      }
      response.dataLength = 1;
      response.data[0] = requests;
      if (requests == 2 || ending == Ending::kBufferFull || ending == Ending::kLimit) {
        response.portOrResponseType = 3;
        if (ending == Ending::kBufferFull) { response.dataLength = 231; }
      } else {
        if (ending == Ending::kPID) { response.parameter++; }
        if (ending == Ending::kSubdevice) { response.subDevice++; }
        if (ending == Ending::kClass) {
          response.commandClass = rdm::CommandClass::kSetResponse;
        }
        if (ending == Ending::kSource) { response.source = kController; }
        if (ending == Ending::kTimer) { response = timerReply(request); }
        if (ending == Ending::kEmptyOverflow) {
          response.portOrResponseType = 3;
          response.dataLength = 0;
        }
      }
      transport.inject(response);
    };
    const uint8_t selector = 9;
    CHECK(controller.get(kDevice, 0x8000, 37,
                          Completion::completed, &completion, &selector, 1));
    if (ending == Ending::kCancel) {
      run(transport, controller, 110);  // First fragment received; next GET pending.
      controller.cancel(&completion);
    }
    run(transport, controller, 10000);
    CHECK(completion.calls == 1 && !controller.busy());
    if (ending == Ending::kAck) {
      CHECK(completion.result.status == rdm::Controller::Status::kSuccess);
      CHECK(completion.result.dataLength == 2);
      CHECK(completion.result.data[0] == 2 && completion.result.data[1] == 3);
    } else if (ending == Ending::kBufferFull) {
      CHECK(completion.result.status == rdm::Controller::Status::kBufferFull);
    } else if (ending == Ending::kCancel) {
      CHECK(completion.result.status == rdm::Controller::Status::kCancelled);
    } else {
      CHECK(completion.result.status == rdm::Controller::Status::kInvalidResponse);
      CHECK(completion.result.dataLength == (ending == Ending::kLimit ? 64 : 1));
    }
  }
}

void testQueueAndCancellation() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion first, second;
  for (size_t i = 0; i < rdm::Controller::kQueueSize; ++i) {
    CHECK(controller.get(kDevice, 1, 0, Completion::completed,
                          i % 2 == 0 ? &first : &second));
  }
  CHECK(!controller.get(kDevice, 1, 0, nullptr));
  controller.cancel(&first);
  CHECK(first.calls == 2 && first.result.status == rdm::Controller::Status::kCancelled);
  run(transport, controller, 2000);
  CHECK(second.calls == 2 && transport.sent.size() == 6);
  CHECK(controller.get(kDevice, 1, 0, Completion::completed, &first));
  run(transport, controller, 1);
  CHECK(transport.transmitting());
  controller.cancel(&first);
  CHECK(controller.get(kDevice, 2, 0, Completion::completed, &second));
  const size_t count = transport.sent.size();
  run(transport, controller, 1000);
  CHECK(transport.sentAt[count] - transport.sentAt[count - 1] >=
        26*44 + 192 + 3000 + 35000);
}

void testDMXScheduling() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  Completion completion;
  uint8_t dmx[513]{};
  CHECK(controller.setDMX(dmx, sizeof(dmx)));
  transport.onRequest = [&](const rdm::Message &request) {
    auto response = reply(request);
    if (request.parameter == rdm::pid::kQueuedMessage) {
      response.parameter = 0x8000;
      response.dataLength = 1;
      response.data[0] = 42;
    } else {
      response.portOrResponseType = 1;
      response.dataLength = 2;
      rdm::write16(response.data, 1);
    }
    transport.inject(response);
  };
  CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
  run(transport, controller, 2000);
  size_t dmxCount = std::count_if(transport.sent.begin(), transport.sent.end(),
      [](const std::vector<uint8_t> &packet) { return packet[0] == 0; });
  CHECK(dmxCount >= 5);
  CHECK(completion.calls == 1 &&
        completion.result.status == rdm::Controller::Status::kSuccess);
  CHECK(completion.result.dataLength == 1 && completion.result.data[0] == 42);
  controller.cancel(&completion);
  CHECK(completion.calls == 1);
}

void testDiscovery() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  rdm::Discovery discovery(controller);
  rdm::Responder a(deviceInfo(rdm::UID(0x1234, 1)));
  rdm::Responder b(deviceInfo(rdm::UID(0x1234, 2)));
  rdm::Responder c(deviceInfo(rdm::UID(0x789a, 0x10000000)));
  CHECK(a.begin() && b.begin() && c.begin());
  transport.devices = {&a, &b, &c};
  rdm::UID devices[8];
  struct DiscoveryResult {
    int calls = 0;
    rdm::Discovery::Status status = rdm::Discovery::Status::kIncomplete;
    size_t count = 0;
  } result;
  CHECK(discovery.start(devices, 8, nullptr,
      [](rdm::Discovery::Status status, size_t count, void *context) {
        auto *result = static_cast<DiscoveryResult *>(context);
        ++result->calls;
        result->status = status;
        result->count = count;
      }, &result));
  for (size_t i = 0; i < 100000 && discovery.busy(); ++i) {
    transport.advance(500);
    controller.poll();
    discovery.poll();
  }
  CHECK(!discovery.busy() && result.calls == 1);
  CHECK(result.status == rdm::Discovery::Status::kComplete && result.count == 3);
  CHECK(std::find(devices, devices + 3, rdm::UID(0x1234, 1)) != devices + 3);
  CHECK(discovery.start(devices, 8, nullptr, nullptr, nullptr, 1));
  for (size_t i = 0; i < 1000 && discovery.busy(); ++i) {
    transport.advance();
    controller.poll();
    discovery.poll();
  }
  CHECK(!discovery.busy());
  CHECK(discovery.start(devices, 8, nullptr, nullptr));
  discovery.poll();
  discovery.cancel();
  CHECK(!discovery.busy());
}

bool testDirection = false;
void directionChanged(bool transmit) { testDirection = transmit; }

void testPortTransmit() {
  using qindesign::teensydmx::Receiver;
  HardwareSerial serial;
  rdm::TeensyPort port(serial);
  testMicros = 0;
  CHECK(!port.begin(nullptr));
  CHECK(port.begin(directionChanged));
  auto &timer = Receiver::timer(port);
  auto &uart = Receiver::handler(port);
  uint8_t packet[] = {0xcc, 1, 24};
  CHECK(port.send(packet, sizeof(packet), true));
  CHECK(port.transmitting() && testDirection && !uart.receiving);
  CHECK(!uart.invert && uart.writes == 0 && timer.period == 4);
  timer.fire();
  CHECK(uart.invert && timer.period == 176 && uart.writes == 0);
  timer.fire();
  CHECK(!uart.invert && timer.period == 12 && uart.writes == 0);
  timer.fire();
  CHECK(uart.writes == 1 && uart.data[0] == 0xcc);
  CHECK(port.transmitting() && timer.period == 1000000);
  CHECK(!port.send(packet, sizeof(packet), true));
  testMicros += 132;
  Receiver::complete(port);
  CHECK(!port.transmitting() && !testDirection && uart.receiving);
  CHECK(port.lastTransmitEnd() == testMicros);
  CHECK(port.send(packet, sizeof(packet), false));
  timer.fire();
  CHECK(uart.writes == 2 && !uart.invert);
  Receiver::complete(port);
  port.end();
  CHECK(!port.healthy() && !testDirection);
  CHECK(!port.send(packet, sizeof(packet), true));
  CHECK(port.begin(directionChanged));
  timer.available = false;
  CHECK(!port.send(packet, sizeof(packet), true));
  CHECK(!port.healthy() && !port.transmitting() && !testDirection);
  port.end();
  CHECK(!port.begin(directionChanged));
}

void testTransmitWatchdog() {
  using qindesign::teensydmx::Receiver;
  HardwareSerial serial;
  rdm::TeensyPort port(serial);
  testMicros = 0;
  CHECK(port.begin(directionChanged));
  rdm::Controller controller(port, kController);
  Completion completion;
  CHECK(controller.get(kDevice, rdm::pid::kDeviceInfo, 0,
                        Completion::completed, &completion));
  controller.poll();
  auto &timer = Receiver::timer(port);
  auto &uart = Receiver::handler(port);
  timer.fire();  // Driver settle
  timer.fire();  // BREAK
  timer.fire();  // MAB: data starts, but TC will never arrive.
  CHECK(uart.writes == 1 && uart.txInterrupts && !uart.receiving);
  CHECK(port.healthy() && port.transmitting() && testDirection);
  controller.poll();
  CHECK(completion.calls == 0);
  const uint32_t previousTransmitEnd = port.lastTransmitEnd();
  timer.fire();  // TX watchdog
  CHECK(!port.healthy() && !port.transmitting());
  CHECK(!testDirection && uart.receiving && !uart.invert);
  CHECK(uart.aborts == 1 && !uart.txInterrupts && !uart.transmitterEnabled);
  CHECK(uart.data.empty());
  controller.poll();
  CHECK(completion.calls == 1);
  CHECK(completion.result.status == rdm::Controller::Status::kTransportError);

  // A stale completion or another watchdog tick must not revive the port.
  testMicros += 100;
  Receiver::complete(port);
  timer.fire();
  controller.poll();
  CHECK(completion.calls == 1 && uart.aborts == 1);
  CHECK(port.lastTransmitEnd() == previousTransmitEnd);
  CHECK(!port.healthy() && !port.transmitting() && !testDirection);
  uint8_t packet[] = {0xcc, 1, 24};
  CHECK(!port.send(packet, sizeof(packet), false));

  // An explicit restart restores TX. Ignore any old completion during setup.
  port.end();
  CHECK(port.begin(directionChanged));
  CHECK(uart.transmitterEnabled && port.healthy());
  CHECK(port.send(packet, sizeof(packet), false));
  Receiver::complete(port);
  CHECK(port.transmitting() && testDirection);
  timer.fire();  // No BREAK: go directly to data.
  CHECK(uart.writes == 2);
  testMicros += sizeof(packet)*44;
  Receiver::complete(port);
  CHECK(port.healthy() && !port.transmitting() && !testDirection);
}

void primeDMXRefresh(FakeTransport &transport, rdm::Controller &controller,
                     uint32_t start) {
  // Give the scheduler a real previous refresh timestamp so DMX is overdue
  // even when the upcoming discovery window crosses micros() zero.
  transport.time = start - 30000;
  const uint8_t frame[] = {0, 128};
  CHECK(controller.setDMX(frame, sizeof(frame)));
  controller.poll();
  CHECK(transport.transmitting());
  transport.advance(1000);
  controller.poll();
  CHECK(!transport.transmitting());
  CHECK(controller.setDMX(nullptr, 0));
  transport.sent.clear();
  transport.sentAt.clear();
  transport.time = start;
}

void testContinuationBusGuard() {
  enum class Reply { kTimer, kOverflow, kUnrelated };
  for (auto replyType : {Reply::kTimer, Reply::kOverflow, Reply::kUnrelated}) {
    for (bool dmx : {false, true}) {
      for (bool delayed : {false, true}) {
        for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff000}}) {
          FakeTransport transport;
          transport.time = start;
          rdm::Controller controller(transport, kController);
          if (dmx) { primeDMXRefresh(transport, controller, start); }
          int requests = 0;
          const int target = replyType == Reply::kUnrelated ? 2 : 1;
          transport.onRequest = [&](const rdm::Message &request) {
            ++requests;
            if (replyType == Reply::kTimer ||
                (replyType == Reply::kUnrelated && requests == 1)) {
              transport.inject(timerReply(request, replyType == Reply::kTimer ? 1 : 0));
            } else {
              auto response = reply(request);
              response.parameter = replyType == Reply::kUnrelated ? 0x8001 : 0x8000;
              response.messageCount = 1;
              response.portOrResponseType = replyType == Reply::kOverflow ? 3 : 0;
              response.dataLength = 1;
              transport.inject(response);
            }
          };
          CHECK(controller.get(kDevice, 0x8000, 0, nullptr));
          for (int i = 0; i < 1000 && requests < target; ++i) {
            transport.advance();
            controller.poll();
          }
          CHECK(requests == target);
          const uint32_t responseEnd = transport.lastReceiveEnd();
          transport.time = responseEnd + (delayed ? 4000 : 0);
          controller.poll();  // Completed response schedules a continuation.
          const uint32_t processedAt = transport.time;
          const size_t before = transport.sent.size();
          const uint8_t frame[] = {0, 128};
          if (dmx) { CHECK(controller.setDMX(frame, sizeof(frame))); }
          if (!delayed) {
            transport.time = responseEnd + 2999;
            controller.poll();
            CHECK(transport.sent.size() == before);
            transport.advance(1);
          }
          for (int i = 0; i < 2000 && transport.sent.size() == before; ++i) {
            controller.poll();
            if (transport.sent.size() == before) { transport.advance(); }
          }
          CHECK(transport.sent.size() == before + 1);
          CHECK(transport.sentAt.back() - responseEnd >= 3000);
          CHECK((transport.sent.back()[0] == 0) == dmx);
          if (dmx) {
            // The bus guard does not reserve the whole 100ms ACK_TIMER delay.
            CHECK(transport.sentAt.back() - processedAt <= 3000);
          }
        }
      }
    }
  }
}

void testTimeoutBusGuard() {
  enum class Failure { kSilence, kMissingQueue, kCorruptQueue, kReceiveError, kLate };
  for (auto failure : {Failure::kSilence, Failure::kMissingQueue,
                        Failure::kCorruptQueue, Failure::kReceiveError, Failure::kLate}) {
    for (bool dmx : {false, true}) {
      for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff000}}) {
        FakeTransport transport;
        transport.time = start;
        rdm::Controller controller(transport, kController);
        if (dmx) { primeDMXRefresh(transport, controller, start); }
        const bool queued = failure == Failure::kMissingQueue || failure == Failure::kCorruptQueue;
        const int target = queued ? 2 : 1;
        int requests = 0;
        transport.onRequest = [&](const rdm::Message &request) {
          ++requests;
          if (queued && requests == 1) {
            transport.inject(timerReply(request));
          } else if (failure == Failure::kCorruptQueue) {
            transport.inject(reply(request));
            transport.corruptReply();
          } else if (failure == Failure::kReceiveError) {
            transport.injectCollision();  // Partial activity with no complete packet.
          } else if (failure == Failure::kLate) {
            transport.inject(reply(request), 2900);
          }
        };
        CHECK(controller.get(kDevice, 0x8000, 0, nullptr));
        CHECK(controller.get(kDevice, 0x8002, 0, nullptr));
        for (int i = 0; i < 1000 && requests < target; ++i) {
          transport.advance();
          controller.poll();
        }
        CHECK(requests == target);
        const uint32_t requestEnd = transport.lastTransmitEnd();
        const uint32_t timeout = failure == Failure::kSilence ||
            failure == Failure::kMissingQueue ? 2900 : 35000;
        const uint8_t frame[] = {0, 128};
        if (dmx) { CHECK(controller.setDMX(frame, sizeof(frame))); }
        if (timeout == 35000) {
          transport.time = requestEnd + 5000;
          controller.poll();  // Consume bad activity; transport clears its flags.
          transport.advance();
          controller.poll();
        }
        transport.time = requestEnd + timeout - 1;
        controller.poll();
        CHECK(transport.sent.size() == static_cast<size_t>(target));
        transport.advance(1);
        controller.poll();  // An observation exactly at the deadline can wait.
        transport.advance(1);
        controller.poll();  // Recovery, retry, or failure reserves a bus guard.
        const uint32_t decisionAt = transport.time;
        transport.time = decisionAt + 2999;
        controller.poll();
        CHECK(transport.sent.size() == static_cast<size_t>(target));
        transport.advance(1);
        controller.poll();
        CHECK(transport.sent.size() == static_cast<size_t>(target + 1));
        CHECK(transport.sentAt.back() - decisionAt >= 3000);
        CHECK((transport.sent.back()[0] == 0) == dmx);
      }
    }
  }
}

void testCallbackBusGuard() {
  for (bool dmx : {false, true}) {
    for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff000}}) {
      FakeTransport transport;
      transport.time = start;
      rdm::Controller controller(transport, kController);
      Completion completion;
      if (dmx) { primeDMXRefresh(transport, controller, start); }
      struct Context {
        rdm::Controller *controller;
        FakeTransport *transport;
        Completion *completion;
        uint32_t cancelledAt;
      } context{&controller, &transport, &completion, 0};
      controller.setQueuedMessageCallback(
          [](const rdm::Message &, bool replay, void *data) {
            auto &context = *static_cast<Context *>(data);
            CHECK(!replay);
            context.transport->advance(2000);  // Foreground processing time.
            context.cancelledAt = context.transport->time;
            context.controller->cancel(context.completion);
          }, &context);
      int requests = 0, queueReads = 0;
      transport.onRequest = [&](const rdm::Message &request) {
        ++requests;
        if (request.parameter == 0x8000) {
          transport.inject(timerReply(request));
          return;
        }
        auto response = reply(request);
        if (request.parameter == rdm::pid::kQueuedMessage) {
          ++queueReads;
          response.parameter = 0x8001;
          response.messageCount = 1;
        }
        transport.inject(response);
      };
      CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
      CHECK(controller.get(kDevice, 0x8002, 0, nullptr));
      for (int i = 0; i < 1000 && requests < 2; ++i) {
        transport.advance();
        controller.poll();
      }
      CHECK(requests == 2);
      const uint32_t responseEnd = transport.lastReceiveEnd();
      transport.time = responseEnd;
      controller.poll();
      CHECK(completion.calls == 1 && context.cancelledAt == responseEnd + 2000);
      CHECK(completion.result.status == rdm::Controller::Status::kCancelled);
      const uint8_t frame[] = {0, 128};
      if (dmx) { CHECK(controller.setDMX(frame, sizeof(frame))); }
      transport.time = context.cancelledAt + 2999;
      controller.poll();
      CHECK(transport.sent.size() == 2);
      transport.advance(1);
      controller.poll();
      CHECK(transport.sent.size() == 3);
      CHECK(transport.sentAt.back() == context.cancelledAt + 3000);
      run(transport, controller);
      CHECK(completion.calls == 1 && queueReads == 1);
    }
  }
}

void testDiscoveryReservation() {
  // Check both following traffic types, both sides of micros() wrap, and
  // early success, early collision, silence, and a delayed foreground poll.
  for (bool dmx : {false, true}) {
    for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff448}}) {
      for (int response = 0; response < 4; ++response) {
        FakeTransport transport;
        transport.time = start;
        rdm::Controller controller(transport, kController);
        Completion completion;
        if (dmx) {
          primeDMXRefresh(transport, controller, start);
        }
        transport.onRequest = [&](const rdm::Message &request) {
          if (request.parameter != rdm::pid::kDiscUniqueBranch) {
            return;
          }
          if (response == 1) {
            transport.injectCollision();
          } else if (response != 2) {
            transport.injectDiscovery(kDevice);
          }
        };
        uint8_t range[12]{};
        rdm::UID::broadcast().write(range + 6);
        CHECK(controller.discoveryCommand(rdm::UID::broadcast(),
              rdm::pid::kDiscUniqueBranch, range, sizeof(range),
              Completion::completed, &completion));
        controller.poll();
        CHECK(transport.sent.size() == 1 && transport.transmitting());
        while (transport.transmitting()) {
          transport.advance();
          controller.poll();
        }
        const uint32_t requestEnd = transport.lastTransmitEnd();
        if (response == 3) {
          transport.advance(6000);  // Preserve the guard after a late poll.
        }
        for (int i = 0; i < 100 && completion.calls == 0; ++i) {
          controller.poll();
          if (completion.calls == 0) {
            transport.advance();
          }
        }
        CHECK(completion.calls == 1);
        CHECK(completion.result.status == (response == 1 ?
            rdm::Controller::Status::kCollision : response == 2 ?
            rdm::Controller::Status::kTimeout :
            rdm::Controller::Status::kSuccess));
        const uint32_t completedAt = transport.time;

        // A later responder may still occupy the original discovery window.
        // Receiving its bytes is not a reason to relinquish the reservation.
        transport.injectDiscovery(rdm::UID(0x6789, 1));
        transport.delayCompletion(4300);
        controller.cancel(&completion);  // Completed requests remain completed.
        if (dmx) {
          const uint8_t frame[] = {0, 128};
          CHECK(controller.setDMX(frame, sizeof(frame)));
        } else {
          CHECK(controller.get(kDevice, rdm::pid::kDeviceInfo, 0, nullptr));
        }
        uint32_t earliest = requestEnd + 5800;
        const uint32_t guard = completedAt + 3000;
        if (static_cast<int32_t>(guard - earliest) > 0) {
          earliest = guard;
        }
        transport.time = earliest - 1;
        controller.poll();
        CHECK(transport.sent.size() == 1);
        transport.advance(1);
        controller.poll();
        CHECK(transport.sent.size() == 2 && transport.sentAt.back() == earliest);
        CHECK((transport.sent.back()[0] == 0) == dmx);
        CHECK(completion.calls == 1);
      }
    }
  }

  // Cancellation before TC must retain the reservation once EOP is known.
  for (bool dmx : {false, true}) {
    for (bool duringTX : {false, true}) {
      FakeTransport transport;
      transport.time = 0xfffff448;
      rdm::Controller controller(transport, kController);
      Completion completion;
      if (dmx) {
        primeDMXRefresh(transport, controller, transport.time);
      }
      uint8_t range[12]{};
      rdm::UID::broadcast().write(range + 6);
      CHECK(controller.discoveryCommand(rdm::UID::broadcast(),
            rdm::pid::kDiscUniqueBranch, range, sizeof(range),
            Completion::completed, &completion));
      controller.poll();
      transport.advance(duringTX ? 100 : 2000);
      controller.cancel(&completion);
      CHECK(completion.calls == 1 &&
            completion.result.status == rdm::Controller::Status::kCancelled);
      if (dmx) {
        const uint8_t frame[] = {0, 128};
        CHECK(controller.setDMX(frame, sizeof(frame)));
      } else {
        CHECK(controller.get(kDevice, rdm::pid::kDeviceInfo, 0, nullptr));
      }
      while (transport.transmitting()) {
        transport.advance();
        controller.poll();
      }
      const uint32_t requestEnd = transport.lastTransmitEnd();
      transport.time = requestEnd + 5799;
      controller.poll();
      CHECK(transport.sent.size() == 1);
      for (int i = 0; i < 500 && transport.sent.size() == 1; ++i) {
        transport.advance();
        controller.poll();
      }
      CHECK(transport.sent.size() == 2);
      CHECK(transport.sentAt.back() - requestEnd >= 5800);
      CHECK(completion.calls == 1);
    }
  }
}

void checkResponseCompletionDeadline(bool discovery, uint32_t window) {
  for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff000}}) {
    for (uint32_t elapsed : {window - 1, window, window + 1}) {
      FakeTransport transport;
      transport.time = start;
      rdm::Controller controller(transport, kController);
      Completion completion;
      transport.onRequest = [&](const rdm::Message &request) {
        if (discovery) {
          transport.injectDiscovery(kDevice);
        } else {
          transport.inject(reply(request));
        }
        transport.delayCompletion(elapsed -
            (transport.lastReceiveEnd() - transport.lastTransmitEnd()));
      };
      if (discovery) {
        uint8_t range[12]{};
        rdm::UID::broadcast().write(range + 6);
        CHECK(controller.discoveryCommand(rdm::UID::broadcast(),
            rdm::pid::kDiscUniqueBranch, range, sizeof(range),
            Completion::completed, &completion));
      } else {
        CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
      }
      controller.poll();
      transport.advance(2000);
      controller.poll();
      transport.time = transport.lastReceiveEnd() + 10000;
      controller.poll();  // Timeliness is independent of foreground delay.
      CHECK(completion.calls == 1);
      CHECK(completion.result.status == (elapsed <= window ?
          rdm::Controller::Status::kSuccess :
          rdm::Controller::Status::kInvalidResponse));
      if (discovery && elapsed <= window) {
        CHECK(completion.result.discoveredUID == kDevice);
      }
      CHECK(controller.get(kDevice, 0x8000, 0, nullptr));
      const size_t before = transport.sent.size();
      transport.advance(2999);
      controller.poll();
      CHECK(transport.sent.size() == before);
      transport.advance(1);
      controller.poll();
      CHECK(transport.sent.size() == before + 1);
    }
  }
}

void testResponseCompletionDeadlines() {
  checkResponseCompletionDeadline(true, 5800);
  checkResponseCompletionDeadline(false, 35000);
}

void testTransactionDeadlineReservation() {
  enum class Expiry { kDuringTX, kAfterTX, kPartial, kInvalid, kComplete };
  for (auto expiry : {Expiry::kDuringTX, Expiry::kAfterTX, Expiry::kPartial,
                       Expiry::kInvalid, Expiry::kComplete}) {
    for (bool cancel : {false, true}) {
      for (bool dmx : {false, true}) {
        for (uint32_t start : {uint32_t{100000}, uint32_t{0xfe400000}}) {
          FakeTransport transport;
          transport.time = start;
          rdm::Controller controller(transport, kController);
          Completion completion;
          const uint32_t deadline = start + 30000000;
          int requests = 0;
          transport.onRequest = [&](const rdm::Message &request) {
            if (++requests == 1) {
              transport.inject(timerReply(request, 299));
            } else if (expiry == Expiry::kInvalid) {
              transport.injectCollision();
            } else {
              auto response = reply(request);
              response.parameter = 0x8000;
              response.dataLength = 231;
              transport.inject(response);
            }
          };
          struct Context {
            rdm::Controller *controller;
            Completion *completion;
            bool dmx;
            bool cancel;
          } context{&controller, &completion, dmx, cancel};
          CHECK(controller.get(kDevice, 0x8000, 0,
              [](const rdm::Controller::Result &result, void *data) {
                auto &context = *static_cast<Context *>(data);
                Completion::completed(result, context.completion);
                // Timeout completion can immediately schedule another request.
                if (!context.cancel) {
                  if (context.dmx) {
                    const uint8_t frame[] = {0, 128};
                    CHECK(context.controller->setDMX(frame, sizeof(frame)));
                  } else {
                    CHECK(context.controller->get(kDevice, 0x8001, 0, nullptr));
                  }
                  context.controller->poll();  // Reentrant polling is ignored.
                }
              }, &context));
          controller.poll();
          transport.advance(2000);
          controller.poll();
          transport.time = transport.lastReceiveEnd();
          controller.poll();
          CHECK(requests == 1 && completion.calls == 0);
          const uint32_t lead = expiry == Expiry::kDuringTX ? 500 :
              expiry == Expiry::kComplete ? 20000 : 2000;
          transport.time = deadline - lead;
          controller.poll();
          CHECK(transport.sent.size() == 2);
          if (expiry != Expiry::kDuringTX) {
            transport.advance(1400);
            if (expiry == Expiry::kPartial || expiry == Expiry::kInvalid) {
              controller.poll();  // Observe TC, then incomplete/raw activity.
              transport.time = deadline - 300;
              controller.poll();
            }
          }
          transport.time = deadline;
          if (cancel) {
            controller.cancel(&context);
            if (dmx) {
              const uint8_t frame[] = {0, 128};
              CHECK(controller.setDMX(frame, sizeof(frame)));
            } else {
              CHECK(controller.get(kDevice, 0x8001, 0, nullptr));
            }
          } else {
            controller.poll();
          }
          CHECK(completion.calls == 1);
          CHECK(completion.result.status == (cancel ?
              rdm::Controller::Status::kCancelled : rdm::Controller::Status::kTimeout));
          if (expiry == Expiry::kDuringTX) {
            CHECK(transport.transmitting());
            transport.advance(2000);
            controller.poll();
          }
          const uint32_t earliest = transport.lastTransmitEnd() + 35000 + 3000;
          transport.time = earliest - 1;
          controller.poll();
          CHECK(transport.sent.size() == 2 && completion.calls == 1);
          transport.advance(1);
          controller.poll();
          CHECK(transport.sent.size() == 3 && completion.calls == 1);
          CHECK((transport.sent.back()[0] == 0) == dmx);
        }
      }
    }
  }
}

void testDeadlineBetweenExchanges() {
  for (bool backgroundTX : {false, true}) {
    for (uint32_t start : {uint32_t{100000}, uint32_t{0xfe400000}}) {
      FakeTransport transport;
      transport.time = start;
      rdm::Controller controller(transport, kController);
      Completion completion;
      transport.onRequest = [&](const rdm::Message &request) {
        transport.inject(timerReply(request, 299));
      };
      CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
      controller.poll();
      transport.advance(2000);
      controller.poll();
      transport.time = transport.lastReceiveEnd();
      controller.poll();
      const uint32_t deadline = start + 30000000;
      if (backgroundTX) {
        uint8_t frame[513]{};
        CHECK(controller.setDMX(frame, sizeof(frame)));
        transport.time = deadline - 10000;
        controller.poll();
        CHECK(transport.transmitting());
      }
      transport.time = deadline;
      controller.poll();
      CHECK(completion.calls == 1 &&
          completion.result.status == rdm::Controller::Status::kTimeout);
      CHECK(controller.setDMX(nullptr, 0));
      CHECK(controller.get(kDevice, 0x8001, 0, nullptr));
      if (backgroundTX) {
        transport.advance(13000);  // TC occurred, but its guard has not expired.
        controller.poll();
        CHECK(transport.sent.size() == 2);
        const uint32_t earliest = transport.lastTransmitEnd() + 3000;
        transport.time = earliest - 1;
        controller.poll();
        CHECK(transport.sent.size() == 2);
        transport.advance(1);
        controller.poll();
        CHECK(transport.sent.size() == 3 && transport.sentAt.back() == earliest);
      } else {
        transport.time = deadline + 2999;
        controller.poll();
        CHECK(transport.sent.size() == 1);
        transport.advance(1);
        controller.poll();
        CHECK(transport.sent.size() == 2);
      }
      CHECK(completion.calls == 1);
    }
  }
}

void feedPacket(rdm::TeensyPort &port, const uint8_t *packet, size_t size,
                uint32_t start, bool withBreak = true) {
  using qindesign::teensydmx::Receiver;
  if (withBreak) {
    Receiver::brk(port, start + 44);
  }
  for (size_t i = 0; i < size; ++i) {
    Receiver::byte(port, packet[i], start + (withBreak ? 188 : 0) + (i + 1)*44);
  }
}

void testPortReceiveSnapshot() {
  using qindesign::teensydmx::Receiver;
  for (uint32_t start : {uint32_t{0}, uint32_t{100000}, uint32_t{0xfffff000}}) {
    HardwareSerial serial;
    rdm::TeensyPort port(serial);
    CHECK(port.begin(directionChanged));
    uint8_t packet[rdm::kMaxPacketSize];
    uint8_t out[rdm::kMaxPacketSize];
    rdm::Message message;
    message.source = kDevice;
    message.destination = kController;
    message.commandClass = rdm::CommandClass::kGetResponse;
    const size_t size = rdm::encode(message, packet, sizeof(packet));
    auto received = port.receive(out, sizeof(out));
    CHECK(!received.activity && !received.startValid && !received.endValid);

    Receiver::brk(port, start + 44);
    received = port.receive(out, sizeof(out));
    CHECK(received.size == 0 && received.activity && !received.error);
    CHECK(received.startValid && received.start == start && !received.endValid);
    Receiver::byte(port, packet[0], start + 232);
    received = port.receive(out, sizeof(out));
    CHECK(received.size == 0 && received.activity && !received.endValid);
    for (size_t i = 1; i < size; ++i) {
      Receiver::byte(port, packet[i], start + 188 + (i + 1)*44);
    }
    const uint32_t packetEnd = start + 188 + size*44;
    testAfterAtomic = [&]() {
      CHECK(testAtomicDepth == 0);
      feedPacket(port, packet, size, start + 20000);
    };
    received = port.receive(out, sizeof(out));
    CHECK(received.size == size && !received.error && received.activity);
    CHECK(received.startValid && received.start == start);
    CHECK(received.endValid && received.end == packetEnd);
    CHECK(received.observedAt == packetEnd && received.observedAt != testMicros);
    CHECK(std::equal(out, out + size, packet));
    // The next frame arrived immediately after the mailbox was consumed.
    CHECK(port.receive(out, sizeof(out)).start == start + 20000);

    testBeforeAtomic = [&]() {
      CHECK(testAtomicDepth == 0);
      feedPacket(port, packet, size, start + 40000);
    };
    received = port.receive(out, sizeof(out));
    CHECK(received.size == size && received.start == start + 40000);
    CHECK(received.end == start + 40000 + 188 + size*44);
    CHECK(received.observedAt == received.end);
    CHECK(!port.receive(out, sizeof(out)).activity);

    Receiver::error(port);  // Raw UART error without a frame or timestamp.
    received = port.receive(out, sizeof(out));
    CHECK(received.activity && received.error && received.size == 0);
    CHECK(!received.startValid && !received.endValid);
    CHECK(!port.receive(out, sizeof(out)).activity);

    feedPacket(port, packet, size, start + 60000);
    received = port.receive(out, size - 1);
    CHECK(received.activity && received.error && received.size == 0);
    CHECK(received.startValid && received.endValid);
    CHECK(!port.receive(out, sizeof(out)).activity);

    // Idle detection must not become the packet's physical end timestamp.
    port.listenForDiscovery(true);
    const size_t discoverySize = rdm::encodeDiscovery(kDevice, packet, sizeof(packet));
    packet[10] ^= 2;
    feedPacket(port, packet, discoverySize, start + 80000, false);
    received = port.receive(out, sizeof(out));
    CHECK(received.activity && received.size == 0 && !received.endValid);
    Receiver::timer(port).fire();
    received = port.receive(out, sizeof(out));
    CHECK(received.size == discoverySize && received.startValid && received.endValid);
    CHECK(received.start == start + 80000);
    CHECK(received.end == start + 80000 + discoverySize*44);
    CHECK(received.end != testMicros);
  }

  // A timestamp equal to zero is valid on either side of micros() rollover.
  HardwareSerial serial;
  rdm::TeensyPort port(serial);
  CHECK(port.begin(directionChanged));
  uint8_t packet[rdm::kMaxPacketSize];
  rdm::Message message;
  const size_t size = rdm::encode(message, packet, sizeof(packet));
  feedPacket(port, packet, size, uint32_t{0} - 188 - size*44);
  auto received = port.receive(packet, sizeof(packet));
  CHECK(received.size == size && received.endValid && received.end == 0);
  CHECK(received.observedAt == 0);
}

void testControllerReceiveSnapshot() {
  for (bool discovery : {false, true}) {
    for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff000}}) {
      for (int timing = 0; timing < 5; ++timing) {
        FakeTransport transport;
        transport.time = start;
        rdm::Controller controller(transport, kController);
        Completion completion;
        rdm::Message request;
        transport.onRequest = [&](const rdm::Message &message) { request = message; };
        if (discovery) {
          uint8_t range[12]{};
          rdm::UID::broadcast().write(range + 6);
          CHECK(controller.discoveryCommand(rdm::UID::broadcast(),
              rdm::pid::kDiscUniqueBranch, range, sizeof(range),
              Completion::completed, &completion));
        } else {
          CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
        }
        controller.poll();
        transport.advance(2000);
        const uint32_t requestEnd = transport.lastTransmitEnd();
        // Arrival inside receive(), after the former receiveStarted() sample.
        transport.beforeReceive = [&]() {
          if (discovery) {
            transport.injectDiscovery(kDevice);
          } else {
            transport.inject(reply(request), timing == 1 ? 2801 : 176);
          }
          if (discovery && timing == 1) { transport.delayCompletion(6000); }
          transport.receiveStartValid = timing != 2;
          transport.receiveEndValid = timing != 3;
          if (timing == 4) { transport.corruptReply(); }
          transport.time = transport.lastReceiveEnd();
        };
        controller.poll();
        if (!discovery && timing != 0) {
          CHECK(completion.calls == 0);
          transport.time = requestEnd + 35001;
          controller.poll();
        }
        CHECK(completion.calls == 1);
        const auto expected = timing == 0 ? rdm::Controller::Status::kSuccess :
            discovery && timing == 4 ? rdm::Controller::Status::kCollision :
            rdm::Controller::Status::kInvalidResponse;
        CHECK(completion.result.status == expected);
      }
    }
  }

  // New activity after consumption must not replace the consumed packet's
  // timestamps in either the continuation deadline or the bus-wide guard.
  for (bool dmx : {false, true}) {
    FakeTransport transport;
    transport.time = 100000;
    rdm::Controller controller(transport, kController);
    rdm::Message request;
    transport.onRequest = [&](const rdm::Message &message) {
      request = message;
      transport.inject(timerReply(message));
    };
    CHECK(controller.get(kDevice, 0x8000, 0, nullptr));
    controller.poll();
    transport.advance(2000);
    controller.poll();
    const uint32_t receivedEnd = transport.lastReceiveEnd();
    transport.time = receivedEnd;
    transport.afterReceive = [&]() { transport.inject(reply(request), 20000); };
    controller.poll();
    if (dmx) {
      const uint8_t frame[] = {0, 128};
      CHECK(controller.setDMX(frame, sizeof(frame)));
    }
    transport.time = receivedEnd + 2999;
    controller.poll();
    CHECK(transport.sent.size() == 1);
    transport.advance(1);
    controller.poll();
    CHECK(transport.sent.size() == 2);
    CHECK((transport.sent.back()[0] == 0) == dmx);
  }
}

void testReceiveDeadlineSnapshotRace() {
  for (bool discovery : {false, true}) {
    const uint32_t window = discovery ? 5800 : 35000;
    for (uint32_t start : {uint32_t{100000}, uint32_t{0xfffff000}}) {
      for (uint32_t beforeDeadline : {uint32_t{1}, uint32_t{0}}) {
        for (uint32_t late : {uint32_t{0}, uint32_t{1}}) {
          FakeTransport transport;
          transport.time = start;
          transport.receiveReady = false;  // Final-byte ISR has not published yet.
          rdm::Controller controller(transport, kController);
          Completion completion;
          transport.onRequest = [&](const rdm::Message &request) {
            if (discovery) {
              transport.injectDiscovery(kDevice);
            } else {
              transport.inject(reply(request));
            }
            transport.delayCompletion(window + late -
                (transport.lastReceiveEnd() - transport.lastTransmitEnd()));
          };
          if (discovery) {
            uint8_t range[12]{};
            rdm::UID::broadcast().write(range + 6);
            CHECK(controller.discoveryCommand(rdm::UID::broadcast(),
                rdm::pid::kDiscUniqueBranch, range, sizeof(range),
                Completion::completed, &completion));
          } else {
            CHECK(controller.get(kDevice, 0x8000, 0, Completion::completed, &completion));
          }
          controller.poll();
          transport.advance(2000);
          controller.poll();
          const uint32_t requestEnd = transport.lastTransmitEnd();
          transport.time = requestEnd + window - beforeDeadline;
          transport.afterReceive = [&]() {
            // Complete immediately after the incomplete snapshot, including
            // within the same microsecond as an exact-boundary observation.
            transport.receiveReady = true;
            transport.time = requestEnd + window + 2;
          };
          controller.poll();
          CHECK(completion.calls == 0 && transport.sent.size() == 1);
          controller.poll();  // Consume the now-complete packet, using its EOP.
          CHECK(completion.calls == 1 && transport.sent.size() == 1);
          CHECK(completion.result.status == (late ?
              rdm::Controller::Status::kInvalidResponse : rdm::Controller::Status::kSuccess));
          if (discovery && !late) { CHECK(completion.result.discoveredUID == kDevice); }
        }
      }
    }
  }
}

void testPortReceive() {
  using qindesign::teensydmx::Receiver;
  HardwareSerial serial;
  rdm::TeensyPort port(serial);
  CHECK(port.begin(directionChanged));
  uint8_t data[513];
  rdm::Message message;
  message.source = kDevice;
  message.destination = kController;
  message.commandClass = rdm::CommandClass::kGetResponse;
  message.portOrResponseType = 0;
  uint8_t packet[rdm::kMaxPacketSize];
  size_t size = rdm::encode(message, packet, sizeof(packet));
  feedPacket(port, packet, size, 10000);
  auto received = port.receive(data, sizeof(data));
  CHECK(received.activity && received.startValid && received.start == 10000);
  CHECK(received.endValid && received.end == 10000 + 188 + size*44);
  CHECK(received.size == size && !received.error);
  CHECK(std::equal(data, data + size, packet));
  // Without a BREAK, an ordinary response must be ignored.
  port.clear();
  feedPacket(port, packet, size, 20000, false);
  CHECK(port.receive(data, sizeof(data)).size == 0);
  // An unrealistically short BREAK/MAB must not become a packet.
  Receiver::brk(port, 30044);
  Receiver::byte(port, 0xcc, 30088);
  received = port.receive(data, sizeof(data));
  CHECK(received.size == 0 && received.error);
  port.listenForDiscovery(true);
  size = rdm::encodeDiscovery(kDevice, packet, sizeof(packet));
  feedPacket(port, packet, size, 40000, false);
  received = port.receive(data, sizeof(data));
  CHECK(received.size == size && !received.error);
  CHECK(Receiver::timer(port).period == 1000000);
  packet[10] ^= 2;
  feedPacket(port, packet, size, 45000, false);
  CHECK(port.receive(data, sizeof(data)).size == 0);
  Receiver::timer(port).fire();
  CHECK(port.receive(data, sizeof(data)).size == size);
  port.listenForDiscovery(false);
  const uint8_t dmx[] = {0, 10, 20, 30};
  feedPacket(port, dmx, sizeof(dmx), 50000);
  CHECK(port.readDMX(data, sizeof(data)) == 0);
  Receiver::brk(port, 60044);
  CHECK(port.readDMX(data, 2, 1) == 2 && data[0] == 10 && data[1] == 20);
}

void testPortResponder() {
  using qindesign::teensydmx::Receiver;
  HardwareSerial serial;
  rdm::TeensyPort port(serial);
  rdm::Responder responder(deviceInfo());
  CHECK(responder.begin());
  port.setRequestHandler(rdm::Responder::processPacket, &responder);
  CHECK(port.begin(directionChanged));
  rdm::Message request;
  request.source = kController;
  request.destination = kDevice;
  request.parameter = rdm::pid::kDeviceInfo;
  uint8_t packet[rdm::kMaxPacketSize];
  size_t size = rdm::encode(request, packet, sizeof(packet));
  feedPacket(port, packet, size, 70000);
  auto &timer = Receiver::timer(port);
  auto &uart = Receiver::handler(port);
  CHECK(port.transmitting() && timer.period == 176 && !testDirection);
  timer.fire();  // Response delay
  CHECK(testDirection && timer.period == 4);
  timer.fire();  // Driver settle
  timer.fire();  // BREAK
  timer.fire();  // MAB
  rdm::Message response;
  CHECK(rdm::decode(uart.data.data(), uart.data.size(), &response));
  CHECK(response.dataLength == 19 && rdm::matchesResponse(request, response));
  Receiver::complete(port);
  port.setRequestHandler(nullptr, nullptr);
}

void testBrokenDiscovery() {
  FakeTransport transport;
  rdm::Controller controller(transport, kController);
  rdm::Discovery discovery(controller);
  rdm::UID devices[2];
  int calls = 0;
  transport.onRequest = [&](const rdm::Message &request) {
    if (request.parameter == rdm::pid::kDiscUniqueBranch) {
      if (!(kDevice < rdm::UID::read(request.data)) &&
          !(rdm::UID::read(request.data + 6) < kDevice)) {
        transport.injectDiscovery(kDevice);  // Deliberately ignore mute.
      }
    } else if (request.parameter == rdm::pid::kDiscMute) {
      auto response = reply(request);
      response.dataLength = 2;
      transport.inject(response);
    }
  };
  CHECK(discovery.start(devices, 2, nullptr,
      [](rdm::Discovery::Status status, size_t count, void *context) {
        CHECK(status == rdm::Discovery::Status::kIncomplete && count == 1);
        ++*static_cast<int *>(context);
      }, &calls, 64));
  for (size_t i = 0; i < 10000 && discovery.busy(); ++i) {
    transport.advance();
    controller.poll();
    discovery.poll();
  }
  CHECK(calls == 1 && !discovery.busy());
}

int main(int argc, char **argv) {
  try {
    const struct Test {
      const char *name;
      void (*run)();
    } tests[] = {
      {"codec", testCodec},
      {"discovery-codec", testDiscoveryCodec},
      {"get-set-nack", testGetSetAndNack},
      {"retries-broadcast", testRetriesAndBroadcast},
      {"validation-wrap", testValidationAndWrap},
      {"overflow", testOverflow},
      {"deferred-responder", testDeferredResponder},
      {"queued-matching", testQueuedResponseMatching},
      {"queued-request-validation", testQueuedRequestValidation},
      {"deferred-subdevices", testDeferredSubdevices},
      {"unrelated-queued", testUnrelatedQueuedResponses},
      {"queued-notifications", testQueuedNotifications},
      {"queued-notification-reentrancy", testQueuedNotificationReentrancy},
      {"queued-notification-bounds", testQueuedNotificationBounds},
      {"queued-notification-validation", testQueuedNotificationValidation},
      {"queued-limits", testQueuedResponseLimits},
      {"queued-failures", testQueuedResponseFailures},
      {"queued-cancellation", testQueuedResponseCancellation},
      {"queued-recovery", testQueuedRecovery},
      {"queued-recovery-cache", testQueuedRecoveryCache},
      {"queued-recovery-bounds", testQueuedRecoveryBounds},
      {"queued-recovery-limits", testQueuedRecoveryLimits},
      {"queued-recovery-responder", testQueuedRecoveryResponder},
      {"queued-recovery-types", testQueuedRecoveryResponseTypes},
      {"queued-timer-selectors", testQueuedTimerSelectors},
      {"empty-queued-replay", testEmptyQueuedReplay},
      {"explicit-queued-overflow", testExplicitQueuedOverflow},
      {"deferred-overflow", testDeferredOverflow},
      {"queue-cancellation", testQueueAndCancellation},
      {"dmx-scheduling", testDMXScheduling},
      {"continuation-bus-guard", testContinuationBusGuard},
      {"timeout-bus-guard", testTimeoutBusGuard},
      {"callback-bus-guard", testCallbackBusGuard},
      {"discovery", testDiscovery},
      {"port-transmit", testPortTransmit},
      {"port-receive", testPortReceive},
      {"port-responder", testPortResponder},
      {"broken-discovery", testBrokenDiscovery},
      {"tx-watchdog", testTransmitWatchdog},
      {"discovery-window", testDiscoveryReservation},
      {"response-completion-deadlines", testResponseCompletionDeadlines},
      {"transaction-deadline-reservation", testTransactionDeadlineReservation},
      {"deadline-between-exchanges", testDeadlineBetweenExchanges},
      {"port-receive-snapshot", testPortReceiveSnapshot},
      {"controller-receive-snapshot", testControllerReceiveSnapshot},
      {"receive-deadline-snapshot-race", testReceiveDeadlineSnapshotRace},
    };
    CHECK(argc <= 2);
    size_t count = 0;
    for (const auto &test : tests) {
      if (argc == 1 || std::strcmp(argv[1], test.name) == 0) {
        test.run();
        ++count;
      }
    }
    CHECK(count > 0);
    std::cout << "All RDM tests passed (" << count << " groups).\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
