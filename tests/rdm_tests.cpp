// Hardware-independent protocol and state-machine tests.
#include "RDM.h"
#include "RDMController.h"
#include "RDMDiscovery.h"
#include "RDMResponder.h"
#include "RDMPort.h"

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

class FakeTransport final : public rdm::Transport {
 public:
  uint32_t time = 0;
  bool good = true;
  bool discovery = false;
  std::vector<std::vector<uint8_t>> sent;
  std::vector<uint32_t> sentAt;
  std::vector<rdm::Responder *> devices;
  std::function<void(const rdm::Message &)> onRequest;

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
  bool receiveStarted() const override {
    return (!incoming_.empty() || collision_) && reached(time, receiveStart_);
  }
  uint32_t receiveStart() const override { return receiveStart_; }
  uint32_t lastReceiveEnd() const override { return receiveDue_; }
  void listenForDiscovery(bool enabled) override { discovery = enabled; clear(); }
  void clear() override { incoming_.clear(); collision_ = false; }
  size_t receive(uint8_t *out, size_t capacity, bool *error) override {
    *error = false;
    if (!receiveStarted() || !reached(time, receiveDue_)) {
      return 0;
    }
    *error = collision_;
    size_t size = std::min(capacity, incoming_.size());
    std::copy_n(incoming_.data(), size, out);
    clear();
    return size;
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
  void delayCompletion(uint32_t delay) { receiveDue_ += delay; }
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

void testPortReceive() {
  using qindesign::teensydmx::Receiver;
  HardwareSerial serial;
  rdm::TeensyPort port(serial);
  CHECK(port.begin(directionChanged));
  uint8_t data[513];
  bool error = false;
  rdm::Message message;
  message.source = kDevice;
  message.destination = kController;
  message.commandClass = rdm::CommandClass::kGetResponse;
  message.portOrResponseType = 0;
  uint8_t packet[rdm::kMaxPacketSize];
  size_t size = rdm::encode(message, packet, sizeof(packet));
  feedPacket(port, packet, size, 10000);
  CHECK(port.receiveStarted() && port.receiveStart() == 10000);
  CHECK(port.receive(data, sizeof(data), &error) == size && !error);
  CHECK(std::equal(data, data + size, packet));
  // Without a BREAK, an ordinary response must be ignored.
  port.clear();
  feedPacket(port, packet, size, 20000, false);
  CHECK(port.receive(data, sizeof(data), &error) == 0);
  // An unrealistically short BREAK/MAB must not become a packet.
  Receiver::brk(port, 30044);
  Receiver::byte(port, 0xcc, 30088);
  CHECK(port.receive(data, sizeof(data), &error) == 0 && error);
  port.listenForDiscovery(true);
  size = rdm::encodeDiscovery(kDevice, packet, sizeof(packet));
  feedPacket(port, packet, size, 40000, false);
  CHECK(port.receive(data, sizeof(data), &error) == size && !error);
  CHECK(Receiver::timer(port).period == 1000000);
  packet[10] ^= 2;
  feedPacket(port, packet, size, 45000, false);
  CHECK(port.receive(data, sizeof(data), &error) == 0);
  Receiver::timer(port).fire();
  CHECK(port.receive(data, sizeof(data), &error) == size);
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

int main() {
  try {
    testCodec();
    testDiscoveryCodec();
    testGetSetAndNack();
    testRetriesAndBroadcast();
    testValidationAndWrap();
    testOverflow();
    testDeferredResponder();
    testQueueAndCancellation();
    testDMXScheduling();
    testDiscovery();
    testPortTransmit();
    testPortReceive();
    testPortResponder();
    testBrokenDiscovery();
    std::cout << "All RDM tests passed (14 groups).\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
