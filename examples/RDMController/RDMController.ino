// Discover RDM devices and read DEVICE_INFO while refreshing normal DMX.
// Use a bidirectional RS-485 transceiver, with DE and /RE tied to kDirectionPin.
#include <Arduino.h>
#include <RDMController.h>
#include <RDMDiscovery.h>
#include <RDMPort.h>

namespace rdm = ::qindesign::teensydmx::rdm;

constexpr uint8_t kDirectionPin = 2;
// Example only: use your assigned manufacturer ID and a unique device ID.
constexpr rdm::UID kControllerUID{0x7ff0, 1};
rdm::TeensyPort port{Serial1};
rdm::Controller controller{port, kControllerUID};
rdm::Discovery discovery{controller};
rdm::UID devices[8];
uint8_t dmx[25]{};

void setDirection(bool transmit) {
  digitalWriteFast(kDirectionPin, transmit ? HIGH : LOW);
}

void deviceInfoReceived(const rdm::Controller::Result &result, void *) {
  if (result.status == rdm::Controller::Status::kSuccess && result.dataLength == 19) {
    Serial.print("DMX footprint: ");
    Serial.println(rdm::read16(result.data + 10));
  }
}

void queuedMessageReceived(const rdm::Message &message, bool queuedReplay, void *) {
  Serial.print("Queued PID: ");
  Serial.print(message.parameter, HEX);
  Serial.print("; subdevice: ");
  Serial.print(message.subDevice);
  if (queuedReplay) {
    Serial.print(" (recovered snapshot)");
  }
  Serial.println();
}

void deviceFound(rdm::UID uid, void *) {
  Serial.print("Found ");
  Serial.print(uid.manufacturer(), HEX);
  Serial.print(':');
  Serial.println(uid.device(), HEX);
  // The queue is bounded; discovery still records the UID if it is full.
  if (!controller.get(uid, rdm::pid::kDeviceInfo, 0, deviceInfoReceived)) {
    Serial.println("DEVICE_INFO queue full");
  }
}

void discoveryComplete(rdm::Discovery::Status status, size_t count, void *) {
  Serial.print("Discovery status: ");
  Serial.print(static_cast<int>(status));
  Serial.print("; device count: ");
  Serial.println(count);
}

void setup() {
  Serial.begin(115200);
  pinMode(kDirectionPin, OUTPUT);
  setDirection(false);
  if (!port.begin(setDirection)) {
    Serial.println("Unable to start RDM port");
    return;
  }
  dmx[1] = 128;
  controller.setQueuedMessageCallback(queuedMessageReceived);
  controller.setDMX(dmx, sizeof(dmx));
  discovery.start(devices, sizeof(devices)/sizeof(devices[0]),
                  deviceFound, discoveryComplete);
}

void loop() {
  controller.poll();
  discovery.poll();
}
