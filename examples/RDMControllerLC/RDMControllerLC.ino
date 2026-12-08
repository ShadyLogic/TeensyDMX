// Minimal known-UID controller for Teensy LC. The build must define:
// TEENSYDMX_RDM_QUEUE_SIZE=1, TEENSYDMX_RDM_RESPONSE_SIZE=64,
// TEENSYDMX_RDM_DMX_SIZE=25. See the corresponding PlatformIO environment.
#include <Arduino.h>
#include <RDMController.h>
#include <RDMPort.h>

namespace rdm = ::qindesign::teensydmx::rdm;
constexpr uint8_t kDirectionPin = 2;
rdm::TeensyPort port{Serial1};
rdm::Controller controller{port, rdm::UID(0x7ff0, 1)};

void setDirection(bool transmit) {
  digitalWriteFast(kDirectionPin, transmit ? HIGH : LOW);
}

void received(const rdm::Controller::Result &result, void *) {
  if (result.status == rdm::Controller::Status::kSuccess && result.dataLength == 19) {
    Serial.println(rdm::read16(result.data + 10));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(kDirectionPin, OUTPUT);
  setDirection(false);
  if (port.begin(setDirection)) {
    // Replace this with the known UID of your fixture.
    controller.get(rdm::UID(0x7ff0, 2), rdm::pid::kDeviceInfo, 0, received);
  }
}

void loop() {
  controller.poll();
}
