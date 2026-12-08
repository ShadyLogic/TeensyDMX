// A root-device responder with one DMX slot and a deferred custom GET PID.
#include <Arduino.h>
#include <cstring>
#include <RDMPort.h>
#include <RDMResponder.h>

namespace rdm = ::qindesign::teensydmx::rdm;

constexpr uint8_t kDirectionPin = 2;
rdm::TeensyPort port{Serial1};

rdm::Responder::DeviceInfo makeDeviceInfo() {
  rdm::Responder::DeviceInfo info;
  // Example only: replace with your assigned manufacturer ID and unique ID.
  info.uid = rdm::UID(0x7ff0, 2);
  info.model = 1;
  info.footprint = 1;
  info.startAddress = 1;
  std::strcpy(info.manufacturerLabel, "Example manufacturer");
  std::strcpy(info.modelDescription, "Teensy RDM example");
  std::strcpy(info.softwareVersionLabel, "1.0");
  std::strcpy(info.deviceLabel, "Example fixture");
  return info;
}

rdm::Responder responder{makeDeviceInfo()};

void setDirection(bool transmit) {
  digitalWriteFast(kDirectionPin, transmit ? HIGH : LOW);
}

void configurationChanged(void *) {
  // Runs from loop(), so persistence and application notifications belong here.
  digitalWriteFast(LED_BUILTIN, responder.identifying() ? HIGH : LOW);
}

void readUptime(const rdm::Message &request, rdm::Message *response, void *) {
  if (request.dataLength != 0) {
    rdm::Responder::nack(response, rdm::NackReason::kFormatError);
    return;
  }
  const uint32_t seconds = millis()/1000;
  response->dataLength = 4;
  response->data[0] = seconds >> 24;
  response->data[1] = seconds >> 16;
  response->data[2] = seconds >> 8;
  response->data[3] = seconds;
}

void setup() {
  pinMode(kDirectionPin, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  setDirection(false);
  responder.addHandler(0x8000, true, false, readUptime);
  responder.setChangeCallback(configurationChanged);
  if (!responder.begin()) {
    return;
  }
  port.setRequestHandler(rdm::Responder::processPacket, &responder);
  port.begin(setDirection);
}

void loop() {
  responder.poll();
  uint8_t level;
  if (responder.identifying()) {
    digitalWriteFast(LED_BUILTIN, (millis()/250) % 2 ? HIGH : LOW);
  } else if (port.readDMX(&level, 1, responder.startAddress()) == 1) {
    digitalWriteFast(LED_BUILTIN, level >= 128 ? HIGH : LOW);
  }
}
