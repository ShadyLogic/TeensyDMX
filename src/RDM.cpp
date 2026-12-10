#include "RDM.h"

#include <algorithm>

namespace qindesign {
namespace teensydmx {
namespace rdm {

uint16_t read16(const uint8_t *data) {
  return (uint16_t{data[0]} << 8) | data[1];
}

void write16(uint8_t *data, uint16_t value) {
  data[0] = value >> 8;
  data[1] = value;
}

UID UID::read(const uint8_t *data) {
  uint64_t value = 0;
  for (int i = 0; i < 6; ++i) {
    value = (value << 8) | data[i];
  }
  return fromValue(value);
}

void UID::write(uint8_t *data) const {
  for (int i = 0; i < 6; ++i) {
    data[i] = value_ >> (8 * (5 - i));
  }
}

uint16_t checksum(const uint8_t *data, size_t size) {
  uint16_t sum = 0;
  for (size_t i = 0; i < size; ++i) {
    sum += data[i];
  }
  return sum;
}

size_t encode(const Message &m, uint8_t *out, size_t capacity) {
  const size_t length = kHeaderSize + m.dataLength;
  if (m.dataLength > kMaxDataSize || out == nullptr || capacity < length + 2) {
    return 0;
  }
  out[0] = kStartCode;
  out[1] = kSubStartCode;
  out[2] = length;
  m.destination.write(out + 3);
  m.source.write(out + 9);
  out[15] = m.transaction;
  out[16] = m.portOrResponseType;
  out[17] = m.messageCount;
  write16(out + 18, m.subDevice);
  out[20] = static_cast<uint8_t>(m.commandClass);
  write16(out + 21, m.parameter);
  out[23] = m.dataLength;
  std::copy_n(m.data, m.dataLength, out + kHeaderSize);
  write16(out + length, checksum(out, length));
  return length + 2;
}

bool decode(const uint8_t *data, size_t size, Message *m) {
  if (data == nullptr || m == nullptr || size < kHeaderSize + 2 ||
      size > kMaxPacketSize || data[0] != kStartCode ||
      data[1] != kSubStartCode || data[2] < kHeaderSize ||
      size != size_t{data[2]} + 2 ||
      data[23] != data[2] - kHeaderSize ||
      checksum(data, size - 2) != read16(data + size - 2)) {
    return false;
  }
  switch (data[20]) {
    case 0x10: case 0x11: case 0x20: case 0x21: case 0x30: case 0x31:
      break;
    default:
      return false;
  }
  m->destination = UID::read(data + 3);
  m->source = UID::read(data + 9);
  m->transaction = data[15];
  m->portOrResponseType = data[16];
  m->messageCount = data[17];
  m->subDevice = read16(data + 18);
  m->commandClass = static_cast<CommandClass>(data[20]);
  m->parameter = read16(data + 21);
  m->dataLength = data[23];
  std::copy_n(data + kHeaderSize, m->dataLength, m->data);
  return true;
}

bool matchesResponse(const Message &request, const Message &response) {
  if (response.source != request.destination ||
      response.destination != request.source ||
      response.transaction != request.transaction ||
      response.portOrResponseType >
          static_cast<uint8_t>(ResponseType::kAckOverflow)) {
    return false;
  }
  if (request.commandClass == CommandClass::kGet &&
      request.parameter == pid::kQueuedMessage) {
    // The queue belongs to the root, but its entries describe GET or SET
    // operations on any subdevice. This matches the wire exchange only; the
    // controller separately matches an entry to the deferred operation.
    return response.subDevice <= 0x0200 &&
           (response.commandClass == CommandClass::kGetResponse ||
            response.commandClass == CommandClass::kSetResponse);
  }
  return response.subDevice == request.subDevice &&
         response.parameter == request.parameter &&
         static_cast<uint8_t>(response.commandClass) ==
             static_cast<uint8_t>(request.commandClass) + 1;
}

size_t encodeDiscovery(UID uid, uint8_t *out, size_t capacity) {
  if (out == nullptr || capacity < kDiscoverySize) {
    return 0;
  }
  std::fill_n(out, 7, 0xfe);
  out[7] = 0xaa;
  uint8_t bytes[8];
  uid.write(bytes);
  // The checksum covers the twelve encoded UID bytes.
  uint16_t sum = 0;
  for (int i = 0; i < 6; ++i) {
    sum += (bytes[i] | 0xaa) + (bytes[i] | 0x55);
  }
  write16(bytes + 6, sum);
  for (int i = 0; i < 8; ++i) {
    out[8 + 2*i] = bytes[i] | 0xaa;
    out[9 + 2*i] = bytes[i] | 0x55;
  }
  return kDiscoverySize;
}

bool decodeDiscovery(const uint8_t *data, size_t size, UID *uid) {
  if (data == nullptr || uid == nullptr) {
    return false;
  }
  size_t separator = 0;
  while (separator < size && data[separator] == 0xfe) {
    ++separator;
  }
  // Receivers can miss preamble bytes while turning the bus around.
  if (separator == size || data[separator] != 0xaa ||
      size - separator != 17) {
    return false;
  }
  const uint8_t *encoded = data + separator + 1;
  uint8_t bytes[8];
  for (int i = 0; i < 8; ++i) {
    if ((encoded[2*i] & 0xaa) != 0xaa ||
        (encoded[2*i + 1] & 0x55) != 0x55) {
      return false;
    }
    bytes[i] = encoded[2*i] & encoded[2*i + 1];
  }
  if (checksum(encoded, 12) != read16(bytes + 6)) {
    return false;
  }
  *uid = UID::read(bytes);
  return uid->value() != 0 && !uid->isBroadcast();
}

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
