// RDM packet types and serialization. No Arduino dependencies.
// This file is part of the TeensyDMX library.

#ifndef TEENSYDMX_RDM_H_
#define TEENSYDMX_RDM_H_

#include <cstddef>
#include <cstdint>

#ifndef TEENSYDMX_RDM_DMX_SIZE
#define TEENSYDMX_RDM_DMX_SIZE 513
#endif

namespace qindesign {
namespace teensydmx {
namespace rdm {

constexpr uint8_t kStartCode = 0xcc;
constexpr uint8_t kSubStartCode = 0x01;
constexpr size_t kHeaderSize = 24;
constexpr size_t kMaxDataSize = 231;
constexpr size_t kMaxPacketSize = 257;
constexpr size_t kDiscoverySize = 24;
constexpr size_t kDMXBufferSize = TEENSYDMX_RDM_DMX_SIZE;
static_assert(kDMXBufferSize > 0 && kDMXBufferSize <= 513,
              "RDM DMX buffers must hold between 1 and 513 slots");

enum class CommandClass : uint8_t {
  kDiscovery = 0x10,
  kDiscoveryResponse = 0x11,
  kGet = 0x20,
  kGetResponse = 0x21,
  kSet = 0x30,
  kSetResponse = 0x31,
};

enum class ResponseType : uint8_t {
  kAck = 0,
  kAckTimer = 1,
  kNackReason = 2,
  kAckOverflow = 3,
};

enum class StatusType : uint8_t {
  kNone = 0,
  kGetLastMessage = 1,
  kAdvisory = 2,
  kWarning = 3,
  kError = 4,
};

namespace pid {
constexpr uint16_t kDiscUniqueBranch = 0x0001;
constexpr uint16_t kDiscMute = 0x0002;
constexpr uint16_t kDiscUnMute = 0x0003;
constexpr uint16_t kQueuedMessage = 0x0020;
constexpr uint16_t kStatusMessages = 0x0030;
constexpr uint16_t kSupportedParameters = 0x0050;
constexpr uint16_t kParameterDescription = 0x0051;
constexpr uint16_t kDeviceInfo = 0x0060;
constexpr uint16_t kDeviceModelDescription = 0x0080;
constexpr uint16_t kManufacturerLabel = 0x0081;
constexpr uint16_t kDeviceLabel = 0x0082;
constexpr uint16_t kSoftwareVersionLabel = 0x00c0;
constexpr uint16_t kDMXStartAddress = 0x00f0;
constexpr uint16_t kIdentifyDevice = 0x1000;
}  // namespace pid

enum class NackReason : uint16_t {
  kUnknownPID = 0,
  kFormatError = 1,
  kHardwareFault = 2,
  kProxyReject = 3,
  kWriteProtect = 4,
  kUnsupportedCommandClass = 5,
  kDataOutOfRange = 6,
  kBufferFull = 7,
  kPacketSizeUnsupported = 8,
  kSubDeviceOutOfRange = 9,
};

// A UID is stored as a 48-bit integer. The upper 16 bits are always zero.
class UID final {
 public:
  constexpr UID() : value_(0) {}
  constexpr UID(uint16_t manufacturer, uint32_t device)
      : value_((uint64_t{manufacturer} << 32) | device) {}
  static constexpr UID fromValue(uint64_t value) {
    return UID(static_cast<uint16_t>(value >> 32),
               static_cast<uint32_t>(value));
  }
  static constexpr UID broadcast() { return UID(0xffff, 0xffffffff); }
  constexpr uint64_t value() const { return value_; }
  constexpr uint16_t manufacturer() const { return value_ >> 32; }
  constexpr uint32_t device() const { return value_; }
  constexpr bool isBroadcast() const { return device() == 0xffffffff; }
  constexpr bool operator==(UID other) const { return value_ == other.value_; }
  constexpr bool operator!=(UID other) const { return !(*this == other); }
  constexpr bool operator<(UID other) const { return value_ < other.value_; }
  static UID read(const uint8_t *data);
  void write(uint8_t *data) const;

 private:
  uint64_t value_;
};

uint16_t read16(const uint8_t *data);
void write16(uint8_t *data, uint16_t value);
uint16_t checksum(const uint8_t *data, size_t size);

// Owns its parameter data; no pointers into a UART buffer escape decoding.
struct Message {
  UID destination;
  UID source;
  uint8_t transaction = 0;
  uint8_t portOrResponseType = 1;
  uint8_t messageCount = 0;
  uint16_t subDevice = 0;
  CommandClass commandClass = CommandClass::kGet;
  uint16_t parameter = 0;
  uint8_t dataLength = 0;
  uint8_t data[kMaxDataSize]{};
};

// Returns zero on invalid input or insufficient output capacity.
size_t encode(const Message &message, uint8_t *out, size_t capacity);
bool decode(const uint8_t *data, size_t size, Message *message);
// QUEUED_MESSAGE may return a different PID, response class and subdevice.
// Callers waiting for a deferred operation must also check that identity.
bool matchesResponse(const Message &request, const Message &response);
size_t encodeDiscovery(UID uid, uint8_t *out, size_t capacity);
bool decodeDiscovery(const uint8_t *data, size_t size, UID *uid);

// Metadata and packet bytes from one coherent receive operation. Timestamp
// zero is valid (micros() rolls over); consult the validity flags instead.
struct ReceiveResult {
  // Always valid, even without activity. Capture with the receive state so
  // deadline decisions cannot apply a later clock reading to an old snapshot.
  uint32_t observedAt = 0;
  size_t size = 0;  // Complete packet bytes copied to the caller's buffer.
  bool activity = false;  // Complete/partial packet or undecodable activity.
  bool error = false;
  bool startValid = false;
  bool endValid = false;  // Actual last-slot end, not idle detection time.
  uint32_t start = 0;
  uint32_t end = 0;
};

// The protocol engine can be tested independently of a particular UART.
// Implementations copy outgoing data before returning from send().
class Transport {
 public:
  virtual ~Transport() = default;
  virtual bool send(const uint8_t *data, size_t size, bool withBreak) = 0;
  virtual bool transmitting() const = 0;
  virtual bool healthy() const = 0;
  virtual uint32_t now() const = 0;
  virtual uint32_t lastTransmitEnd() const = 0;
  virtual void listenForDiscovery(bool enabled) = 0;
  virtual void clear() = 0;
  // Copy/consume a completed packet and capture its metadata and observation
  // time atomically, including observations without a completed packet.
  // Partial activity is not consumed and has no valid packet-end timestamp.
  // Raw errors may have neither timestamp. Completed packets require both.
  // Insufficient capacity discards the packet and reports error with size 0.
  virtual ReceiveResult receive(uint8_t *out, size_t capacity) = 0;
};

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign

#endif  // TEENSYDMX_RDM_H_
