// RDM responder protocol, with deferred application PID handlers.
#ifndef TEENSYDMX_RDMRESPONDER_H_
#define TEENSYDMX_RDMRESPONDER_H_

#include "RDM.h"

namespace qindesign {
namespace teensydmx {
namespace rdm {

class Responder final {
 public:
  static constexpr size_t kMaxHandlers = 8;
  struct DeviceInfo {
    UID uid;
    uint16_t model = 0;
    uint16_t productCategory = 0x7fff;
    uint32_t softwareVersion = 1;
    uint16_t footprint = 0;
    uint16_t startAddress = 1;
    char manufacturerLabel[33]{};
    char modelDescription[33]{};
    char softwareVersionLabel[33]{};
    char deviceLabel[33]{};
  };
  using Handler = void (*)(const Message &request, Message *response, void *);
  using ChangeCallback = void (*)(void *);

  explicit Responder(const DeviceInfo &info) : info_(info) {}
  Responder(const Responder &) = delete;
  Responder &operator=(const Responder &) = delete;

  // Register before attaching to a port. Custom handlers run from poll(),
  // never an interrupt. The controller receives ACK_TIMER while work is pending.
  // Built-in PIDs cannot be replaced. Manufacturer-specific PIDs are allowed.
  bool addHandler(uint16_t parameter, bool get, bool set,
                  Handler handler, void *context = nullptr);
  void setChangeCallback(ChangeCallback callback, void *context = nullptr);
  void poll();
  uint16_t startAddress() const { return address_; }
  bool identifying() const { return identify_; }

  // Configure before use. Returns false for an invalid UID or DMX footprint.
  bool begin();
  // Compatible with TeensyPort::setRequestHandler(). The object must outlive
  // its attachment. Call port.setRequestHandler(nullptr, nullptr) to detach.
  static size_t processPacket(const uint8_t *data, size_t size, uint8_t *out,
                              size_t capacity, bool *withBreak, void *context);
  // Also usable with another transport. process() is the interrupt-facing
  // entry point; poll() is the foreground entry point.
  size_t process(const uint8_t *data, size_t size, uint8_t *out,
                 size_t capacity, bool *withBreak);
  static void nack(Message *response, NackReason reason);

 private:
  struct Entry {
    uint16_t parameter = 0;
    bool get = false;
    bool set = false;
    Handler handler = nullptr;
    void *context = nullptr;
  };
  enum class Pending { kEmpty, kWaiting, kRunning, kReady };
  bool builtIn(const Message &request, Message *response);
  void queued(const Message &request, Message *response);
  bool addressed(UID destination) const;
  static void ackTimer(Message *response);
  static void text(Message *response, const char *value);
  static bool builtInPID(uint16_t parameter);

  DeviceInfo info_;
  Entry handlers_[kMaxHandlers];
  size_t handlerCount_ = 0;
  bool began_ = false;
  bool muted_ = false;
  volatile uint16_t address_ = 1;
  volatile bool identify_ = false;
  volatile uint32_t changeGeneration_ = 0;
  uint32_t notifiedGeneration_ = 0;
  ChangeCallback changedCallback_ = nullptr;
  void *changedContext_ = nullptr;
  Message pendingRequest_;
  Message pendingResponse_;
  Message lastQueuedResponse_;
  bool haveLastQueuedResponse_ = false;
  Entry *pendingHandler_ = nullptr;
  volatile Pending pending_ = Pending::kEmpty;
};

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
#endif  // TEENSYDMX_RDMRESPONDER_H_
