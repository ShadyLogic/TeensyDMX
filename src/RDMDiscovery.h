// Bounded UID discovery. Uses caller-owned device storage.
#ifndef TEENSYDMX_RDMDISCOVERY_H_
#define TEENSYDMX_RDMDISCOVERY_H_

#include "RDMController.h"

namespace qindesign {
namespace teensydmx {
namespace rdm {

class Discovery final {
 public:
  enum class Status { kComplete, kCancelled, kCapacityReached, kIncomplete };
  using DeviceCallback = void (*)(UID, void *);
  using DoneCallback = void (*)(Status, size_t, void *);
  explicit Discovery(Controller &controller) : controller_(controller) {}
  ~Discovery() { cancel(); }
  Discovery(const Discovery &) = delete;
  Discovery &operator=(const Discovery &) = delete;

  // Starts a full discovery, including broadcast unmute. Results are written
  // to devices, which must remain alive until completion or cancellation.
  bool start(UID *devices, size_t capacity, DeviceCallback found,
             DoneCallback done, void *context = nullptr,
             uint32_t maxProbes = 4096);
  void poll();  // Call alongside Controller::poll().
  void cancel();
  bool busy() const { return state_ != State::kIdle; }
  size_t count() const { return count_; }

 private:
  enum class State { kIdle, kUnMute, kBranch, kMute };
  struct Range { uint64_t lower; uint64_t upper; };
  static void completed(const Controller::Result &result, void *context);
  void handle(const Controller::Result &result);
  void finish(Status status);
  bool push(uint64_t lower, uint64_t upper);
  void split();
  void excludeCandidate();

  Controller &controller_;
  State state_ = State::kIdle;
  bool pending_ = false;
  bool incomplete_ = false;
  uint8_t attempts_ = 0;
  uint32_t probes_ = 0;
  uint32_t maxProbes_ = 0;
  Range ranges_[49]{};
  size_t rangeCount_ = 0;
  UID candidate_;
  UID *devices_ = nullptr;
  size_t capacity_ = 0;
  size_t count_ = 0;
  DeviceCallback found_ = nullptr;
  DoneCallback done_ = nullptr;
  void *context_ = nullptr;
};

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
#endif  // TEENSYDMX_RDMDISCOVERY_H_
