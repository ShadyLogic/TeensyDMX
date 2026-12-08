#include "RDMDiscovery.h"

#include <algorithm>

namespace qindesign {
namespace teensydmx {
namespace rdm {

bool Discovery::start(UID *devices, size_t capacity, DeviceCallback found,
                      DoneCallback done, void *context, uint32_t maxProbes) {
  if (busy() || devices == nullptr || capacity == 0 || maxProbes == 0) {
    return false;
  }
  devices_ = devices;
  capacity_ = capacity;
  found_ = found;
  done_ = done;
  context_ = context;
  maxProbes_ = maxProbes;
  probes_ = 0;
  count_ = 0;
  rangeCount_ = 0;
  attempts_ = 0;
  incomplete_ = false;
  pending_ = false;
  state_ = State::kUnMute;
  return push(0, UID::broadcast().value());
}

bool Discovery::push(uint64_t lower, uint64_t upper) {
  if (lower > upper) {
    return true;
  }
  if (rangeCount_ == sizeof(ranges_)/sizeof(ranges_[0])) {
    finish(Status::kIncomplete);
    return false;
  }
  ranges_[rangeCount_++] = Range{lower, upper};
  return true;
}

void Discovery::finish(Status status) {
  state_ = State::kIdle;
  pending_ = false;
  if (done_ != nullptr) {
    done_(status, count_, context_);
  }
}

void Discovery::cancel() {
  if (!busy()) {
    return;
  }
  // Mark idle first: cancellation invokes the outstanding request callback.
  state_ = State::kIdle;
  controller_.cancel(this);
  finish(Status::kCancelled);
}

void Discovery::completed(const Controller::Result &result, void *context) {
  auto *discovery = static_cast<Discovery *>(context);
  discovery->pending_ = false;
  if (discovery->busy()) {
    discovery->handle(result);
  }
}

void Discovery::split() {
  const Range range = ranges_[--rangeCount_];
  if (range.lower == range.upper) {
    incomplete_ = true;  // A broken responder or duplicate UID cannot be split.
    return;
  }
  const uint64_t middle = range.lower + (range.upper - range.lower)/2;
  if (push(middle + 1, range.upper)) {
    push(range.lower, middle);
  }
}

void Discovery::excludeCandidate() {
  const Range range = ranges_[--rangeCount_];
  const uint64_t value = candidate_.value();
  if (value < range.upper && !push(value + 1, range.upper)) {
    return;
  }
  if (value > range.lower) {
    push(range.lower, value - 1);
  }
}

void Discovery::handle(const Controller::Result &result) {
  using ResultStatus = Controller::Status;
  if (result.status == ResultStatus::kTransportError ||
      result.status == ResultStatus::kCancelled) {
    finish(Status::kIncomplete);
    return;
  }
  switch (state_) {
    case State::kUnMute:
      if (++attempts_ == 3) {
        attempts_ = 0;
        state_ = State::kBranch;
      }
      break;
    case State::kBranch:
      if (result.status == ResultStatus::kSuccess) {
        candidate_ = result.discoveredUID;
        const Range &range = ranges_[rangeCount_ - 1];
        if (candidate_.value() < range.lower || candidate_.value() > range.upper) {
          incomplete_ = true;
          split();
          break;
        }
        if (std::find(devices_, devices_ + count_, candidate_) != devices_ + count_) {
          // A device which acknowledges mute but keeps replying must not
          // trap discovery in an endless loop. Preserve the rest of its range.
          incomplete_ = true;
          excludeCandidate();
          break;
        }
        attempts_ = 0;
        state_ = State::kMute;
      } else if (result.status == ResultStatus::kTimeout) {
        if (++attempts_ == 3) {
          --rangeCount_;
          attempts_ = 0;
        }
      } else {
        attempts_ = 0;
        split();
      }
      break;
    case State::kMute:
      if (result.status == ResultStatus::kSuccess &&
          result.response.dataLength >= 2) {
        if (count_ == capacity_) {
          finish(Status::kCapacityReached);
          return;
        }
        devices_[count_++] = candidate_;
        state_ = State::kBranch;
        attempts_ = 0;
        // Re-probe the same range: muting a proxy can reveal another device.
        if (found_ != nullptr) {
          found_(candidate_, context_);
        }
      } else if (++attempts_ == 3) {
        incomplete_ = true;
        state_ = State::kBranch;
        attempts_ = 0;
        excludeCandidate();
      }
      break;
    default:
      break;
  }
}

void Discovery::poll() {
  if (!busy() || pending_) {
    return;
  }
  if (rangeCount_ == 0) {
    finish(incomplete_ ? Status::kIncomplete : Status::kComplete);
    return;
  }
  if (probes_ >= maxProbes_) {
    finish(Status::kIncomplete);
    return;
  }
  bool queued = false;
  switch (state_) {
    case State::kUnMute:
      queued = controller_.discoveryCommand(UID::broadcast(), pid::kDiscUnMute,
                                            nullptr, 0, completed, this);
      break;
    case State::kBranch: {
      const Range &range = ranges_[rangeCount_ - 1];
      uint8_t data[12];
      UID::fromValue(range.lower).write(data);
      UID::fromValue(range.upper).write(data + 6);
      queued = controller_.discoveryCommand(UID::broadcast(), pid::kDiscUniqueBranch,
                                            data, sizeof(data), completed, this);
      break;
    }
    case State::kMute:
      queued = controller_.discoveryCommand(candidate_, pid::kDiscMute,
                                            nullptr, 0, completed, this);
      break;
    default:
      break;
  }
  if (queued) {
    pending_ = true;
    ++probes_;
  }
}

}  // namespace rdm
}  // namespace teensydmx
}  // namespace qindesign
