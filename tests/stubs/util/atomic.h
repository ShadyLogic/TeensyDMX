// Deterministic ISR injection at atomic-section boundaries. This models
// ordering, not hardware interrupt latency or register behavior.
#ifndef TEENSYDMX_TEST_ATOMIC_H_
#define TEENSYDMX_TEST_ATOMIC_H_
#include <functional>

extern int testAtomicDepth;
extern std::function<void()> testBeforeAtomic;
extern std::function<void()> testAfterAtomic;

class TestAtomicBlock {
 public:
  TestAtomicBlock() {
    if (testAtomicDepth == 0) { invoke(testBeforeAtomic); }
    ++testAtomicDepth;
  }
  ~TestAtomicBlock() {
    if (--testAtomicDepth == 0) { invoke(testAfterAtomic); }
  }
  explicit operator bool() const { return active_; }
  void complete() { active_ = false; }

 private:
  static void invoke(std::function<void()> &hook) {
    if (hook) {
      std::function<void()> callback;
      callback.swap(hook);
      callback();
    }
  }
  bool active_ = true;
};

#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(mode) \
  for (TestAtomicBlock testAtomicBlock; testAtomicBlock; testAtomicBlock.complete())
#endif
