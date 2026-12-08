// Host tests are single-threaded; this does not simulate interrupt masking.
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(mode) \
  for (bool testAtomicBlock = true; testAtomicBlock; testAtomicBlock = false)
