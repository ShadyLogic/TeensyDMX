// Host clock for RDMPort.cpp tests.
#ifndef TEENSYDMX_TEST_ARDUINO_H_
#define TEENSYDMX_TEST_ARDUINO_H_
#include <cstdint>
extern uint32_t testMicros;
inline uint32_t micros() { return testMicros; }
#endif
