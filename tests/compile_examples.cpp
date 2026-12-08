// Compile the shipped sketches as C++ to check their public API usage.
#ifdef RDM_CONTROLLER_EXAMPLE
#include "../examples/RDMController/RDMController.ino"
#elif defined(RDM_RESPONDER_EXAMPLE)
#include "../examples/RDMResponder/RDMResponder.ino"
#elif defined(RDM_CONTROLLER_LC_EXAMPLE)
#include "../examples/RDMControllerLC/RDMControllerLC.ino"
#endif
