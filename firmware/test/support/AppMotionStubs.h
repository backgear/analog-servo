#ifndef APP_MOTION_STUBS_H
#define APP_MOTION_STUBS_H
/* Coordinator diagnostics for tests that do not own the application.
 * test_protocol supplies its own nonzero values to exercise serialization. */
#include <stdint.h>
uint32_t AppGetMotionPlanCyclesMax(void) { return 0; }
uint32_t AppGetMotionEvalCyclesMax(void) { return 0; }
uint32_t AppGetMotionLastCycles(void) { return 0; }
uint32_t AppGetTickDtMin(void) { return 0; }
uint32_t AppGetTickDtMax(void) { return 0; }
uint32_t AppGetMotionLatePlans(void) { return 0; }
#endif
