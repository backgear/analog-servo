/* Untimed diagnostic copy for the CPU-only bench. Never linked into the
 * servo. Keep counters and DWT reads out of the measured planner copy. */
#ifdef MOTION_BENCHMARK_STANDALONE
#define MOTION_DIAGNOSTICS 1
#define MOTION_PROFILE 1
#define motionProfileCycles motionDiagnosticCycles
#define MotionInit DiagnosticMotionInit
#define MotionRebase DiagnosticMotionRebase
#define MotionSetLimits DiagnosticMotionSetLimits
#define MotionPosition DiagnosticMotionPosition
#define MotionVelocity DiagnosticMotionVelocity
#define MotionPause DiagnosticMotionPause
#define MotionPrepare DiagnosticMotionPrepare
#define MotionTick DiagnosticMotionTick
#define MotionPositionCounts DiagnosticMotionPositionCounts
#define MotionVelocityQ8 DiagnosticMotionVelocityQ8
#include "MotionReference.c"
#endif
