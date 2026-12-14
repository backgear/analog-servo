#ifndef MOTION_QUEUE_H
#define MOTION_QUEUE_H
#include "Motion.h"

/* Build replacement trajectories in foreground, adopt at a future cycle.
 * At the handoff instant the old and new plans have identical p/v/a.
 * A request may wait leadCycles before taking effect. Hard disable still
 * removes torque immediately. SIMULATED/experimental, not motion validated.
 * Clock intervals must be less than INT32_MAX cycles. */
typedef struct {
    MotionLimits limits;
    double target;
    int position, paused;
} MotionRequest;
/* Two Motion slots. slot[activeSlot] is the reference the ISR evaluates;
 * the other slot is where Commit puts a prepared plan. Installing it is
 * an index flip, not a ~680-byte struct copy inside the ISR.
 * Invariant: outside Commit (interrupts locked), nobody writes the
 * inactive slot, and the ISR reads it only while ready is set. */
typedef struct {
    Motion slot[2];
    int activeSlot;
    MotionRequest wanted;
    uint32_t generation, activeGeneration, preparedGeneration;
    uint32_t cycle, switchCycle, latePlans;
    int ready;
} MotionQueue;
typedef struct {
    Motion motion;
    MotionRequest request;
    uint32_t generation, switchCycle, leadCycles;
    int ok;
} MotionWork;

/* The reference the ISR is evaluating. Valid until the next Tick or
 * Reset may flip slots: read it in the same ISR pass, never keep it. */
static inline Motion *MotionQueueActive(MotionQueue *q) { return &q->slot[q->activeSlot]; }

/* ISR/locked operations. Reset invalidates outstanding work. */
void MotionQueueReset(MotionQueue *q, double position, uint32_t cycle);
void MotionQueueRequest(MotionQueue *q, MotionRequest request);
int MotionQueueTick(MotionQueue *q, uint32_t cycle, uint32_t clockHz);
/* Foreground: lock interrupts ONLY around Take and Commit (bounded copies).
 * Prepare can take milliseconds and MUST run with interrupts enabled.
 * Commit rejects superseded/late work. Retrying uses a fresh snapshot. */
int MotionQueueTake(const MotionQueue *q, MotionWork *work, uint32_t leadCycles);
int MotionQueuePrepare(MotionWork *work, uint32_t clockHz);
int MotionQueueCommit(MotionQueue *q, const MotionWork *work, uint32_t cycle);
#endif
