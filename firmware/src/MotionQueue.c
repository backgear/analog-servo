#include "MotionQueue.h"
#include <math.h>

static Motion *Prepared(MotionQueue *q) { return &q->slot[q->activeSlot ^ 1]; }

void MotionQueueReset(MotionQueue *q, double p, uint32_t cycle) {
    ++q->generation;
    q->activeGeneration = q->generation;
    q->ready = 0;
    q->cycle = cycle;
    Motion *active = MotionQueueActive(q);
    MotionInit(active, p, 0, 0);
    active->dirty = 0; /* hold; no heavy planning in the ISR */
    q->wanted = (MotionRequest){active->limits, 0, 0, 0};
}
void MotionQueueRequest(MotionQueue *q, MotionRequest r) {
    MotionRequest old = q->wanted;
    if (r.target == old.target && r.position == old.position && r.paused == old.paused &&
        r.limits.velocity == old.limits.velocity && r.limits.acceleration == old.limits.acceleration &&
        r.limits.jerk == old.limits.jerk) return;
    q->wanted = r;
    ++q->generation;
    q->ready = 0;
}
int MotionQueueTake(const MotionQueue *q, MotionWork *w, uint32_t leadCycles) {
    if (q->ready || q->generation == q->activeGeneration) return 0;
    w->motion = q->slot[q->activeSlot];
    w->request = q->wanted;
    w->generation = q->generation;
    w->switchCycle = q->cycle+leadCycles;
    w->leadCycles = leadCycles;
    w->ok = 0;
    return 1;
}
int MotionQueuePrepare(MotionWork *w, uint32_t hz) {
    /* Predict from the OLD plan at an exact future clock instant, NOT from
     * a measured motor position and NOT from a nominal future tick count. */
    if (hz == 0 || w->leadCycles == 0 || w->motion.dirty ||
        !MotionTick(&w->motion, (double)w->leadCycles/hz)) return 0;
    if (!MotionSetLimits(&w->motion, w->request.limits)) return 0;
    if (!(w->request.position ? MotionPosition(&w->motion, w->request.target) :
                               MotionVelocity(&w->motion, w->request.target))) return 0;
    MotionPause(&w->motion, w->request.paused);
    w->motion.dirty = 1;
    w->ok = MotionPrepare(&w->motion);
    return w->ok;
}
int MotionQueueCommit(MotionQueue *q, const MotionWork *w, uint32_t cycle) {
    if (q->generation != w->generation) return 0;
    if ((int32_t)(cycle-w->switchCycle) >= 0) { ++q->latePlans; return 0; }
    Motion *prepared = Prepared(q);
    *prepared = w->motion;
    if (!w->ok) prepared->error = 1;
    q->preparedGeneration = w->generation;
    q->switchCycle = w->switchCycle;
    q->ready = 1; /* publish last */
    return 1;
}
int MotionQueueTick(MotionQueue *q, uint32_t cycle, uint32_t hz) {
    Motion *active = MotionQueueActive(q);
    if (hz == 0 || active->dirty) return 0;
    if (q->ready && q->preparedGeneration == q->generation) {
        Motion *prepared = Prepared(q);
        if (prepared->error) return 0;
        if ((int32_t)(cycle-q->switchCycle) >= 0) {
            uint32_t before = q->switchCycle-q->cycle;
            if ((int32_t)before < 0) return 0; /* never install a stale state */
            if (before && !MotionTick(active, (double)before/hz)) return 0;
            MotionSample a = active->now, b = prepared->now;
            if (fabs(a.p-b.p) > 1e-5 || fabs(a.v-b.v) > 1e-5 || fabs(a.a-b.a) > 1e-5) return 0;
            q->activeSlot ^= 1;                  /* install: flip, don't copy */
            active = prepared;
            q->activeGeneration = q->preparedGeneration;
            q->cycle = q->switchCycle;
            q->ready = 0;
        }
    }
    uint32_t dt = cycle-q->cycle;
    q->cycle = cycle;
    if (dt == 0) return 1;
    return MotionTick(active, (double)dt/hz);
}
