/* Double-precision behavioral reference. SIMULATED, not bench-validated.
 * Keep independent of the future fixed-point arithmetic implementation. */
#include "Motion.h"
#if MOTION_USE_REFERENCE
#include <limits.h>
#include <math.h>
#include <string.h>

static double Clamp(double x, double lo, double hi) {
    return x < lo ? lo : x > hi ? hi : x;
}
static MotionSample Integrate(MotionSample s, double j, double t) {
    s.p += s.v*t + s.a*t*t/2 + j*t*t*t/6;
    s.v += s.a*t + j*t*t/2;
    s.a += j*t;
    return s;
}
void MotionInit(Motion *m, double p, double v, double a) {
    memset(m, 0, sizeof(*m));
    m->now = m->end = (MotionSample){p, v, a};
    m->limits = (MotionLimits){10000, 100000, 1000000};
    m->dirty = 1;
}
void MotionRebase(Motion *m, double p, double v, double a) {
    m->now = m->end = (MotionSample){p, v, a};
    m->count = m->index = 0;
    m->elapsed = 0;
    m->dirty = 1;
    m->complete = m->error = 0;
}
int MotionSetLimits(Motion *m, MotionLimits l) {
    if (!isfinite(l.velocity) || !isfinite(l.acceleration) || !isfinite(l.jerk) ||
        l.velocity < 0 || l.acceleration <= 0 || l.jerk < 0) return 0;
    if (l.velocity != m->limits.velocity || l.acceleration != m->limits.acceleration ||
        l.jerk != m->limits.jerk) {
        m->limits = l;
        m->dirty = 1;
    }
    return 1;
}
static int Command(Motion *m, double target, int position) {
    if (!isfinite(target) || (position && (target < INT32_MIN || target > INT32_MAX))) return 0;
    if (target != m->target || position != m->positionMode) {
        m->target = target;
        m->positionMode = position;
        m->dirty = 1;
        m->complete = 0;
    }
    return 1;
}
int MotionPosition(Motion *m, double target) { return Command(m, target, 1); }
int MotionVelocity(Motion *m, double velocity) { return Command(m, velocity, 0); }
void MotionPause(Motion *m, int paused) {
    paused = !!paused;
    if (paused != m->paused) { m->paused = paused; m->dirty = 1; m->complete = 0; }
}

/* Check interior position extrema too: endpoints alone miss a reversal
 * during cancellation of an inherited acceleration. */
static int InRange(MotionSample s) {
    return isfinite(s.p) && isfinite(s.v) && isfinite(s.a) &&
           s.p >= INT32_MIN && s.p <= INT32_MAX;
}
static void CheckTime(Motion *m, MotionSample s, double j, double t, double duration) {
    if (t > 0 && t < duration && !InRange(Integrate(s, j, t))) m->error = 1;
}
static void Append(Motion *m, double t, double j, double a) {
    if (t <= 0) return;
    if (!isfinite(t) || m->count == MOTION_SEGMENTS) { m->error = 1; return; }
    MotionSample s = m->end;
    s.a = a; /* equal at S-curve boundaries; may jump only with jerk disabled */
    if (!InRange(s)) m->error = 1;
    if (j == 0) {
        if (a != 0) CheckTime(m, s, j, -s.v/a, t);
    } else {
        double d = a*a - 2*j*s.v;
        if (d >= 0) {
            CheckTime(m, s, j, (-a + sqrt(d))/j, t);
            CheckTime(m, s, j, (-a - sqrt(d))/j, t);
        }
    }
    m->segment[m->count++] = (MotionSegment){s, t, j};
    m->end = Integrate(s, j, t);
    if (!InRange(m->end)) m->error = 1;
}
/* Start with a=0; end at requested velocity with a=0. */
static void ChangeVelocity(Motion *m, double target) {
    double dv = target - m->end.v;
    if (dv == 0) return;
    double sign = dv > 0 ? 1 : -1;
    double a = m->limits.acceleration, j = m->limits.jerk;
    if (j == 0) {
        Append(m, fabs(dv)/a, 0, sign*a);
    } else {
        double tj = fmin(a/j, sqrt(fabs(dv)/j));
        double ta = fmax(0, fabs(dv)/(j*tj) - tj);
        Append(m, tj, sign*j, 0);
        Append(m, ta, 0, sign*j*tj);
        Append(m, tj, -sign*j, sign*j*tj);
    }
    m->end.v = target;
    m->end.a = 0;
}
static double TransitionTime(const Motion *m, double dv) {
    double a = m->limits.acceleration, j = m->limits.jerk;
    if (dv <= 0) return 0;
    if (j == 0) return dv/a;
    double tj = fmin(a/j, sqrt(dv/j));
    return tj + dv/(j*tj);
}
static double LegDistance(const Motion *m, double initial, double peak) {
    return (initial+peak)*TransitionTime(m, peak-initial)/2 +
           peak*TransitionTime(m, peak)/2;
}
static void PositionLeg(Motion *m) {
    double limit = m->limits.velocity;
    /* A lowered velocity limit cannot erase momentum. Recover continuously
     * before solving the remaining leg; never clamp the inherited state. */
    if (fabs(m->end.v) > limit)
        ChangeVelocity(m, m->end.v > 0 ? limit : -limit);
    double remaining = m->target - m->end.p;
    double sign = remaining >= 0 ? 1 : -1;
    double initial = sign*m->end.v;
    double d = fabs(remaining);
    if (initial < 0 || d < LegDistance(m, initial, initial)) {
        /* Wrong-way motion or insufficient runway: stop and reverse. This
         * is NOT the ordinary forward retarget path. */
        ChangeVelocity(m, 0);
        remaining = m->target - m->end.p;
        sign = remaining >= 0 ? 1 : -1;
        initial = 0;
        d = fabs(remaining);
    }
    if (d == 0) { m->end = (MotionSample){m->target, 0, 0}; return; }
    double peak = limit;
    double minimum = LegDistance(m, initial, peak);
    double cruise = 0;
    if (d >= minimum) cruise = (d-minimum)/peak;
    else {
        /* Distance is monotonic in peak speed for a>=0, v>=initial.
         * A fixed 48 bisections bounds planning work and keeps sub-count
         * endpoint error even across the full int32 position range. */
        double lo = initial, hi = peak;
        for (int i = 0; i < 48; ++i) {
            double mid = (lo+hi)/2;
            if (LegDistance(m, initial, mid) > d) hi = mid;
            else lo = mid;
        }
        peak = (lo+hi)/2;
    }
    ChangeVelocity(m, sign*peak);
    Append(m, cruise, 0, 0);
    ChangeVelocity(m, 0);
    m->end = (MotionSample){m->target, 0, 0};
}
/* A farther endpoint need not disturb an already valid acceleration/cruise
 * prefix. Extend the remaining full-speed cruise and shift braking later.
 * Inspect at most 14 phases; no root search or extra Motion-sized stack copy.
 * Other retargets still use the moving-start solver below. */
static int ExtendForward(Motion *plan, const Motion *old) {
    if (old->paused || !old->positionMode || old->error || old->index >= old->count ||
        old->end.v != 0 || old->end.a != 0 || old->limits.velocity <= 0) return 0;
    int cruise = -1;
    double extra = 0, previousA = old->now.a;
    for (int i = old->index; i < old->count; ++i) {
        MotionSegment s = old->segment[i];
        double t = s.seconds;
        if (i == old->index) { s.start = old->now; t -= old->elapsed; }
        MotionSample end = Integrate(s.start, s.jerk, t);
        if (fabs(s.start.a) > old->limits.acceleration+1e-6 ||
            fabs(end.a) > old->limits.acceleration+1e-6 ||
            fabs(s.start.v) > old->limits.velocity+1e-6 ||
            fabs(end.v) > old->limits.velocity+1e-6) return 0;
        if (old->limits.jerk > 0 &&
            (fabs(s.jerk) > old->limits.jerk+1e-6 ||
             fabs(s.start.a-previousA) > 1e-6)) return 0;
        if (s.jerk != 0) {
            double extremum = -s.start.a/s.jerk;
            if (extremum > 0 && extremum < t &&
                fabs(Integrate(s.start, s.jerk, extremum).v) > old->limits.velocity+1e-6)
                return 0;
        }
        previousA = end.a;
        if (s.jerk == 0 && s.start.a == 0 && t > 0 &&
            fabs(s.start.v) == old->limits.velocity) {
            double candidate = (old->target-old->end.p)/s.start.v;
            if (isfinite(candidate) && candidate > 0) { cruise = i; extra = candidate; }
        }
    }
    if (cruise < 0 || (old->limits.jerk > 0 && fabs(previousA) > 1e-6)) return 0;
    for (int i = old->index; i < old->count; ++i) {
        MotionSegment s = old->segment[i];
        double t = s.seconds-(i == old->index ? old->elapsed : 0);
        if (i == cruise) t += extra;
        Append(plan, t, s.jerk, i == old->index ? old->now.a : s.start.a);
    }
    plan->end = (MotionSample){old->target, 0, 0};
    return 1;
}
/* Reach a velocity target without discarding useful inherited acceleration.
 * If d is the remaining speed change and a>=0 points toward the target,
 * neutralizing a costs a²/(2J) of speed. With enough room, choose peak
 * acceleration sqrt(J*d+a²/2), capped by A, then use +J/hold/-J.
 * Wrong-way acceleration and unavoidable velocity overshoot use the general
 * neutralize/recover path. At most three phases; no iterative search. */
static int VelocityFromAcceleration(Motion *plan, double target) {
    double dv = target-plan->end.v;
    double sign = dv >= 0 ? 1 : -1;
    double a = sign*plan->end.a, j = plan->limits.jerk;
    if (j <= 0 || a < 0 || a > plan->limits.acceleration ||
        fabs(dv) < a*a/(2*j)) return 0;
    if (dv == 0) return a == 0;
    double peak = fmax(a, fmin(plan->limits.acceleration, sqrt(j*fabs(dv)+a*a/2)));
    if (!(peak > 0) || !isfinite(peak)) return 0;
    double hold = fmax(0, (fabs(dv)-(2*peak*peak-a*a)/(2*j))/peak);
    if (!isfinite(hold)) return 0;
    Append(plan, (peak-a)/j, sign*j, plan->end.a);
    Append(plan, hold, 0, sign*peak);
    Append(plan, peak/j, -sign*j, sign*peak);
    plan->end.v = target;
    plan->end.a = 0;
    return 1;
}
static int Plan(Motion *m) {
    /* Build transactionally. The fixed-size copy costs stack, not allocation. */
    Motion plan = *m;
    plan.end = m->now;
    plan.index = plan.count = plan.error = 0;
    plan.elapsed = 0;
    plan.complete = 0;
    if (!InRange(plan.now)) return 0;
    if (ExtendForward(&plan, m)) {
        if (plan.error) return 0;
        plan.dirty = 0;
        *m = plan;
        return 1;
    }
    double j = plan.limits.jerk;
    double requestedVelocity = plan.paused || plan.positionMode ? 0 :
        Clamp(plan.target, -plan.limits.velocity, plan.limits.velocity);
    if (!plan.positionMode && VelocityFromAcceleration(&plan, requestedVelocity)) {
        if (plan.error) return 0;
        plan.dirty = 0;
        *m = plan;
        return 1;
    }
    if (j > 0 && plan.end.a != 0)
        Append(&plan, fabs(plan.end.a)/j, plan.end.a > 0 ? -j : j, plan.end.a);
    plan.end.a = 0;
    if (!plan.paused && plan.positionMode && plan.limits.velocity > 0)
        PositionLeg(&plan);
    else {
        double velocity = plan.paused || plan.positionMode ? 0 :
            Clamp(plan.target, -plan.limits.velocity, plan.limits.velocity);
        ChangeVelocity(&plan, velocity);
    }
    if (plan.error) return 0;
    plan.dirty = 0;
    *m = plan;
    return 1;
}
int MotionPrepare(Motion *m) {
    if (!m->dirty) return !m->error;
    if (Plan(m)) return 1;
    m->error = 1;
    m->dirty = 0;
    return 0;
}
int MotionTick(Motion *m, double dt) {
    if (!isfinite(dt) || dt <= 0) return 0;
    int ok = 1;
    if (m->dirty && !MotionPrepare(m)) ok = 0;
    while (m->index < m->count) {
        MotionSegment *s = &m->segment[m->index];
        double remaining = s->seconds - m->elapsed;
        if (dt < remaining) {
            m->elapsed += dt;
            m->now = Integrate(s->start, s->jerk, m->elapsed);
            return ok;
        }
        dt -= remaining;
        m->elapsed = 0;
        ++m->index;
    }
    /* A jog cruises after its velocity transition; a paused/position
     * reference holds. Range errors never wrap the integer accumulator. */
    MotionSample next = m->end;
    next.p += next.v*dt;
    if (!InRange(next)) { m->error = 1; return 0; }
    m->now = next;
    m->end = next;
    m->complete = !m->paused && m->positionMode && m->limits.velocity > 0;
    return ok;
}
int32_t MotionPositionCounts(const Motion *m) {
    return (int32_t)round(Clamp(m->now.p, INT32_MIN, INT32_MAX));
}
int64_t MotionVelocityQ8(const Motion *m) {
    return (int64_t)round(m->now.v * 256 / 1000);
}
#endif
