/* Double-precision behavioral reference. SIMULATED, not bench-validated.
 * Keep independent of the future fixed-point arithmetic implementation. */
#include "Motion.h"
#if MOTION_USE_REFERENCE
#include <float.h>
#include <limits.h>
#include <math.h>
#ifndef MOTION_LIBM_ROOTS
#include "MotionRoots.h"
#define sqrt MotionSqrt
#define cbrt MotionCbrt
#endif

/* g2 influenced the planner architecture and the choice of Newton over
 * pure bisection. This solver keeps its own brackets and fallback steps. */
#ifdef MOTION_SOLVER
#error "MOTION_SOLVER is no longer selectable; this planner uses safeguarded Newton"
#endif
#ifndef MOTION_FAST_COPY
#define MOTION_FAST_COPY 1
#endif
#ifndef MOTION_FAST_EXTREMA
#define MOTION_FAST_EXTREMA 1
#endif
#include <string.h>
#include "MotionProfile.h"
#include "MotionDiagnostics.h"
#include "MotionRange.h"
#include "SoftDoublePredicates.h"
#ifndef MOTION_PLAN_CONSTANTS
#define MOTION_PLAN_CONSTANTS 1
#endif
/* Prototype: multiply by per-plan 1/a, 1/j and 1/6 instead of dividing.
 * Not bit-identical to the divides; off until its error budget is accepted. */
#ifndef MOTION_PLAN_RECIPROCALS
#define MOTION_PLAN_RECIPROCALS 0
#endif
#if MOTION_PLAN_RECIPROCALS && !MOTION_PLAN_CONSTANTS
#error "MOTION_PLAN_RECIPROCALS requires MOTION_PLAN_CONSTANTS"
#endif
#ifndef MOTION_FUSED_NEXT_STEP
#define MOTION_FUSED_NEXT_STEP 1
#endif
#ifndef MOTION_ZERO_INTEGRATE
#define MOTION_ZERO_INTEGRATE 1
#endif
#ifndef MOTION_TRACE_APPEND_ADDS
#define MOTION_TRACE_APPEND_ADDS 0
#endif
#if MOTION_TRACE_APPEND_ADDS
#ifndef ANALOG_SERVO_NATIVE_TEST
#error "Append operand tracing is host-only; never enable it in timed firmware"
#endif
#include <stdio.h>
#include <inttypes.h>
const char *motionAppendTraceCase;
unsigned motionAppendTraceSample;
#endif
#ifndef MOTION_BIT_CLASSIFY
#define MOTION_BIT_CLASSIFY 1
#endif
#ifndef MOTION_BIT_WEAK_SIGN
#define MOTION_BIT_WEAK_SIGN 1
#endif
#ifndef MOTION_BIT_COMPARE
#define MOTION_BIT_COMPARE 1
#endif
#if MOTION_BIT_COMPARE
#define MotionLess MotionF64Less
#define MotionLessEqual MotionF64LessEqual
#define MotionEqual MotionF64Equal
#define MotionZero MotionF64IsZero
#define MotionPositive MotionF64Positive
#define MotionNonnegative MotionF64Nonnegative
#define MotionNonpositive MotionF64Nonpositive
#else
#define MotionLess(a, b) ((a) < (b))
#define MotionLessEqual(a, b) ((a) <= (b))
#define MotionEqual(a, b) ((a) == (b))
#define MotionZero(a) ((a) == 0)
#define MotionPositive(a) ((a) > 0)
#define MotionNonnegative(a) ((a) >= 0)
#define MotionNonpositive(a) ((a) <= 0)
#endif
#if MOTION_BIT_CLASSIFY
#define MotionFinite MotionF64IsFinite
#else
#define MotionFinite isfinite
#endif
#ifdef MOTION_DIAGNOSTICS
MotionDiagnostics motionDiagnostics;
#endif
#if defined(MOTION_PROFILE) && !defined(MOTION_VARIANT_BUILD)
volatile uint32_t motionProfileCycles[7];
#endif
#ifndef MOTION_POSITION_TOLERANCE
#define MOTION_POSITION_TOLERANCE 1e-6
#endif
#ifndef MOTION_CENTERED_TOLERANCE
#define MOTION_CENTERED_TOLERANCE 1
#endif
#if MOTION_FIXED_PEAK
#include "MotionFixedPeak.h"
#ifndef MOTION_FIXED_COUNTER
#define MOTION_FIXED_COUNTER motionFixedFallbacks
#endif
volatile uint32_t MOTION_FIXED_COUNTER;
#endif

static void CopyPlan(Motion *to, const Motion *from) {
#if MOTION_FAST_COPY
    /* GCC/newlib's size-optimized memcpy is byte-wise on this target. Both
     * structs are word-aligned; may_alias permits their object representation
     * to be copied without violating strict aliasing. Volatile word stores
     * prevent the compiler from turning the loop back into libc memcpy. */
    typedef uint32_t Word __attribute__((may_alias));
    _Static_assert(sizeof(Motion)%4 == 0 && _Alignof(Motion) >= 4, "Motion word alignment");
    volatile Word *d = (volatile Word *)(void *)to;
    const Word *s = (const Word *)(const void *)from;
    unsigned i = 0, count = sizeof(Motion)/4;
    for (; i+4 <= count; i += 4) {
        d[i] = s[i]; d[i+1] = s[i+1]; d[i+2] = s[i+2]; d[i+3] = s[i+3];
    }
    for (; i < count; ++i) d[i] = s[i];
#else
    *to = *from;
#endif
}
static double Clamp(double x, double lo, double hi) {
    return x < lo ? lo : x > hi ? hi : x;
}
static MotionSample Integrate(MotionSample s, double j, double t) {
    s.p += s.v*t + s.a*t*t/2 + j*t*t*t/6;
    s.v += s.a*t + j*t*t/2;
    s.a += j*t;
    return s;
}
#if MOTION_PLAN_RECIPROCALS
/* Planner copy only; MotionTick keeps the exact Integrate above. */
static MotionSample IntegratePlan(MotionSample s, double j, double t) {
    s.p += s.v*t + s.a*t*t/2 + j*t*t*t*(1.0/6);
    s.v += s.a*t + j*t*t/2;
    s.a += j*t;
    return s;
}
#else
#define IntegratePlan Integrate
#endif
#if MOTION_TRACE_APPEND_ADDS
static double AppendAdd(double a, double b, const char *site) {
    double result = a+b;
    printf("ADD\t%s\t%u\t%s\t%016" PRIx64 "\t%016" PRIx64
           "\t%016" PRIx64 "\t%.17g\t%.17g\n",
           motionAppendTraceCase ? motionAppendTraceCase : "unlabelled",
           motionAppendTraceSample, site, MotionF64Bits(a), MotionF64Bits(b),
           MotionF64Bits(result), a, b);
    return result;
}
#else
#define AppendAdd(a, b, site) ((a)+(b))
#endif
#if MOTION_TRACE_APPEND_ADDS || MOTION_ZERO_INTEGRATE
/* Append has already established finite t > 0. A zero coefficient therefore
 * produces the same signed zero at every multiply/divide. Do not factor t*t:
 * that could overflow even when the original left-associated term is zero. */
static MotionSample IntegrateAppend(MotionSample s, double j, double t) {
#if MOTION_ZERO_INTEGRATE
    double at, pa, jt, pj, vj;
    if (MotionF64IsZero(s.a)) {
        at = pa = s.a;
    } else {
        at = s.a*t;
        pa = at*t/2;
    }
    if (MotionF64IsZero(j)) {
        jt = pj = vj = j;
    } else {
        jt = j*t;
        double jtt = jt*t;
#if MOTION_PLAN_RECIPROCALS
        pj = jtt*t*(1.0/6);
#else
        pj = jtt*t/6;
#endif
        vj = jtt/2;
    }
#else
    double at = s.a*t, pa = s.a*t*t/2;
#if MOTION_PLAN_RECIPROCALS
    double jt = j*t, pj = j*t*t*t*(1.0/6), vj = j*t*t/2;
#else
    double jt = j*t, pj = j*t*t*t/6, vj = j*t*t/2;
#endif
#endif
    double pDelta = AppendAdd(AppendAdd(s.v*t, pa, "p.v+a"), pj, "p.delta+j");
    s.p = AppendAdd(s.p, pDelta, "p.accumulate");
    s.v = AppendAdd(s.v, AppendAdd(at, vj, "v.a+j"), "v.accumulate");
    s.a = AppendAdd(s.a, jt, "a.accumulate");
    return s;
}
#else
#define IntegrateAppend IntegratePlan
#endif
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
    return MotionSampleInRange(s);
}
static void CheckTime(Motion *m, MotionSample s, double j, double t, double duration) {
    if (MotionPositive(t) && MotionLess(t, duration) && !InRange(IntegratePlan(s, j, t))) m->error = 1;
}
static void Append(Motion *m, double t, double j, double a) {
    if (MotionNonpositive(t)) return;
    if (!MotionFinite(t) || m->count == MOTION_SEGMENTS) { m->error = 1; return; }
    MP_START(appendStart);
    MotionSample s = m->end;
    s.a = a; /* equal at S-curve boundaries; may jump only with jerk disabled */
    MP_START(extremaStart);
    if (!InRange(s)) m->error = 1;
#if MOTION_FAST_EXTREMA
    MotionSample next = IntegrateAppend(s, j, t);
#if MOTION_BIT_WEAK_SIGN
    int monotonicAcceleration = MotionF64SameWeakSign(a, next.a);
    int sameVelocitySign = MotionF64SameWeakSign(s.v, next.v);
#else
    int monotonicAcceleration = (a >= 0 && next.a >= 0) || (a <= 0 && next.a <= 0);
    int sameVelocitySign = (s.v >= 0 && next.v >= 0) || (s.v <= 0 && next.v <= 0);
#endif
    /* With no acceleration sign change, velocity is monotonic. If its
     * endpoints have the same sign, position has no interior extremum. */
    if (!(monotonicAcceleration && sameVelocitySign)) {
#endif
    if (MotionZero(j)) {
        if (!MotionZero(a)) CheckTime(m, s, j, -s.v/a, t);
    } else {
        double d = a*a - 2*j*s.v;
        if (MotionNonnegative(d)) {
#if MOTION_FAST_EXTREMA
            double root = sqrt(d);
            CheckTime(m, s, j, (-a + root)/j, t);
            CheckTime(m, s, j, (-a - root)/j, t);
#else
            CheckTime(m, s, j, (-a + sqrt(d))/j, t);
            CheckTime(m, s, j, (-a - sqrt(d))/j, t);
#endif
        }
    }
#if MOTION_FAST_EXTREMA
    }
#endif
    MP_END(5, extremaStart);
    MP_START(integrateStart);
    m->segment[m->count++] = (MotionSegment){s, t, j};
#if MOTION_FAST_EXTREMA
    m->end = next;
#else
    m->end = IntegrateAppend(s, j, t);
#endif
    if (!InRange(m->end)) m->error = 1;
    MP_END(6, integrateStart);
    MP_END(0, appendStart);
}
#if MOTION_PLAN_CONSTANTS
/* One Plan owns this cache; its copied limits never change. Initialize on
 * first use so zero-dv and jerk-disabled paths do not acquire a division. */
typedef struct {
    double ramp, threshold;
#if MOTION_PLAN_RECIPROCALS
    double recipA, recipJ;
#endif
    int ready;
} PlanConstants;
static void PrepareConstants(const Motion *m, PlanConstants *constants) {
    if (constants->ready) return;
    constants->ramp = m->limits.acceleration/m->limits.jerk;
    constants->threshold = m->limits.acceleration*constants->ramp;
#if MOTION_PLAN_RECIPROCALS
    /* ramp stays the exact quotient a/j, not a*recipJ. */
    constants->recipA = 1/m->limits.acceleration;
    constants->recipJ = 1/m->limits.jerk;
#endif
    constants->ready = 1;
}
#define PLAN_CONSTANTS_PARAM , PlanConstants *constants
#define PLAN_CONSTANTS_ARG , constants
#else
#define PLAN_CONSTANTS_PARAM
#define PLAN_CONSTANTS_ARG
#endif
/* Start with a=0; end at requested velocity with a=0. */
static void ChangeVelocity(Motion *m PLAN_CONSTANTS_PARAM, double target) {
    double dv = target - m->end.v;
    if (MotionZero(dv)) return;
    MP_START(velocityStart);
    double sign = MotionPositive(dv) ? 1 : -1;
    double a = m->limits.acceleration, j = m->limits.jerk;
    if (MotionZero(j)) {
        Append(m, fabs(dv)/a, 0, sign*a);
    } else {
#if MOTION_PLAN_CONSTANTS
        PrepareConstants(m, constants);
        double ramp = constants->ramp, threshold = constants->threshold;
#else
        double ramp = a/j, threshold = a*ramp;
#endif
        double magnitude = fabs(dv), tj, ta;
#if MOTION_PLAN_RECIPROCALS
        double recipA = constants->recipA, recipJ = constants->recipJ;
        if (MotionLessEqual(magnitude, threshold)) {
            tj = sqrt(magnitude*recipJ);
            ta = 0; /* A triangular ramp has no constant-acceleration phase. */
        } else {
            tj = ramp;
            ta = fmax(0, magnitude*recipA-ramp);
        }
#else
        if (MotionLessEqual(magnitude, threshold)) {
            tj = sqrt(magnitude/j);
            ta = 0; /* A triangular ramp has no constant-acceleration phase. */
        } else {
            tj = ramp;
            ta = fmax(0, magnitude/a-ramp);
        }
#endif
        Append(m, tj, sign*j, 0);
        Append(m, ta, 0, sign*j*tj);
        Append(m, tj, -sign*j, sign*j*tj);
    }
    m->end.v = target;
    m->end.a = 0;
    MP_END(1, velocityStart);
}
static double TransitionTime(const Motion *m PLAN_CONSTANTS_PARAM, double dv) {
    double a = m->limits.acceleration, j = m->limits.jerk;
    if (MotionNonpositive(dv)) return 0;
    if (MotionZero(j)) return dv/a;
#if MOTION_PLAN_CONSTANTS
    PrepareConstants(m, constants);
    double ramp = constants->ramp, threshold = constants->threshold;
#else
    double ramp = a/j, threshold = a*ramp;
#endif
    /* In the triangular case dv = j*tj*tj, so dv/(j*tj) = tj.
     * Once acceleration is capped, total time is dv/a + a/j. Avoid
     * both the unnecessary square root and the general double division. */
#if MOTION_PLAN_RECIPROCALS
    if (MotionLessEqual(dv, threshold)) return 2*sqrt(dv*constants->recipJ);
    return dv*constants->recipA+ramp;
#else
    if (MotionLessEqual(dv, threshold)) return 2*sqrt(dv/j);
    return dv/a+ramp;
#endif
}
static double LegDistance(const Motion *m PLAN_CONSTANTS_PARAM, double initial, double peak) {
    return (initial+peak)*TransitionTime(m PLAN_CONSTANTS_ARG, peak-initial)/2 +
           peak*TransitionTime(m PLAN_CONSTANTS_ARG, peak)/2;
}
/* Symmetric rest-to-rest leg. Solve distance without an iterative search;
 * ChangeVelocity still constructs and checks the constant-jerk phases. */
static double RestPeak(const Motion *m PLAN_CONSTANTS_PARAM, double d) {
    double a = m->limits.acceleration, j = m->limits.jerk;
    if (MotionZero(j)) return sqrt(d*a);
#if MOTION_PLAN_CONSTANTS
    PrepareConstants(m, constants);
    double ramp = constants->ramp;
#else
    double ramp = a/j;
#endif
#if MOTION_PLAN_RECIPROCALS
    if (MotionLessEqual(d, 2*a*ramp*ramp)) {
        double tj = cbrt(d*constants->recipJ*0.5);
        return j*tj*tj;
    }
    /* d = v*(v/a + a/j). Rationalized root avoids cancellation. */
    return 2*d/(sqrt(ramp*ramp + 4*d*constants->recipA) + ramp);
#else
    if (MotionLessEqual(d, 2*a*ramp*ramp)) {
        double tj = cbrt(d/(2*j));
        return j*tj*tj;
    }
    /* d = v*(v/a + a/j). Rationalized root avoids cancellation. */
    return 2*d/(sqrt(ramp*ramp + 4*d/a) + ramp);
#endif
}
static double MovingPeak(Motion *m PLAN_CONSTANTS_PARAM, double initial, double d, double limit) {
    double a = m->limits.acceleration, j = m->limits.jerk;
    if (MotionZero(j)) return fmin(limit, sqrt(a*d + initial*initial/2));
    double tolerance = MOTION_POSITION_TOLERANCE + 8*DBL_EPSILON*d;
#if MOTION_CENTERED_TOLERANCE
    /* Newton approaches the root from above on many profiles. Aim halfway
     * inside the permitted undershoot instead of wasting iterations until
     * bisection happens to produce a below-target candidate. */
    if (MotionLessEqual(d-LegDistance(m PLAN_CONSTANTS_ARG, initial, initial), tolerance)) return initial;
    double desired = d-tolerance/2;
#else
    double desired = d;
#endif
#if MOTION_FIXED_PEAK
    if (limit < 32767 && d < 16777216 && a >= 1 && a <= 1000000 &&
        j >= 1 && j <= 1000000000 && a == (uint32_t)a && j == (uint32_t)j) {
        uint32_t q = MotionFixedPeak((uint32_t)(initial*256+.5),
            (uint32_t)(limit*256), (uint32_t)(d*256), (uint32_t)a, (uint32_t)j);
        double candidate = fmax(initial, q/256.0);
        double remainder = d-LegDistance(m PLAN_CONSTANTS_ARG, initial, candidate);
        if (remainder >= 0 && remainder <= 1) return candidate;
    }
    ++MOTION_FIXED_COUNTER;
#endif
#if MOTION_PLAN_RECIPROCALS
    PrepareConstants(m, constants);
    double recipA = constants->recipA, ramp = constants->ramp, threshold = constants->threshold;
#elif MOTION_PLAN_CONSTANTS
    PrepareConstants(m, constants);
    double recipA = 1/a, ramp = constants->ramp, threshold = constants->threshold;
#else
    double recipA = 1/a, ramp = a/j, threshold = a*ramp;
#endif
    double triangularSlope = 2/sqrt(j);
    /* Solve in x=sqrt(peak-initial), not peak. Distance has an infinite
     * slope in peak near stopping distance; in x it has a finite slope.
     * This also saves one square root per iteration in triangular ramps. */
    double lo = 0, hi = sqrt(limit-initial), x = hi/2;
    double peak = initial, residual = INFINITY, progressResidual = INFINITY;
    for (int i = 0; i < 64; ++i) {
        MD_COUNT(iterations);
        double dv = x*x;
        peak = initial+dv;
        double t1, dt1, t2, peakDt2;
        if (MotionLessEqual(dv, threshold)) {
            t1 = x*triangularSlope;
            dt1 = triangularSlope;
        } else {
            t1 = dv*recipA+ramp;
            dt1 = 2*x*recipA;
        }
        if (MotionLessEqual(peak, threshold)) {
            MD_COUNT(triangular);
#ifdef MOTION_LIBM_ROOTS
            double inverseRoot = 1/sqrt(peak);
#else
            double inverseRoot = MotionReciprocalSqrt(peak);
#endif
            t2 = peak*inverseRoot*triangularSlope;
            peakDt2 = x*t2;
        } else {
            MD_COUNT(capped);
            t2 = peak*recipA+ramp;
            peakDt2 = peak*(2*x*recipA);
        }
        double distance = ((initial+peak)*t1 + peak*t2)/2;
        residual = distance-d;
        if (MotionNonpositive(residual) && MotionLessEqual(-residual, tolerance)) return peak;
        residual = distance-desired;
        if (i%4 == 0) progressResidual = fabs(residual);
        if (MotionPositive(residual)) hi = x;
        else lo = x;
        /* Carry peak*d(t2)/dx directly: the triangular branch's division
         * by peak would be cancelled here, without changing the residual. */
        double slope = x*(t1+t2) + ((initial+peak)*dt1+peakDt2)/2;
        double next = x-residual/slope;
        /* Keep shrinking the bracket when Newton stalls, but do not throw
         * away a converging step merely because four iterations elapsed.
         * Forced midpoints can otherwise move us away from an almost-solved
         * root and require several bisections just to recover that progress. */
        int forceMidpoint = i%4 == 3 && MotionLess(progressResidual/2, fabs(residual));
#if MOTION_FUSED_NEXT_STEP
        int outside = !MotionF64FiniteInside(next, lo, hi);
#else
        int outside = !MotionFinite(next) || MotionLessEqual(next, lo) || MotionLessEqual(hi, next);
#endif
        if (outside || forceMidpoint) {
            MD_COUNT(fallbacks);
#ifdef MOTION_DIAGNOSTICS
            if (forceMidpoint) MD_COUNT(forcedMidpoints);
#endif
            next = (lo+hi)/2;
        }
        if (MotionEqual(next, x)) { MD_COUNT(stagnations); break; }
        x = next;
    }
    /* Never publish a result that missed the count-space error budget. */
    if (MotionLess(tolerance, fabs(LegDistance(m PLAN_CONSTANTS_ARG, initial, peak)-d))) m->error = 1;
    return peak;
}
static void PositionLeg(Motion *m PLAN_CONSTANTS_PARAM) {
    double limit = m->limits.velocity;
    /* A lowered velocity limit cannot erase momentum. Recover continuously
     * before solving the remaining leg; never clamp the inherited state. */
    if (MotionLess(limit, fabs(m->end.v)))
        ChangeVelocity(m PLAN_CONSTANTS_ARG, MotionPositive(m->end.v) ? limit : -limit);
    double remaining = m->target - m->end.p;
    double sign = MotionNonnegative(remaining) ? 1 : -1;
    double initial = sign*m->end.v;
    double d = fabs(remaining);
    if (MotionLess(initial, 0) || MotionLess(d, LegDistance(m PLAN_CONSTANTS_ARG, initial, initial))) {
        /* Wrong-way motion or insufficient runway: stop and reverse. This
         * is NOT the ordinary forward retarget path. */
        ChangeVelocity(m PLAN_CONSTANTS_ARG, 0);
        remaining = m->target - m->end.p;
        sign = MotionNonnegative(remaining) ? 1 : -1;
        initial = 0;
        d = fabs(remaining);
    }
    if (MotionZero(d)) { m->end = (MotionSample){m->target, 0, 0}; return; }
    double peak = limit;
    double minimum = LegDistance(m PLAN_CONSTANTS_ARG, initial, peak);
    double cruise = 0;
    if (MotionLessEqual(minimum, d)) cruise = (d-minimum)/peak;
    else {
        if (MotionZero(initial)) {
            MP_START(restStart);
            peak = fmin(limit, RestPeak(m PLAN_CONSTANTS_ARG, d));
            MP_END(2, restStart);
        } else {
            MP_START(searchStart);
            peak = MovingPeak(m PLAN_CONSTANTS_ARG, initial, d, limit);
            MP_END(3, searchStart);
        }
        /* g2's shortfall idea: spend an undershoot as a short coast/cruise,
         * not a position jump. A
         * relaxed root tolerance must not break the jerk-limited trajectory. */
        double residualDistance = d-LegDistance(m PLAN_CONSTANTS_ARG, initial, peak);
        if (MotionPositive(residualDistance)) cruise = residualDistance/peak;
    }
    ChangeVelocity(m PLAN_CONSTANTS_ARG, sign*peak);
    Append(m, cruise, 0, 0);
    ChangeVelocity(m PLAN_CONSTANTS_ARG, 0);
    m->end = (MotionSample){m->target, 0, 0};
}
static int Plan(Motion *m) {
    /* Build transactionally. The fixed-size copy costs stack, not allocation. */
    MP_START(copyStart);
    Motion plan;
    CopyPlan(&plan, m);
    MP_END(4, copyStart);
    plan.end = m->now;
    plan.index = plan.count = plan.error = 0;
    plan.elapsed = 0;
    plan.complete = 0;
    if (!InRange(plan.now)) return 0;
    double j = plan.limits.jerk;
#if MOTION_PLAN_RECIPROCALS
    PlanConstants storage;
    storage.ready = 0;
    PlanConstants *constants = &storage;
    if (MotionPositive(j) && !MotionZero(plan.end.a)) {
        PrepareConstants(&plan, constants);
        Append(&plan, fabs(plan.end.a)*constants->recipJ,
               MotionPositive(plan.end.a) ? -j : j, plan.end.a);
    }
    plan.end.a = 0;
#else
    if (MotionPositive(j) && !MotionZero(plan.end.a))
        Append(&plan, fabs(plan.end.a)/j, MotionPositive(plan.end.a) ? -j : j, plan.end.a);
    plan.end.a = 0;
#if MOTION_PLAN_CONSTANTS
    PlanConstants storage;
    storage.ready = 0;
    PlanConstants *constants = &storage;
#endif
#endif
    if (!plan.paused && plan.positionMode && MotionPositive(plan.limits.velocity))
        PositionLeg(&plan PLAN_CONSTANTS_ARG);
    else {
        double velocity = plan.paused || plan.positionMode ? 0 :
            Clamp(plan.target, -plan.limits.velocity, plan.limits.velocity);
        ChangeVelocity(&plan PLAN_CONSTANTS_ARG, velocity);
    }
    if (plan.error) return 0;
    plan.dirty = 0;
    MP_START(commitStart);
    CopyPlan(m, &plan);
    MP_END(4, commitStart);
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
        double elapsed = m->elapsed + dt;
        /* Compare the state we will store. Subtracting elapsed first can
         * round remaining above dt even when their sum reaches seconds,
         * leaving an endpoint in the old phase (wrong a when jerk=0). */
        if (elapsed < s->seconds) {
            m->elapsed = elapsed;
            m->now = Integrate(s->start, s->jerk, m->elapsed);
            return ok;
        }
        dt -= remaining;
        /* The addition above may round to the boundary while subtraction
         * leaves a tiny negative remainder. Never advance time backwards. */
        if (dt < 0) dt = 0;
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
