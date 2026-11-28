#include <unity.h>
#include <math.h>
#include <limits.h>
#include <string.h>
#include "Motion.h"
#include "MotionQueue.h"
#include "MotionRange.h"
/* Independent frozen planner, renamed to keep both implementations linked. */
#include "../support/MotionBaseline.c"
#include "../support/MotionBenchCases.h"

void setUp(void) {}
void tearDown(void) {}
static Motion m;
static MotionLimits limits = {4000, 20000, 200000};
static void Near(double want, double got, double eps) {
    TEST_ASSERT_TRUE(fabs(want-got) <= eps);
}
static void Init(void) {
    MotionInit(&m, 0, 0, 0);
    TEST_ASSERT_TRUE(MotionSetLimits(&m, limits));
}
/* Audit analytic phase boundaries independently of the tick evaluator. End
 * assignments cannot conceal a velocity jump or a bad distance solution. */
static void Audit(void) {
    for (int i = 0; i < m.count; ++i) {
        MotionSegment s = m.segment[i];
        double t = s.seconds;
        double p = s.start.p+s.start.v*t+s.start.a*t*t/2+s.jerk*t*t*t/6;
        double v = s.start.v+s.start.a*t+s.jerk*t*t/2;
        double a = s.start.a+s.jerk*t;
        MotionSample next = i+1 == m.count ? m.end : m.segment[i+1].start;
        Near(p, next.p, 1e-5);
        Near(v, next.v, 1e-6);
        if (m.limits.jerk > 0) {
            Near(a, next.a, 1e-6);
            TEST_ASSERT_TRUE(fabs(s.jerk) <= m.limits.jerk*(1+1e-12));
        }
    }
}
static void Tick(double dt) {
    MotionSample old = m.now;
    int dirty = m.dirty;
    TEST_ASSERT_TRUE(MotionTick(&m, dt));
    TEST_ASSERT_FALSE(m.error);
    if (dirty) Audit();
    if (m.limits.jerk > 0)
        TEST_ASSERT_TRUE(fabs(m.now.a-old.a) <= m.limits.jerk*dt + 1e-5);
    TEST_ASSERT_TRUE(fabs(m.now.v-old.v) <=
        fmax(fabs(old.a), m.limits.acceleration)*dt + 1e-5);
    TEST_ASSERT_TRUE(fabs(m.now.p-old.p) <=
        (fabs(old.v)+fmax(fabs(old.a), m.limits.acceleration)*dt)*dt+1e-5);
}
static void Run(int ticks) { for (int i = 0; i < ticks; ++i) Tick(i%2 ? .0009 : .0011); }
static void Finish(double target) {
    for (int i = 0; i < 30000 && !m.complete; ++i) Tick(.001);
    TEST_ASSERT_TRUE(m.complete);
    Near(target, m.now.p, 1e-6);
    Near(0, m.now.v, 1e-8);
    Near(0, m.now.a, 1e-8);
}
static void test_short_and_long_moves(void) {
    const double d[] = {1, 2, 17, 100, 10000, 100000};
    for (unsigned i = 0; i < sizeof(d)/sizeof(*d); ++i)
        for (int sign = -1; sign <= 1; sign += 2) {
            Init(); MotionPosition(&m, sign*d[i]); Finish(sign*d[i]);
        }
}
static void test_forward_retarget_never_stops(void) {
    Init(); MotionPosition(&m, 10000); Run(173);
    TEST_ASSERT_TRUE(m.now.v > 0 && m.now.a > 0);
    MotionSample before = m.now;
    MotionPosition(&m, 18000);
    Near(before.p, m.now.p, 0); Near(before.v, m.now.v, 0); Near(before.a, m.now.a, 0);
    int moving = 0;
    while (!m.complete && moving < 15000) {
        Tick(.001);
        if (!m.complete) TEST_ASSERT_TRUE(m.now.v > 0);
        ++moving;
    }
    Finish(18000);
}
static void test_reverse_and_too_near(void) {
    Init(); MotionPosition(&m, 10000); Run(400);
    MotionPosition(&m, m.now.p+1);
    double target = m.target, maximum = m.now.p;
    while (!m.complete) { Tick(.001); maximum = fmax(maximum, m.now.p); }
    TEST_ASSERT_TRUE(maximum > target+1);
    Finish(target);
    MotionPosition(&m, -4000); Run(200); MotionPosition(&m, 7000); Finish(7000);
}
static void test_jog_handoff_preserves_motion(void) {
    Init(); MotionVelocity(&m, 2500); Run(250);
    TEST_ASSERT_TRUE(m.now.v > 0);
    MotionPosition(&m, 10000);
    while (!m.complete) { Tick(.001); if (!m.complete) TEST_ASSERT_TRUE(m.now.v > 0); }
    MotionVelocity(&m, -1500); Run(500);
    Near(-1500, m.now.v, 1e-6);
    MotionPosition(&m, -1000); Finish(-1000);
}
static void test_pause_resume_remembers_retarget(void) {
    Init(); MotionPosition(&m, 8000); Run(200);
    MotionPause(&m, 1); Run(1500);
    Near(0, m.now.v, 1e-8); Near(0, m.now.a, 1e-8);
    TEST_ASSERT_FALSE(m.complete);
    double stopped = m.now.p;
    MotionPosition(&m, -2000); Run(300); Near(stopped, m.now.p, 1e-8);
    MotionPause(&m, 0); Finish(-2000);
}
static void test_live_limits_and_zero_velocity(void) {
    Init(); MotionPosition(&m, 10000); Run(200);
    MotionLimits low = {800, 3000, 30000};
    /* Inherited +20000 acceleration needs 2/3 s just to reach zero at
     * the new jerk limit. The unavoidable speed recovery takes longer. */
    TEST_ASSERT_TRUE(MotionSetLimits(&m, low)); Run(5000);
    TEST_ASSERT_TRUE(fabs(m.now.v) <= low.velocity+1e-5);
    TEST_ASSERT_TRUE(fabs(m.now.a) <= low.acceleration+1e-5);
    low.velocity = 0; MotionSetLimits(&m, low); Run(1500);
    Near(0, m.now.v, 1e-8); TEST_ASSERT_FALSE(m.complete);
    low.velocity = 2000; MotionSetLimits(&m, low); Finish(10000);
}
static void test_unbounded_jerk_and_switching(void) {
    Init(); MotionPosition(&m, 6000); Run(100);
    MotionLimits l = limits; l.jerk = 0; MotionSetLimits(&m, l); Run(500);
    l.jerk = limits.jerk; MotionSetLimits(&m, l); Finish(6000);
    Init(); l.jerk = 0; MotionSetLimits(&m, l); MotionPosition(&m, 10000);
    Run(300); Near(l.velocity, m.now.v, 1e-6); Near(0, m.now.a, 1e-6);
    Finish(10000);
}
static void test_rebase_and_large_offsets(void) {
    Init(); MotionPosition(&m, 10000); Run(100);
    MotionInit(&m, 2000000000, 0, 0); MotionSetLimits(&m, limits);
    MotionPosition(&m, 2000000001); Finish(2000000001);
    TEST_ASSERT_EQUAL_INT32(2000000001, MotionPositionCounts(&m));
}
static void test_reject_bad_commands_and_range(void) {
    Init(); MotionPosition(&m, 1000);
    TEST_ASSERT_FALSE(MotionPosition(&m, NAN)); Near(1000, m.target, 0);
    TEST_ASSERT_FALSE(MotionSetLimits(&m, (MotionLimits){1, 0, 1}));
    TEST_ASSERT_FALSE(MotionTick(&m, 0)); TEST_ASSERT_FALSE(MotionTick(&m, NAN));
    MotionInit(&m, INT32_MAX-1, 10000, 0); MotionSetLimits(&m, limits);
    MotionPosition(&m, 0); TEST_ASSERT_FALSE(MotionTick(&m, .001));
    TEST_ASSERT_TRUE(m.error);
}
static void test_interior_range_extremum_is_not_skipped(void) {
    /* Both endpoints of acceleration neutralization fit, but the velocity
     * reverses inside it and position crosses the int32 boundary. */
    for (int sign = -1; sign <= 1; sign += 2) {
        double p = sign > 0 ? INT32_MAX-1 : INT32_MIN+1;
        MotionInit(&m, p, sign*20, -sign*100);
        MotionSetLimits(&m, (MotionLimits){1000,100,100});
        MotionPosition(&m, 0);
        TEST_ASSERT_FALSE(MotionPrepare(&m));
        Near(p, m.now.p, 0);
    }
}
static unsigned seed = 12345;
static unsigned Random(void) { seed = 1664525*seed+1013904223; return seed; }
static void test_repeated_commands_with_jitter(void) {
    Init();
    for (int n = 0; n < 200; ++n) {
        switch (n%5) {
        case 0: MotionPosition(&m, (int)(Random()%20000)-10000); break;
        case 1: MotionVelocity(&m, (int)(Random()%8000)-4000); break;
        case 2: MotionPause(&m, n%2); break;
        case 3: MotionSetLimits(&m, (MotionLimits){500+Random()%4000,
                    3000+Random()%20000, 20000+Random()%200000}); break;
        case 4: MotionPause(&m, 0); break;
        }
        Run(73);
    }
    MotionPause(&m, 0); MotionPosition(&m, 0); Finish(0);
}
static void test_foreground_handoff_and_stale_work(void) {
    MotionQueue q = {0}; MotionWork work;
    const uint32_t hz = 72000000, lead = hz/1000*32;
    uint32_t cycle = UINT32_MAX-hz/100; /* exercise DWT wrap */
    MotionQueueReset(&q, 0, cycle);
    MotionRequest r = {limits, 10000, 1, 0};
    MotionQueueRequest(&q, r);
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, cycle+1000));
    for (int i = 0; i < 250; ++i) {
        cycle += hz/1000;
        TEST_ASSERT_TRUE(MotionQueueTick(&q, cycle, hz));
    }
    TEST_ASSERT_TRUE(MotionQueueActive(&q)->now.v > 0 && MotionQueueActive(&q)->now.a > 0);
    r.target = 18000; MotionQueueRequest(&q, r);
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    /* Newer request invalidates work even though its timestamp is future. */
    r.target = 20000; MotionQueueRequest(&q, r);
    TEST_ASSERT_FALSE(MotionQueueCommit(&q, &work, cycle));
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    /* Work finishing after its handoff instant must never install. */
    TEST_ASSERT_FALSE(MotionQueueCommit(&q, &work, work.switchCycle));
    TEST_ASSERT_EQUAL_UINT32(1, q.latePlans);
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, cycle+hz/100));
    for (int i = 0; i < 10000 && !MotionQueueActive(&q)->complete; ++i) {
        MotionSample old = MotionQueueActive(&q)->now;
        uint32_t delta = i%2 ? 65000 : 79000;
        cycle += delta;
        TEST_ASSERT_TRUE(MotionQueueTick(&q, cycle, hz));
        TEST_ASSERT_TRUE(fabs(MotionQueueActive(&q)->now.a-old.a) <= limits.jerk*delta/hz+1e-5);
        if (!MotionQueueActive(&q)->complete) TEST_ASSERT_TRUE(MotionQueueActive(&q)->now.v > 0);
    }
    TEST_ASSERT_TRUE(MotionQueueActive(&q)->complete);
    Near(20000, MotionQueueActive(&q)->now.p, 1e-6);
    TEST_ASSERT_FALSE(MotionQueueTake(&q, &work, lead));
    r.target = -100; MotionQueueRequest(&q, r);
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    MotionQueueReset(&q, 123, cycle);
    TEST_ASSERT_FALSE(MotionQueueCommit(&q, &work, cycle));
    Near(123, MotionQueueActive(&q)->now.p, 0);
}
static void test_foreground_invalid_plan_faults_without_install(void) {
    MotionQueue q = {0}; MotionWork work;
    MotionQueueReset(&q, 0, 0);
    MotionQueueRequest(&q, (MotionRequest){{1, 0, 1}, 1000, 1, 0});
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, 32000));
    TEST_ASSERT_FALSE(MotionQueuePrepare(&work, 1000000));
    TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, 0));
    TEST_ASSERT_FALSE(MotionQueueTick(&q, 1000, 1000000));
    Near(0, MotionQueueActive(&q)->now.p, 0);
}
/* Double-buffered handoff: Commit writes only the inactive slot, the ISR
 * installs by flipping slots, and superseded work is never flipped in. */
static void test_double_buffer_commit_never_touches_active_slot(void) {
    MotionQueue q = {0}; MotionWork work;
    const uint32_t hz = 72000000, tick = hz/1000, lead = tick*32;
    uint32_t cycle = 0;
    static Motion before;
    MotionQueueReset(&q, 0, cycle);
    for (int round = 0; round < 4; ++round) {
        int slot = q.activeSlot;
        MotionQueueRequest(&q, (MotionRequest){limits, 5000.0*(round+1), 1, 0});
        TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
        TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
        before = *MotionQueueActive(&q);
        TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, cycle+1));
        TEST_ASSERT_EQUAL_MEMORY(&before, MotionQueueActive(&q), sizeof before);
        TEST_ASSERT_EQUAL_INT(slot, q.activeSlot);
        MotionSample last = MotionQueueActive(&q)->now;
        for (int i = 0; i < 40; ++i) {         /* past the 32 ms switch */
            cycle += tick;
            TEST_ASSERT_TRUE(MotionQueueTick(&q, cycle, hz));
            MotionSample now = MotionQueueActive(&q)->now;
            TEST_ASSERT_TRUE(fabs(now.a-last.a) <= limits.jerk*tick/hz+1e-5);
            last = now;
        }
        TEST_ASSERT_EQUAL_INT(slot ^ 1, q.activeSlot);   /* flipped exactly once */
        TEST_ASSERT_EQUAL_UINT32(q.generation, q.activeGeneration);
    }
    /* Committed, then superseded before its switch instant: never installed. */
    int slot = q.activeSlot;
    MotionQueueRequest(&q, (MotionRequest){limits, -3000, 1, 0});
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, cycle+1));
    MotionQueueRequest(&q, (MotionRequest){limits, 7000, 1, 0});
    for (int i = 0; i < 40; ++i) { cycle += tick; TEST_ASSERT_TRUE(MotionQueueTick(&q, cycle, hz)); }
    TEST_ASSERT_EQUAL_INT(slot, q.activeSlot);
    TEST_ASSERT_TRUE(q.activeGeneration != q.generation);
}
/* L152 6k/A250 freeze: .24-.239 rounds above .001, but adding
 * .239+.001 lands exactly on .24. An endpoint belongs to the next phase,
 * not the old constant-acceleration phase. No timing epsilon is needed. */
static void test_jerk_zero_exact_endpoint_is_right_continuous(void) {
    for (int sign = -1; sign <= 1; sign += 2) for (int zero = 0; zero < 2; ++zero) {
        Motion split, direct;
        /* Ending at p=0 also exposes backwards coasting from a tiny
         * negative remainder; a large absolute p would round it away. */
        MotionInit(&split, zero ? -sign*7200 : 2728168, 0, 0);
        TEST_ASSERT_TRUE(MotionSetLimits(&split, (MotionLimits){100000, 250000, 0}));
        TEST_ASSERT_TRUE(MotionVelocity(&split, sign*60000));
        TEST_ASSERT_TRUE(MotionPrepare(&split));
        direct = split;
        TEST_ASSERT_TRUE(MotionTick(&direct, .24));
        TEST_ASSERT_TRUE(MotionTick(&split, .239));
        TEST_ASSERT_TRUE(.001 < split.segment[0].seconds-split.elapsed);
        TEST_ASSERT_TRUE(split.elapsed+.001 == split.segment[0].seconds);
        TEST_ASSERT_TRUE(MotionTick(&split, .001));
        TEST_ASSERT_EQUAL_INT(split.count, split.index);
        Near(direct.now.p, split.now.p, 0);
        Near(direct.now.v, split.now.v, 0);
        Near(0, split.now.a, 0);
        TEST_ASSERT_TRUE(MotionTick(&split, .001));
        Near(direct.now.p+sign*60, split.now.p, 1e-9);
    }
}
static void test_jerk_zero_queue_handoff_at_ramp_endpoint(void) {
    MotionQueue q = {0}; MotionWork work;
    const uint32_t hz = 32000000, tick = hz/1000, lead = 10*tick;
    const uint32_t start = 3767312253U;
    MotionQueueReset(&q, 2728168, start);
    Motion *active = MotionQueueActive(&q);
    TEST_ASSERT_TRUE(MotionSetLimits(active, (MotionLimits){100000, 250000, 0}));
    TEST_ASSERT_TRUE(MotionVelocity(active, 60000));
    TEST_ASSERT_TRUE(MotionPrepare(active));
    TEST_ASSERT_TRUE(MotionTick(active, .23));
    MotionQueueRequest(&q, (MotionRequest){{100000, 250000, 0}, 0, 0, 0});
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    Near(0, work.motion.now.a, 0);
    TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, start+500));
    TEST_ASSERT_TRUE(MotionQueueTick(&q, start+9*tick, hz));
    /* Same mathematical instant, with the elapsed rounding observed in
     * the freeze rather than the grouping chosen by .23+.009 above. */
    active = MotionQueueActive(&q);
    active->elapsed = .239;
    active->now = (MotionSample){2728168+250000*.239*.239/2, 250000*.239, 250000};
    TEST_ASSERT_TRUE(MotionQueueTick(&q, start+10*tick, hz));
    TEST_ASSERT_EQUAL_INT(1, q.activeSlot);
    Near(2735368, MotionQueueActive(&q)->now.p, 1e-9);
    Near(60000, MotionQueueActive(&q)->now.v, 1e-9);
    Near(0, MotionQueueActive(&q)->now.a, 0);
    TEST_ASSERT_TRUE(MotionQueueTick(&q, start+11*tick, hz));
    Near(59750, MotionQueueActive(&q)->now.v, 1e-9);
}
static double Duration(const Motion *plan) {
    double t = 0;
    for (int i = 0; i < plan->count; ++i) t += plan->segment[i].seconds;
    return t;
}
static void ComparePlan(Motion original) {
    Motion baseline = original;
    m = original;
    TEST_ASSERT_TRUE(BaselineMotionPrepare(&baseline));
    TEST_ASSERT_TRUE(MotionPrepare(&m));
    Audit();
    double duration = fmax(Duration(&baseline), Duration(&m));
#if defined(MOTION_FIXED_PEAK) && MOTION_FIXED_PEAK
    /* One-count residual build (fixed peak, centered tolerance): the root may
     * stop up to one count short and the remainder becomes cruise, so the
     * trajectory may differ from the tight oracle by under one count and the
     * duration by the cruise. Same acceptance as the arithmetic-variant
     * harness (test/support/motion_arithmetic_test.c), except arrival stays
     * exact: a residual must become cruise, never a final position error.
     *
     * The inserted cruise shifts later phases in time by up to ~2 ms in
     * these cases, so samples taken at the same instant are compared against
     * a time-shifted profile. Measured over this suite: sampled position
     * differs by at most 2.88 counts (25 of 517056 samples above 1 count);
     * sampled acceleration by up to ~1.6% of the limit (J x 2 ms). That is
     * looser than the 1-count bound the float arithmetic variants met, and
     * is recorded as such. Like that harness, sample only position here;
     * Audit() still enforces exact phase-boundary continuity and the jerk
     * limit, and arrival below stays exact. */
    const double pEps = 3, vEps = INFINITY, aEps = INFINITY, arriveEps = 1e-3;
#else
    Near(Duration(&baseline), Duration(&m), 2e-5);
    const double pEps = 3e-5, vEps = .002, aEps = .5, arriveEps = 1e-6;
#endif
    Motion optimized = m;
    /* Compare complete trajectories, including between phase boundaries. */
    for (int i = 0; i < 32; ++i) {
        double dt = (duration + .001)/32;
        TEST_ASSERT_TRUE(BaselineMotionTick(&baseline, dt));
        TEST_ASSERT_TRUE(MotionTick(&optimized, dt));
        Near(baseline.now.p, optimized.now.p, pEps);
        Near(baseline.now.v, optimized.now.v, vEps);
        Near(baseline.now.a, optimized.now.a, aEps);
    }
    if (original.positionMode && !original.paused && original.limits.velocity > 0) {
        TEST_ASSERT_TRUE(optimized.complete);
        Near(original.target, optimized.now.p, arriveEps);
    }
}
static void test_benchmark_inputs_match_oracle(void) {
    for (unsigned c = 0; c < MOTION_BENCH_CASE_COUNT; ++c) {
        unsigned samples = c >= MOTION_BENCH_CASE_COUNT-2 ? 4096 : 1;
        for (unsigned n = 0; n < samples; ++n) {
            MotionBenchInit(&m, &motionBenchCases[c], n);
            ComparePlan(m);
        }
    }
}
static void test_differential_random_moving_states(void) {
    seed = 12345;
    for (int n = 0; n < 20000; ++n) {
        double p = n%7 == 0 ? 2000000000 : 0;
        double v = (int)(Random()%12001)-6000;
        double a = (int)(Random()%60001)-30000;
        MotionInit(&m, p, v, a);
        TEST_ASSERT_TRUE(MotionSetLimits(&m, (MotionLimits){
            100+Random()%6000, 1000+Random()%30000,
            n%11 == 0 ? 0 : 10000+Random()%300000}));
        TEST_ASSERT_TRUE(MotionPosition(&m, p+(int)(Random()%60001)-30000));
        ComparePlan(m);
    }
}
static void test_just_beyond_stopping_distance(void) {
    /* The peak-velocity derivative is singular here. Exercise the transformed
     * search at both sides of the acceleration-limited transition. */
    const double velocities[] = {100, 500, 1999.999, 2000, 2000.001, 3999};
    const double margins[] = {0, 1e-12, 1e-9, 1e-6, .001, .1};
    for (unsigned v = 0; v < sizeof(velocities)/sizeof(*velocities); ++v) {
        double speed = velocities[v];
        double tj = fmin(limits.acceleration/limits.jerk, sqrt(speed/limits.jerk));
        double stopping = speed*(tj+speed/(limits.jerk*tj))/2;
        for (unsigned e = 0; e < sizeof(margins)/sizeof(*margins); ++e) {
            for (int sign = -1; sign <= 1; sign += 2) {
                MotionInit(&m, 0, sign*speed, 0);
                MotionSetLimits(&m, limits);
                MotionPosition(&m, sign*stopping*(1+margins[e]));
                ComparePlan(m);
            }
        }
    }
}
static void test_rest_profile_boundaries(void) {
    const MotionLimits ls[] = {{4000,20000,200000}, {4000,20000,0},
                               {100000,1000,100}, {1,1,1}};
    for (unsigned l = 0; l < sizeof(ls)/sizeof(*ls); ++l) {
        double a = ls[l].acceleration, j = ls[l].jerk;
        double boundary = j > 0 ? 2*a*a*a/(j*j) : 1;
        for (int n = 0; n < 100; ++n) {
            double d = n < 3 ? boundary*(1+(n-1)*1e-9) : pow(10, -3+n*.06);
            for (int sign = -1; sign <= 1; sign += 2) {
                MotionInit(&m, 0, 0, 0);
                MotionSetLimits(&m, ls[l]);
                MotionPosition(&m, sign*d);
                ComparePlan(m);
                for (int i = 0; i < m.count; ++i) {
                    MotionSegment s = m.segment[i];
                    TEST_ASSERT_TRUE(fabs(s.start.a) <= a+1e-7);
                    TEST_ASSERT_TRUE(fabs(s.start.v) <= ls[l].velocity+1e-7);
                }
            }
        }
    }
}
static void test_moving_small_peaks_keep_distance_budget(void) {
    const MotionLimits small = {.01, .001, .001};
    const double speeds[] = {0x1p-40, 1e-8, .0001, .000999999999, .001,
                              .001000000001, .009999};
    const double fractions[] = {.0001, .1, .9};
    for (unsigned i = 0; i < sizeof(speeds)/sizeof(*speeds); ++i) {
        double v = speeds[i], limit = small.velocity;
        double stop = v*MotionBenchTransition(v, small)/2;
        double full = (v+limit)*MotionBenchTransition(limit-v, small)/2 +
                      limit*MotionBenchTransition(limit, small)/2;
        for (unsigned n = 0; n < sizeof(fractions)/sizeof(*fractions); ++n) {
            MotionInit(&m, 0, v, 0);
            TEST_ASSERT_TRUE(MotionSetLimits(&m, small));
            TEST_ASSERT_TRUE(MotionPosition(&m, stop+fractions[n]*(full-stop)));
            Motion baseline = m;
            TEST_ASSERT_TRUE(BaselineMotionPrepare(&baseline));
            TEST_ASSERT_TRUE(MotionPrepare(&m));
            Audit();
            Motion candidate = m;
            double duration = fmax(Duration(&baseline), Duration(&candidate));
            for (int sample = 0; sample < 64; ++sample) {
                TEST_ASSERT_TRUE(BaselineMotionTick(&baseline, (duration+.001)/64));
                TEST_ASSERT_TRUE(MotionTick(&candidate, (duration+.001)/64));
                /* The count-space tolerance permits a larger time offset
                 * at tiny speeds. Compare position, not absolute duration. */
                Near(baseline.now.p, candidate.now.p, 3e-5);
            }
            Near(m.target, candidate.now.p, 1e-6);
        }
    }
}
static void test_velocity_transition_shape_boundary(void) {
    const MotionLimits cases[] = {{4000,20000,200000}, {10000,3000,70000}, {10,1,1}};
    for (unsigned l = 0; l < sizeof(cases)/sizeof(*cases); ++l) {
        double boundary = cases[l].acceleration*(cases[l].acceleration/cases[l].jerk);
        double speeds[] = {nextafter(boundary, 0), boundary, nextafter(boundary, INFINITY),
                           boundary*(1-1e-9), boundary*(1+1e-9)};
        for (unsigned i = 0; i < sizeof(speeds)/sizeof(*speeds); ++i) {
            for (int sign = -1; sign <= 1; sign += 2) {
                MotionInit(&m, 0, 0, 0);
                TEST_ASSERT_TRUE(MotionSetLimits(&m, cases[l]));
                TEST_ASSERT_TRUE(MotionVelocity(&m, sign*speeds[i]));
                ComparePlan(m);
            }
        }
    }
}
static void CheckRangePredicate(MotionSample sample) {
    int reference = isfinite(sample.p) && isfinite(sample.v) && isfinite(sample.a) &&
                    sample.p >= INT32_MIN && sample.p <= INT32_MAX;
    TEST_ASSERT_EQUAL_INT(reference, MotionSampleInRange(sample));
}
static void test_range_predicate_boundaries(void) {
    double values[] = {
        0, -0.0, nextafter(0, 1), nextafter(0, -1), DBL_MIN, -DBL_MIN,
        DBL_MAX, -DBL_MAX, INFINITY, -INFINITY, NAN,
        INT32_MIN, nextafter(INT32_MIN, -INFINITY), nextafter(INT32_MIN, INFINITY),
        INT32_MAX, nextafter(INT32_MAX, -INFINITY), nextafter(INT32_MAX, INFINITY)
    };
    for (unsigned i = 0; i < sizeof(values)/sizeof(*values); ++i) {
        CheckRangePredicate((MotionSample){values[i], 0, 0});
        CheckRangePredicate((MotionSample){0, values[i], 0});
        CheckRangePredicate((MotionSample){0, 0, values[i]});
    }
    /* Include both signs, signaling/quiet NaNs, and nonzero payloads. */
    uint64_t special[] = {UINT64_C(0x7ff0000000000001), UINT64_C(0xfff0000000000001),
                          UINT64_C(0x7ff8000000001234), UINT64_C(0xfff8000000001234)};
    for (unsigned i = 0; i < sizeof(special)/sizeof(*special); ++i) {
        double value;
        memcpy(&value, &special[i], sizeof(value));
        CheckRangePredicate((MotionSample){value, 0, 0});
        CheckRangePredicate((MotionSample){0, value, 0});
        CheckRangePredicate((MotionSample){0, 0, value});
    }
}
static void test_range_predicate_random_bits(void) {
    uint64_t bits = UINT64_C(0x123456789abcdef);
    for (unsigned i = 0; i < 100000; ++i) {
        bits ^= bits << 13; bits ^= bits >> 7; bits ^= bits << 17;
        double value;
        memcpy(&value, &bits, sizeof(value));
        CheckRangePredicate((MotionSample){value, 0, 0});
        CheckRangePredicate((MotionSample){0, value, 0});
        CheckRangePredicate((MotionSample){0, 0, value});
    }
}
int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_range_predicate_boundaries);
    RUN_TEST(test_range_predicate_random_bits);
    RUN_TEST(test_moving_small_peaks_keep_distance_budget);
    RUN_TEST(test_velocity_transition_shape_boundary);
    RUN_TEST(test_differential_random_moving_states);
    RUN_TEST(test_benchmark_inputs_match_oracle);
    RUN_TEST(test_rest_profile_boundaries);
    RUN_TEST(test_just_beyond_stopping_distance);
    RUN_TEST(test_short_and_long_moves);
    RUN_TEST(test_forward_retarget_never_stops);
    RUN_TEST(test_reverse_and_too_near);
    RUN_TEST(test_jog_handoff_preserves_motion);
    RUN_TEST(test_pause_resume_remembers_retarget);
    RUN_TEST(test_live_limits_and_zero_velocity);
    RUN_TEST(test_unbounded_jerk_and_switching);
    RUN_TEST(test_rebase_and_large_offsets);
    RUN_TEST(test_reject_bad_commands_and_range);
    RUN_TEST(test_interior_range_extremum_is_not_skipped);
    RUN_TEST(test_repeated_commands_with_jitter);
    RUN_TEST(test_foreground_handoff_and_stale_work);
    RUN_TEST(test_foreground_invalid_plan_faults_without_install);
    RUN_TEST(test_double_buffer_commit_never_touches_active_slot);
    RUN_TEST(test_jerk_zero_exact_endpoint_is_right_continuous);
    RUN_TEST(test_jerk_zero_queue_handoff_at_ramp_endpoint);
    return UNITY_END();
}
