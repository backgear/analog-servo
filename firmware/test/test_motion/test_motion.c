#include <unity.h>
#include <math.h>
#include <limits.h>
#include "Motion.h"
#include "MotionQueue.h"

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
static void test_farther_target_preserves_acceleration_and_cruise_prefix(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        for (int cruising = 0; cruising <= 1; ++cruising) {
            Init(); MotionPosition(&m, sign*10000); Run(cruising ? 600 : 173);
            Motion unchanged = m;
            MotionPosition(&m, sign*18000);
            TEST_ASSERT_TRUE(MotionPrepare(&m)); Audit();
            for (int i = 0; i < 1000; ++i) {
                TEST_ASSERT_TRUE(MotionTick(&unchanged, .001)); Tick(.001);
                Near(unchanged.now.p, m.now.p, 1e-6);
                Near(unchanged.now.v, m.now.v, 1e-6);
                Near(unchanged.now.a, m.now.a, 1e-6);
            }
            Finish(sign*18000);
        }
    }
}
static void test_extension_does_not_keep_incompatible_old_limits(void) {
    Init(); MotionPosition(&m, 10000); Run(173);
    MotionLimits low = limits; low.acceleration = 5000; low.jerk = 50000;
    MotionSetLimits(&m, low); MotionPosition(&m, 18000);
    TEST_ASSERT_TRUE(MotionPrepare(&m)); Audit(); Finish(18000);
    /* An old J=0 braking phase has acceleration jumps, even if every old
     * phase individually has jerk=0. It cannot survive a finite-J request. */
    Init(); MotionLimits trapezoid = limits; trapezoid.jerk = 0;
    MotionSetLimits(&m, trapezoid); MotionPosition(&m, 10000); Run(600);
    MotionSetLimits(&m, limits); MotionPosition(&m, 18000);
    TEST_ASSERT_TRUE(MotionPrepare(&m)); Audit(); Finish(18000);
    /* A cruise already passed cannot be extended after braking begins. */
    Init(); MotionPosition(&m, 10000); Run(2600);
    TEST_ASSERT_TRUE(m.now.a < 0 && m.now.v > 0);
    MotionPosition(&m, 18000); Tick(.001); Finish(18000);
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
static void test_noisy_velocity_updates_do_not_cancel_useful_acceleration(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        Init();
        for (int i = 0; i < 250; ++i) {
            MotionVelocity(&m, sign*(3500+100*(i%2)));
            Tick(.001);
        }
        TEST_ASSERT_TRUE(sign*m.now.v > 3000);
        MotionVelocity(&m, sign*3500); Run(1000);
        Near(sign*3500, m.now.v, 1e-6); Near(0, m.now.a, 1e-6);
    }
}
static void test_noisy_velocity_updates_keep_braking(void) {
    Init(); MotionVelocity(&m, 3500); Run(500);
    for (int i = 0; i < 250; ++i) {
        MotionVelocity(&m, 100*(i%2)); Tick(.001);
    }
    TEST_ASSERT_TRUE(m.now.v < 500);
    MotionVelocity(&m, 0); Run(1000);
    Near(0, m.now.v, 1e-6); Near(0, m.now.a, 1e-6);
}
static void test_close_velocity_target_allows_unavoidable_overshoot(void) {
    Init(); MotionInit(&m, 0, 500, 10000); MotionSetLimits(&m, limits);
    MotionVelocity(&m, 501);
    double peak = m.now.v;
    for (int i = 0; i < 2000; ++i) { Tick(.001); peak = fmax(peak, m.now.v); }
    TEST_ASSERT_TRUE(peak > 511);
    Near(501, m.now.v, 1e-6); Near(0, m.now.a, 1e-6);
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
    TEST_ASSERT_TRUE(q.active.now.v > 0 && q.active.now.a > 0);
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
    for (int i = 0; i < 10000 && !q.active.complete; ++i) {
        MotionSample old = q.active.now;
        uint32_t delta = i%2 ? 65000 : 79000;
        cycle += delta;
        TEST_ASSERT_TRUE(MotionQueueTick(&q, cycle, hz));
        TEST_ASSERT_TRUE(fabs(q.active.now.a-old.a) <= limits.jerk*delta/hz+1e-5);
        if (!q.active.complete) TEST_ASSERT_TRUE(q.active.now.v > 0);
    }
    TEST_ASSERT_TRUE(q.active.complete);
    Near(20000, q.active.now.p, 1e-6);
    TEST_ASSERT_FALSE(MotionQueueTake(&q, &work, lead));
    r.target = -100; MotionQueueRequest(&q, r);
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, lead));
    TEST_ASSERT_TRUE(MotionQueuePrepare(&work, hz));
    MotionQueueReset(&q, 123, cycle);
    TEST_ASSERT_FALSE(MotionQueueCommit(&q, &work, cycle));
    Near(123, q.active.now.p, 0);
}
static void test_foreground_invalid_plan_faults_without_install(void) {
    MotionQueue q = {0}; MotionWork work;
    MotionQueueReset(&q, 0, 0);
    MotionQueueRequest(&q, (MotionRequest){{1, 0, 1}, 1000, 1, 0});
    TEST_ASSERT_TRUE(MotionQueueTake(&q, &work, 32000));
    TEST_ASSERT_FALSE(MotionQueuePrepare(&work, 1000000));
    TEST_ASSERT_TRUE(MotionQueueCommit(&q, &work, 0));
    TEST_ASSERT_FALSE(MotionQueueTick(&q, 1000, 1000000));
    Near(0, q.active.now.p, 0);
}
int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_short_and_long_moves);
    RUN_TEST(test_forward_retarget_never_stops);
    RUN_TEST(test_farther_target_preserves_acceleration_and_cruise_prefix);
    RUN_TEST(test_extension_does_not_keep_incompatible_old_limits);
    RUN_TEST(test_reverse_and_too_near);
    RUN_TEST(test_noisy_velocity_updates_do_not_cancel_useful_acceleration);
    RUN_TEST(test_noisy_velocity_updates_keep_braking);
    RUN_TEST(test_close_velocity_target_allows_unavoidable_overshoot);
    RUN_TEST(test_jog_handoff_preserves_motion);
    RUN_TEST(test_pause_resume_remembers_retarget);
    RUN_TEST(test_live_limits_and_zero_velocity);
    RUN_TEST(test_unbounded_jerk_and_switching);
    RUN_TEST(test_rebase_and_large_offsets);
    RUN_TEST(test_reject_bad_commands_and_range);
    RUN_TEST(test_repeated_commands_with_jitter);
    RUN_TEST(test_foreground_handoff_and_stale_work);
    RUN_TEST(test_foreground_invalid_plan_faults_without_install);
    return UNITY_END();
}
