#include <unity.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "MotionRoots.h"
void setUp(void) {}
void tearDown(void) {}
static void Check(double x) {
    double s = MotionSqrt(x), c = MotionCbrt(x);
    double reciprocal = MotionReciprocalSqrt(x);
    TEST_ASSERT_TRUE(isfinite(reciprocal) && reciprocal > 0);
    TEST_ASSERT_TRUE(fabs(reciprocal/(1/sqrt(x))-1) <= 2e-14);
    TEST_ASSERT_TRUE(fabs(x*reciprocal/sqrt(x)-1) <= 2e-14);
    TEST_ASSERT_TRUE(isfinite(s) && s > 0);
    TEST_ASSERT_TRUE(isfinite(c) && c > 0);
    TEST_ASSERT_TRUE(fabs(s/sqrt(x)-1) <= 2e-14);
    TEST_ASSERT_TRUE(fabs(c/cbrt(x)-1) <= 2e-14);
    TEST_ASSERT_TRUE(fabs(MotionCbrt(-x)/cbrt(-x)-1) <= 2e-14);
}
static void test_entire_exponent_range(void) {
    uint64_t random = UINT64_C(0x123456789abcdef0);
    for (unsigned e = 1; e < 2047; ++e) {
        for (unsigned i = 0; i < 16; ++i) {
            random ^= random << 13; random ^= random >> 7; random ^= random << 17;
            uint64_t bits = ((uint64_t)e << 52) | (random & UINT64_C(0xfffffffffffff));
            double x; memcpy(&x, &bits, sizeof(x)); Check(x);
        }
    }
}
static void test_subnormal_and_boundary_inputs(void) {
    Check(DBL_MIN); Check(DBL_MAX); Check(0x1p-1074);
    for (int i = -1074; i < 1024; i += 7) Check(ldexp(1.0, i));
    for (int i = 1; i < 10000; ++i) Check(i/37.0);
}
static void test_special_values(void) {
    TEST_ASSERT_TRUE(signbit(MotionSqrt(-0.0)));
    TEST_ASSERT_TRUE(signbit(MotionCbrt(-0.0)));
    TEST_ASSERT_TRUE(isnan(MotionSqrt(-1)));
    TEST_ASSERT_TRUE(isnan(MotionSqrt(NAN)));
    TEST_ASSERT_TRUE(isnan(MotionCbrt(NAN)));
    TEST_ASSERT_TRUE(isinf(MotionSqrt(INFINITY)));
    TEST_ASSERT_TRUE(isinf(MotionCbrt(INFINITY)));
    TEST_ASSERT_TRUE(MotionCbrt(-INFINITY) == -INFINITY);
    TEST_ASSERT_TRUE(isinf(MotionReciprocalSqrt(0.0)));
    TEST_ASSERT_TRUE(isinf(MotionReciprocalSqrt(-0.0)));
    TEST_ASSERT_TRUE(signbit(MotionReciprocalSqrt(-0.0)));
    TEST_ASSERT_TRUE(isnan(MotionReciprocalSqrt(-1)));
    TEST_ASSERT_TRUE(isnan(MotionReciprocalSqrt(NAN)));
    TEST_ASSERT_TRUE(MotionReciprocalSqrt(INFINITY) == 0);
}
int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_entire_exponent_range);
    RUN_TEST(test_subnormal_and_boundary_inputs);
    RUN_TEST(test_special_values);
    return UNITY_END();
}
