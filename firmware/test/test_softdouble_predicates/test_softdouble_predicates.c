#include <unity.h>
#include <math.h>
#include "SoftDoublePredicates.h"
void setUp(void) {}
void tearDown(void) {}
static double Value(uint64_t bits) {
    double x;
    memcpy(&x, &bits, sizeof(x));
    return x;
}
static void Check(double a, double b) {
    TEST_ASSERT_EQUAL_INT(!!isfinite(a), MotionF64IsFinite(a));
    TEST_ASSERT_EQUAL_INT(a == 0, MotionF64IsZero(a));
    TEST_ASSERT_EQUAL_INT(a > 0, MotionF64Positive(a));
    TEST_ASSERT_EQUAL_INT(a >= 0, MotionF64Nonnegative(a));
    TEST_ASSERT_EQUAL_INT(a <= 0, MotionF64Nonpositive(a));
    TEST_ASSERT_EQUAL_INT(a < b, MotionF64Less(a, b));
    TEST_ASSERT_EQUAL_INT(a <= b, MotionF64LessEqual(a, b));
    TEST_ASSERT_EQUAL_INT(a == b, MotionF64Equal(a, b));
    int weak = (a >= 0 && b >= 0) || (a <= 0 && b <= 0);
    TEST_ASSERT_EQUAL_INT(weak, MotionF64SameWeakSign(a, b));
}
static void test_special_pairs(void) {
    const uint64_t bits[] = {
        0, UINT64_C(0x8000000000000000), 1, UINT64_C(0x8000000000000001),
        UINT64_C(0x000fffffffffffff), UINT64_C(0x800fffffffffffff),
        UINT64_C(0x0010000000000000), UINT64_C(0x8010000000000000),
        UINT64_C(0x3ff0000000000000), UINT64_C(0xbff0000000000000),
        UINT64_C(0x7fefffffffffffff), UINT64_C(0xffefffffffffffff),
        UINT64_C(0x7ff0000000000000), UINT64_C(0xfff0000000000000),
        UINT64_C(0x7ff8000000001234), UINT64_C(0xfff8000000001234),
        UINT64_C(0x7ff0000000000001), UINT64_C(0xfff0000000000001)
    };
    for (unsigned i = 0; i < sizeof(bits)/sizeof(*bits); ++i)
        for (unsigned j = 0; j < sizeof(bits)/sizeof(*bits); ++j)
            Check(Value(bits[i]), Value(bits[j]));
}
static uint64_t Random(uint64_t *state) {
    *state ^= *state << 13; *state ^= *state >> 7; *state ^= *state << 17;
    return *state;
}
static void test_random_pairs(void) {
    uint64_t state = UINT64_C(0x123456789abcdef);
    for (unsigned i = 0; i < 100000; ++i) {
        double a = Value(Random(&state)), b = Value(Random(&state));
        Check(a, b);
        Check(a, 0.0); Check(-0.0, b);
    }
}
static void test_adjacent_values(void) {
    double values[] = {-INFINITY, -DBL_MAX, -2147483648.0, -1, -DBL_MIN,
                       -0.0, 0.0, DBL_MIN, 1, 2147483647.0, DBL_MAX, INFINITY};
    for (unsigned i = 0; i < sizeof(values)/sizeof(*values); ++i) {
        double x = values[i];
        Check(x, x);
        Check(x, nextafter(x, -INFINITY));
        Check(x, nextafter(x, INFINITY));
        Check(nextafter(x, -INFINITY), x);
        Check(nextafter(x, INFINITY), x);
    }
}
static void CheckInside(double x, double lo, double hi) {
    int expected = isfinite(x) && !(x <= lo) && !(hi <= x);
    TEST_ASSERT_EQUAL_INT(expected, MotionF64FiniteInside(x, lo, hi));
}
static void test_finite_inside(void) {
    double values[] = {
        -INFINITY, -DBL_MAX, -1, -DBL_MIN, Value(UINT64_C(0x8000000000000001)),
        -0.0, 0.0, Value(1), DBL_MIN, 1, DBL_MAX, INFINITY,
        Value(UINT64_C(0x7ff8000000001234)), Value(UINT64_C(0xfff8000000001234)),
        Value(UINT64_C(0x7ff0000000000001)), Value(UINT64_C(0xfff0000000000001))
    };
    unsigned count = sizeof(values)/sizeof(*values);
    for (unsigned i = 0; i < count; ++i)
        for (unsigned j = 0; j < count; ++j)
            for (unsigned k = 0; k < count; ++k)
                CheckInside(values[i], values[j], values[k]);
    uint64_t state = UINT64_C(0x987654321fedcba);
    for (unsigned i = 0; i < 100000; ++i) {
        double x = Value(Random(&state));
        double lo = Value(Random(&state));
        double hi = Value(Random(&state));
        CheckInside(x, lo, hi);
        CheckInside(nextafter(lo, INFINITY), lo, hi);
        CheckInside(nextafter(hi, -INFINITY), lo, hi);
    }
}
int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_special_pairs);
    RUN_TEST(test_random_pairs);
    RUN_TEST(test_adjacent_values);
    RUN_TEST(test_finite_inside);
    return UNITY_END();
}
