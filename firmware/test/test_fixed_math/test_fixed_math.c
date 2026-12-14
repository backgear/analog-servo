#include <unity.h>
#include <stdint.h>
#include <limits.h>
#include "FixedMath.h"
void setUp(void) {}
void tearDown(void) {}
static void test_divide_edges(void) {
    const int64_t values[] = {INT64_MIN, INT64_MIN+1, -65537, -257, -17, -1,
                             0, 1, 17, 257, 65537, INT64_MAX-1, INT64_MAX};
    for (unsigned shift = 0; shift <= 62; ++shift) {
        int64_t divisor = INT64_C(1) << shift;
        for (unsigned i = 0; i < sizeof(values)/sizeof(*values); ++i)
            TEST_ASSERT_TRUE(values[i]/divisor == DivPow2TowardZero64(values[i], shift));
    }
}
static void test_divide_randomized(void) {
    uint64_t state = UINT64_C(0x746f727175652121);
    for (unsigned i = 0; i < 100000; ++i) {
        state ^= state << 13; state ^= state >> 7; state ^= state << 17;
        int64_t x = (int64_t)state;
        unsigned shift = i%63;
        TEST_ASSERT_TRUE(x/(INT64_C(1) << shift) == DivPow2TowardZero64(x, shift));
    }
}
int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_divide_edges);
    RUN_TEST(test_divide_randomized);
    return UNITY_END();
}
