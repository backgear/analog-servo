#pragma once
/* Reject nonfinite samples and positions outside the signed count range
 * without calling soft-double classification or comparison helpers. */
#include "Motion.h"
#include <float.h>
#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(double) == sizeof(uint64_t) && FLT_RADIX == 2 &&
               DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024,
               "Motion range checks require IEEE-754 binary64 doubles");

static inline int MotionSampleInRange(MotionSample sample) {
    uint64_t p, v, a;
    memcpy(&p, &sample.p, sizeof(p));
    memcpy(&v, &sample.v, sizeof(v));
    memcpy(&a, &sample.a, sizeof(a));
    const uint64_t exponent = UINT64_C(0x7ff0000000000000);
    if ((v & exponent) == exponent || (a & exponent) == exponent) return 0;
    /* Magnitude bits sort numerically, including zeros and subnormals.
     * The negative endpoint allows 2^31; the positive one only 2^31-1.
     * Infinities and all NaNs exceed either bound, so p needs no separate
     * finite check. Do not round or truncate fractional positions here. */
    uint64_t bound = p >> 63 ? UINT64_C(0x41e0000000000000) :
                               UINT64_C(0x41dfffffffc00000);
    return (p & UINT64_C(0x7fffffffffffffff)) <= bound;
}
