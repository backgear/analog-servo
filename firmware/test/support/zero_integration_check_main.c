/* Host-only property check of the actual private Append integrator. Including
 * its source keeps test entry points out of the production API. */
#include <stdio.h>
#include <inttypes.h>
#ifndef ANALOG_SERVO_NATIVE_TEST
#error "This integration property check is host-only"
#endif
#if !MOTION_ZERO_INTEGRATE
#error "Enable the zero-term candidate, not the reference alias"
#endif
#include "../../src/MotionReference.c"

static unsigned trials, failures;
static double Value(uint64_t bits) {
    double x;
    memcpy(&x, &bits, sizeof(x));
    return x;
}
static uint64_t Random(uint64_t *state) {
    *state ^= *state << 13; *state ^= *state >> 7; *state ^= *state << 17;
    return *state;
}
static int Same(double a, double b) {
    return (isnan(a) && isnan(b)) || MotionF64Bits(a) == MotionF64Bits(b);
}
static void Check(MotionSample start, double jerk, double seconds) {
    MotionSample want = Integrate(start, jerk, seconds);
    MotionSample got = IntegrateAppend(start, jerk, seconds);
    ++trials;
    if (Same(want.p, got.p) && Same(want.v, got.v) && Same(want.a, got.a)) return;
    if (++failures > 8) return;
    fprintf(stderr, "case %u: p=%a v=%a a=%a j=%a t=%a\n", trials,
            start.p, start.v, start.a, jerk, seconds);
    fprintf(stderr, "want %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n",
            MotionF64Bits(want.p), MotionF64Bits(want.v), MotionF64Bits(want.a));
    fprintf(stderr, "got  %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n",
            MotionF64Bits(got.p), MotionF64Bits(got.v), MotionF64Bits(got.a));
}
int main(void) {
    double values[] = {
        -0.0, 0.0, Value(1), Value(UINT64_C(0x8000000000000001)),
        DBL_MIN, -DBL_MIN, 1, -1, DBL_MAX, -DBL_MAX, INFINITY, -INFINITY,
        Value(UINT64_C(0x7ff8000000001234)), Value(UINT64_C(0xfff8000000001234)),
        Value(UINT64_C(0x7ff0000000000001)), Value(UINT64_C(0xfff0000000000001))
    };
    double positions[] = {-0.0, 0.0, -1, 1, -DBL_MAX, DBL_MAX};
    double times[] = {Value(1), DBL_MIN, 0x1p-500, 1.0/3, 1, 2, 0x1p500, DBL_MAX};
    unsigned count = sizeof(values)/sizeof(*values);
    for (unsigned p = 0; p < sizeof(positions)/sizeof(*positions); ++p)
        for (unsigned v = 0; v < count; ++v)
            for (unsigned a = 0; a < count; ++a)
                for (unsigned j = 0; j < count; ++j)
                    for (unsigned t = 0; t < sizeof(times)/sizeof(*times); ++t)
                        Check((MotionSample){positions[p], values[v], values[a]}, values[j], times[t]);
    uint64_t state = UINT64_C(0x123456789abcdef);
    for (unsigned i = 0; i < 100000; ++i) {
        MotionSample s;
        s.p = Value(Random(&state));
        s.v = Value(Random(&state));
        s.a = Value(Random(&state));
        double j = Value(Random(&state));
        uint64_t t = Random(&state) & UINT64_C(0x7fffffffffffffff);
        if (t >= UINT64_C(0x7ff0000000000000)) t &= ~UINT64_C(0x0010000000000000);
        if (!t) t = 1;
        Check(s, j, Value(t));
        s.a = i & 1 ? -0.0 : 0.0;
        Check(s, j, Value(t));
        j = i & 2 ? -0.0 : 0.0;
        Check(s, j, Value(t));
    }
    printf("Zero-term integration: %u samples, %u failures (NaN payloads/fenv excluded)\n",
           trials, failures);
    return failures != 0;
}
