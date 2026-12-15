#pragma once
/* Binary64 predicates. Results match C predicates, including
 * subnormals, signed zeros, and infinities. No floating exception flags are
 * raised for signaling NaNs: this is not an fenv-compatible libc replacement.
 * Requires IEEE binary64 with matching integer/floating word order (the ARM
 * and native test targets); the numeric-format assertions cannot prove the
 * storage layout of every exotic C implementation. Not bench-validated. */
#include <float.h>
#include <stdint.h>
#include <string.h>
_Static_assert(sizeof(double) == sizeof(uint64_t) && FLT_RADIX == 2 &&
               DBL_MANT_DIG == 53 && DBL_MAX_EXP == 1024,
               "Soft-double predicates require IEEE binary64");
static inline uint64_t MotionF64Bits(double x) {
    uint64_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return bits;
}
static inline int MotionF64IsFinite(double x) {
    return ((uint32_t)(MotionF64Bits(x) >> 32) & 0x7ff00000U) != 0x7ff00000U;
}
static inline int MotionF64IsZero(double x) {
    return (MotionF64Bits(x) & UINT64_C(0x7fffffffffffffff)) == 0;
}
/* Zero-bound comparisons avoid building a second sortable key. NaNs remain
 * unordered; sign-bit queries alone would incorrectly include negative zero. */
static inline int MotionF64Positive(double x) {
    uint64_t b = MotionF64Bits(x);
    return b != 0 && b <= UINT64_C(0x7ff0000000000000);
}
static inline int MotionF64Nonnegative(double x) {
    uint64_t b = MotionF64Bits(x);
    return b <= UINT64_C(0x7ff0000000000000) || b == UINT64_C(0x8000000000000000);
}
static inline int MotionF64Nonpositive(double x) {
    uint64_t b = MotionF64Bits(x);
    uint64_t magnitude = b & UINT64_C(0x7fffffffffffffff);
    return magnitude <= UINT64_C(0x7ff0000000000000) && (!magnitude || b >> 63);
}
/* Unsigned keys preserve numeric order except that the two zeros occupy
 * adjacent keys. The callers handle zero equality and reject NaNs first. */
static inline uint64_t MotionF64Key(uint64_t bits) {
    return bits >> 63 ? ~bits : bits ^ UINT64_C(0x8000000000000000);
}
static inline int MotionF64Less(double a, double b) {
    uint64_t aa = MotionF64Bits(a), bb = MotionF64Bits(b);
    uint64_t ma = aa & UINT64_C(0x7fffffffffffffff);
    uint64_t mb = bb & UINT64_C(0x7fffffffffffffff);
    if (ma > UINT64_C(0x7ff0000000000000) || mb > UINT64_C(0x7ff0000000000000)) return 0;
    return (ma | mb) != 0 && MotionF64Key(aa) < MotionF64Key(bb);
}
static inline int MotionF64LessEqual(double a, double b) {
    uint64_t aa = MotionF64Bits(a), bb = MotionF64Bits(b);
    uint64_t ma = aa & UINT64_C(0x7fffffffffffffff);
    uint64_t mb = bb & UINT64_C(0x7fffffffffffffff);
    if (ma > UINT64_C(0x7ff0000000000000) || mb > UINT64_C(0x7ff0000000000000)) return 0;
    return (ma | mb) == 0 || MotionF64Key(aa) <= MotionF64Key(bb);
}
/* Match isfinite(x) && !(x <= lo) && !(hi <= x), including unordered
 * bounds. Nonnegative finite bounds need only two raw-word comparisons:
 * negative/nonfinite candidates sort beyond hi and are rejected too. */
static inline int MotionF64FiniteInside(double x, double lo, double hi) {
    uint64_t xx = MotionF64Bits(x), ll = MotionF64Bits(lo), hh = MotionF64Bits(hi);
    if ((uint32_t)(ll >> 32) < 0x7ff00000U &&
        (uint32_t)(hh >> 32) < 0x7ff00000U)
        return ll < xx && xx < hh;
    return MotionF64IsFinite(x) && !MotionF64LessEqual(x, lo) && !MotionF64LessEqual(hi, x);
}
static inline int MotionF64Equal(double a, double b) {
    uint64_t aa = MotionF64Bits(a), bb = MotionF64Bits(b);
    uint64_t ma = aa & UINT64_C(0x7fffffffffffffff);
    uint64_t mb = bb & UINT64_C(0x7fffffffffffffff);
    return ma <= UINT64_C(0x7ff0000000000000) &&
           (aa == bb || (ma | mb) == 0);
}
static inline int MotionF64SameWeakSign(double a, double b) {
    uint64_t aa = MotionF64Bits(a), bb = MotionF64Bits(b);
    uint64_t ma = aa & UINT64_C(0x7fffffffffffffff);
    uint64_t mb = bb & UINT64_C(0x7fffffffffffffff);
    /* Unlike a finite-only API, this preserves the original predicate even
     * when an intermediate integration overflows or produces a NaN. */
    if (ma > UINT64_C(0x7ff0000000000000) || mb > UINT64_C(0x7ff0000000000000)) return 0;
    return !ma || !mb || ((aa ^ bb) >> 63) == 0;
}
