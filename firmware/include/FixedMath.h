#ifndef FIXED_MATH_H
#define FIXED_MATH_H
#include <stdint.h>
/* x / 2^shift, truncating toward zero like C's '/'; shift must be 0..62.
 * A runtime power-of-two divisor otherwise calls __aeabi_ldivmod on M3.
 * Arithmetic shift rounds negatives down, so bias them before shifting.
 * Uses the ARM/GCC arithmetic right-shift convention for signed integers.
 * H. S. Warren, Hacker's Delight, 2nd ed., 10-1, Signed Division by a
 * Known Power of 2; https://en.wikipedia.org/wiki/Arithmetic_shift
 * (Non-equivalence of arithmetic right shift and division). */
static inline int64_t DivPow2TowardZero64(int64_t x, unsigned shift) {
    int64_t bias = (x >> 63) & (((int64_t)1 << shift) - 1);
    return (x + bias) >> shift;
}
#endif
