/* Profile the optimized planner with the shared hardware workload and audits.
 * Baseline comparison is opt-in. Only MotionPrepare is counted. */
#include "Motion.h"
#ifndef BENCH_COMPARE_BASELINE
#define BENCH_COMPARE_BASELINE 0
#endif
#if BENCH_COMPARE_BASELINE
#include "MotionBaseline.c"
#endif
#include "MotionBenchCases.h"
void semi_puts(const char *);
__attribute__((noinline)) void mark_begin(void) { __asm__ volatile("" ::: "memory"); }
__attribute__((noinline)) void mark_end(void) { __asm__ volatile("" ::: "memory"); }
#ifndef BENCH_CASE
#error "Select one shared workload case with BENCH_CASE"
#endif
#ifndef BENCH_DIGEST_0
#define BENCH_DIGEST_0 2166136261U
#define BENCH_DIGEST_1 2166136261U
#endif
static Motion motion;
static void PutUnsigned(uint32_t value) {
    char text[11];
    unsigned i = sizeof(text)-1;
    text[i] = 0;
    do { text[--i] = '0'+value%10; value /= 10; } while (value);
    semi_puts(&text[i]);
}
int main(void) {
    uint32_t digests[2] = {BENCH_DIGEST_0, BENCH_DIGEST_1};
    /* The host passes the preceding case's digests to preserve the hardware
     * workload's cumulative audit hashes across separate QEMU processes. */
    for (unsigned c = BENCH_CASE; c < BENCH_CASE + 1; ++c) {
        for (unsigned solver = !BENCH_COMPARE_BASELINE; solver < 2; ++solver) {
            semi_puts(motionBenchCases[c].name);
            semi_puts(solver ? "-candidate " : "-baseline ");
            PutUnsigned(MOTION_BENCH_SAMPLES);
            semi_puts("\n");
            for (unsigned n = 0; n < MOTION_BENCH_SAMPLES; ++n) {
                MotionBenchInit(&motion, &motionBenchCases[c], n);
                mark_begin();
#if BENCH_COMPARE_BASELINE
                int ok = solver ? MotionPrepare(&motion) : BaselineMotionPrepare(&motion);
#else
                int ok = MotionPrepare(&motion);
#endif
                mark_end();
                if (!ok || MotionBenchAudit(&motion, &digests[solver])) return 2;
            }
        }
    }
    semi_puts("# bench "); PutUnsigned(BENCH_CASE);
    semi_puts(" "); PutUnsigned(MOTION_BENCH_SAMPLES);
    for (unsigned k = 0; k < 2; ++k) { semi_puts(" "); PutUnsigned(digests[k]); }
    semi_puts("\n");
    return 0;
}
