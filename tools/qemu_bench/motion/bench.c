/* The same cases, sample indices, solvers, and untimed audits as hardware.
 * Only MotionPrepare is counted. QEMU runs each solver's samples contiguously
 * for trace grouping; hardware alternates solver order to reduce order bias. */
#include "Motion.h"
#include "MotionBaseline.c"
#include "MotionBenchCases.h"
void semi_puts(const char *);
__attribute__((noinline)) void mark_begin(void) { __asm__ volatile("" ::: "memory"); }
__attribute__((noinline)) void mark_end(void) { __asm__ volatile("" ::: "memory"); }
static Motion motion;
static void PutUnsigned(uint32_t value) {
    char text[11];
    unsigned i = sizeof(text)-1;
    text[i] = 0;
    do { text[--i] = '0'+value%10; value /= 10; } while (value);
    semi_puts(&text[i]);
}
int main(void) {
    uint32_t digests[2] = {2166136261U, 2166136261U};
    for (unsigned c = 0; c < MOTION_BENCH_CASE_COUNT; ++c) {
        for (unsigned solver = 0; solver < 2; ++solver) {
            semi_puts(motionBenchCases[c].name);
            semi_puts(solver ? "-candidate " : "-baseline ");
            PutUnsigned(MOTION_BENCH_SAMPLES);
            semi_puts("\n");
            for (unsigned n = 0; n < MOTION_BENCH_SAMPLES; ++n) {
                MotionBenchInit(&motion, &motionBenchCases[c], n);
                mark_begin();
                int ok = solver ? MotionPrepare(&motion) : BaselineMotionPrepare(&motion);
                mark_end();
                if (!ok || MotionBenchAudit(&motion, &digests[solver])) return 2;
            }
        }
    }
    semi_puts("# bench "); PutUnsigned(MOTION_BENCH_CASE_COUNT);
    semi_puts(" "); PutUnsigned(MOTION_BENCH_SAMPLES);
    for (unsigned k = 0; k < 2; ++k) { semi_puts(" "); PutUnsigned(digests[k]); }
    semi_puts("\n");
    return 0;
}
