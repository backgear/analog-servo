/* Host-only work-count regression. Build MotionReference.c with
 * -DMOTION_DIAGNOSTICS; no DWT instrumentation or HAL is needed. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Motion.h"
#include "MotionDiagnostics.h"
#include "MotionBenchCases.h"
int main(void) {
    unsigned maximum = 0, worstCase = 0, worstSample = 0;
    for (unsigned c = 0; c < MOTION_BENCH_CASE_COUNT; ++c) {
        for (unsigned n = 0; n < MOTION_BENCH_SAMPLES; ++n) {
            Motion m;
            MotionBenchInit(&m, &motionBenchCases[c], n);
            memset(&motionDiagnostics, 0, sizeof(motionDiagnostics));
            assert(MotionPrepare(&m));
            uint32_t hash = 2166136261U;
            assert(!MotionBenchAudit(&m, &hash));
            if (motionDiagnostics.iterations > maximum) {
                maximum = motionDiagnostics.iterations;
                worstCase = c; worstSample = n;
            }
            /* These inputs previously lost near-converged Newton steps to
             * the periodic midpoint rule. Keep the residual tolerance. */
            if (c == MOTION_BENCH_CASE_COUNT-1 && (n == 178 || n == 36))
                assert(motionDiagnostics.iterations <= 8);
        }
    }
    /* The shared workload currently needs at most nine host iterations.
     * Leave rounding margin, but catch a return to long fallback chains. */
    assert(maximum <= 12);
    printf("max iterations=%u case=%s sample=%u\n", maximum,
           motionBenchCases[worstCase].name, worstSample);
    return 0;
}
