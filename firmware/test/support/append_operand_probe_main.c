/* Capture Append operands and audit every shared case without changing limits.
 * Build as a separate host executable, never as firmware or a unit-test main. */
#include <stdio.h>
#include <math.h>
#include "Motion.h"
#include "MotionBenchCases.h"
#if MOTION_TRACE_APPEND_ADDS
extern const char *motionAppendTraceCase;
extern unsigned motionAppendTraceSample;
#endif
int main(void) {
    unsigned errors = 0;
    puts("case\tfailed_plans\taudit_failures\tmax_position_error\tmax_velocity_error\tmax_jerk_limited_acceleration_error");
    for (unsigned c = 0; c < MOTION_BENCH_CASE_COUNT; ++c) {
        unsigned failed = 0, failures = 0;
        double pError = 0, vError = 0, aError = 0;
        uint32_t digest = 2166136261U;
        for (unsigned n = 0; n < MOTION_BENCH_SAMPLES; ++n) {
            Motion m;
#if MOTION_TRACE_APPEND_ADDS
            motionAppendTraceCase = motionBenchCases[c].name;
            motionAppendTraceSample = n;
#endif
            MotionBenchInit(&m, &motionBenchCases[c], n);
            if (!MotionPrepare(&m)) { ++failed; continue; }
            failures += MotionBenchAudit(&m, &digest);
            for (int i = 0; i < m.count; ++i) {
                MotionSegment s = m.segment[i];
                double t = s.seconds;
                MotionSample next = i+1 == m.count ? m.end : m.segment[i+1].start;
                double p = s.start.p+s.start.v*t+s.start.a*t*t/2+s.jerk*t*t*t/6;
                double v = s.start.v+s.start.a*t+s.jerk*t*t/2;
                double a = s.start.a+s.jerk*t;
                pError = fmax(pError, fabs(p-next.p));
                vError = fmax(vError, fabs(v-next.v));
                if (m.limits.jerk > 0) aError = fmax(aError, fabs(a-next.a));
            }
        }
        errors += failed + failures;
        printf("%s\t%u\t%u\t%.12g\t%.12g\t%.12g\n",
               motionBenchCases[c].name, failed, failures, pError, vError, aError);
    }
    return errors != 0;
}
