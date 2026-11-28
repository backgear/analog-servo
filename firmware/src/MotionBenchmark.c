/* Standalone CPU benchmark, NOT motor/servo validation. Never configures
 * GPIO, DAC, PWM, USB, or the control ISR. Physical amplifier must be disabled
 * before flashing: reset leaves motor pins high impedance, not driven safe.
 * Read motionBenchmark through SWD; normal firmware excludes this code. */
#ifdef MOTION_BENCHMARK_STANDALONE
#include "main.h"
#include "Motion.h"
#include "MotionDiagnostics.h"
#include <string.h>
#include "../test/support/MotionBaseline.c"
#include "../test/support/MotionBenchCases.h"

#if !defined(STM32L152xE) || SYSCLK_HZ != 32000000
#error "This CPU-only benchmark supports the L152 at its rated 32 MHz"
#endif
#define BENCH_REPEATS MOTION_BENCH_SAMPLES
#define BENCH_DONE 0x4d4f544eU
/* All fields are uint32_t; tools/read_motion_benchmark.py decodes the dump. */
typedef struct {
    uint32_t min, max, total, failures;
} BenchTiming;
typedef struct {
    uint32_t magic, hz, repeats, count, state;
    BenchTiming cases[MOTION_BENCH_CASE_COUNT][2]; /* baseline, optimized */
    uint32_t checksum;
} BenchResult;
volatile BenchResult motionBenchmark;
volatile uint32_t motionBenchmarkDigests[2];
volatile uint32_t motionBenchmarkAuditFailures;
/* Fifteen uint32_t words per case; separate from the stable timing layout. */
typedef struct {
    uint32_t worstSample[2];
    MotionDiagnostics solve;
    uint32_t cycles[7];
} BenchDetail;
volatile BenchDetail motionBenchmarkDetails[MOTION_BENCH_CASE_COUNT];
extern MotionDiagnostics motionDiagnostics;
extern volatile uint32_t motionDiagnosticCycles[7];
int DiagnosticMotionPrepare(Motion *m);
static Motion benchMotion, diagnosticMotion;
/* Replay only new maxima, outside the timed region. Check that adding
 * diagnostics did not change the resulting plan. */
static void BenchReplay(unsigned c, unsigned n) {
    MotionBenchInit(&diagnosticMotion, &motionBenchCases[c], n);
    memset(&motionDiagnostics, 0, sizeof(motionDiagnostics));
    for (int i = 0; i < 7; ++i) motionDiagnosticCycles[i] = 0;
    if (!DiagnosticMotionPrepare(&diagnosticMotion) ||
        memcmp(&diagnosticMotion, &benchMotion, sizeof(Motion)))
        ++motionBenchmarkAuditFailures;
    motionBenchmarkDetails[c].solve = motionDiagnostics;
    for (int i = 0; i < 7; ++i)
        motionBenchmarkDetails[c].cycles[i] = motionDiagnosticCycles[i];
}
/* Untimed consistency checks. Bitwise digests must repeat across resets. */
static void BenchAudit(int solver) {
    uint32_t hash = motionBenchmarkDigests[solver];
    motionBenchmarkAuditFailures += MotionBenchAudit(&benchMotion, &hash);
    motionBenchmarkDigests[solver] = hash;
}

void Error_Handler(void) {
    motionBenchmark.state = 0xffffffffU;
    __disable_irq();
    while (1) { __NOP(); }
}
void SysTick_Handler(void) { HAL_IncTick(); }
/* Match the production clocks and flash wait states, but initialize no IO. */
static void BenchClock(void) {
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (__HAL_PWR_GET_FLAG(PWR_FLAG_VOS) != RESET) { }
    /* This bench board has no ST-LINK MCO connected. Match the detached
     * production board's HSI source: 16 MHz x6 /3 = nominal 32 MHz. */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLMUL = RCC_PLL_MUL6;
    osc.PLL.PLLDIV = RCC_PLL_DIV3;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_1) != HAL_OK) Error_Handler();
}
int main(void) {
    HAL_Init();
    BenchClock();
    /* Isolate CPU work from ISR load. This measures planner cost, not an
     * end-to-end realtime scheduling guarantee with the servo running. */
    __disable_irq();
    SysTick->CTRL = 0;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    motionBenchmark.hz = HAL_RCC_GetHCLKFreq();
    motionBenchmark.repeats = BENCH_REPEATS;
    motionBenchmark.count = MOTION_BENCH_CASE_COUNT;
    motionBenchmarkDigests[0] = motionBenchmarkDigests[1] = 2166136261U;
    for (unsigned c = 0; c < MOTION_BENCH_CASE_COUNT; ++c) {
        motionBenchmark.state = c+1;
        for (int k = 0; k < 2; ++k)
            motionBenchmark.cases[c][k].min = UINT32_MAX;
        for (int n = 0; n < BENCH_REPEATS; ++n) {
            for (int k = 0; k < 2; ++k) {
                int solver = k^(n&1);
                MotionBenchInit(&benchMotion, &motionBenchCases[c], n);
                __DSB(); __ISB();
                uint32_t start = DWT->CYCCNT;
                int ok = solver ? MotionPrepare(&benchMotion) : BaselineMotionPrepare(&benchMotion);
                uint32_t elapsed = DWT->CYCCNT-start;
                volatile BenchTiming *r = &motionBenchmark.cases[c][solver];
                if (elapsed < r->min) r->min = elapsed;
                if (elapsed > r->max) {
                    r->max = elapsed;
                    motionBenchmarkDetails[c].worstSample[solver] = n;
                    if (solver) BenchReplay(c, n);
                }
                r->total += elapsed;
                if (!ok) ++r->failures;
                motionBenchmark.checksum += benchMotion.count;
                BenchAudit(solver);
            }
        }
    }
    motionBenchmark.state = 0;
    __DMB();
    motionBenchmark.magic = BENCH_DONE; /* publish last */
    while (1) { __NOP(); }
}
#endif
