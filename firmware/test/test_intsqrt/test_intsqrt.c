/*
 * Native unit tests for the seeded-Newton integer square root (IntSqrt.c).
 * Exhaustive over the low 2^20 inputs, every perfect square neighbourhood
 * up to 2^32, and pseudo-random 64-bit inputs against a reference that
 * checks r^2 <= x < (r+1)^2 in 128-bit arithmetic. The full 2^32 sweep of
 * the normalized core lives in tools/qemu_bench/softmath/isqrt_check.c
 * (~40 s, too slow for every test run).
 * Run: pio test -e native -f test_intsqrt
 */
#include <unity.h>
#include "IntSqrt.h"
#include "Control.h"
#include "main.h"
#include "Encoder.h"
#include "Output.h"
#include "usart.h"
#include "usbd_cdc_composite_if.h"
#include "usbd_cdc_composite.h"

/* Unused in this suite -- exist only because [env:native]'s build_src_filter
 * is env-wide, so Control.c/Fault.c/Protocol.c (and everything they call
 * into) get linked into every test/test_* executable, this one included.
 * See platformio.ini and test_signal.c for the same pattern. */
void     OutputForceSafe(void) {}
ServoMode AppGetServoMode(void) { return SERVO_MODE_STEPDIR; }
int       AppSetServoMode(ServoMode m) { (void)m; return 0; }
int       AppGetEnabled(void) { return 0; }
void      AppSetEnabled(int e) { (void)e; }
int32_t   AppGetCommandedVelocity(void) { return 0; }
void      AppSetCommandedVelocity(int32_t v) { (void)v; }
int32_t   AppGetPositionCmd(void) { return 0; }
void      AppSetPositionCmd(int32_t t) { (void)t; }
static ConfigData sUnusedConfig;
const ConfigData *AppGetConfig(void) { return &sUnusedConfig; }
static FaultFreezeFrame sUnusedFreeze;
int                     AppFaultFreezeExists(void) { return 0; }
const FaultFreezeFrame *AppGetFaultFreeze(void) { return &sUnusedFreeze; }
void AppSetGains(int32_t p, int32_t kp, int32_t ki) { (void)p; (void)kp; (void)ki; }
void AppSetTorqueClamp(int32_t mn, int32_t mx) { (void)mn; (void)mx; }
void AppSetVelocityClamp(int32_t c) { (void)c; }
void AppSetRampAccel(int32_t a) { (void)a; }
void AppSetFollowingErrorConfig(int32_t limit, int hard) { (void)limit; (void)hard; }
void AppSetSustainedCurrentConfig(int32_t minTorque, int32_t windowTicks) { (void)minTorque; (void)windowTicks; }
void AppSetZeroTrim(int32_t trim) { (void)trim; }
void    AppSetAnalogVelocityConfig(int32_t scaleQ8, int32_t hysteresisCounts) { (void)scaleQ8; (void)hysteresisCounts; }
int32_t AppGetAnalogRawAdc(void) { return 0; }
int     AppGetAnalogReversed(void) { return 0; }
int     AppGetHwEnableAsserted(void) { return 1; }
OutputTopology AppGetOutputTopology(void) { return OUTPUT_TOPOLOGY_ANALOG_TORQUE; }
int            AppSetOutputTopology(OutputTopology t) { (void)t; return 0; }
void    AppSetCommutationConfig(int32_t p, int32_t c) { (void)p; (void)c; }
void    AppCommutationLearn(void) {}
int     AppCommutationLearnBusy(void) { return 0; }
int     AppGetCommutationLearnFailed(void) { return 0; }
void    AppCommutationDetectPoles(int32_t encoderCpr) { (void)encoderCpr; }
int     AppCommutationDetectPolesBusy(void) { return 0; }
int     AppGetCommutationDetectPolesFailed(void) { return 0; }
uint32_t AppGetLastTickCycles(void) { return 0; }
uint32_t AppGetMaxTickCycles(void) { return 0; }
int32_t  AppGetLastTickLoadPct(void) { return 0; }
int  AppConfigSave(void) { return -1; }
int  AppConfigLoad(void) { return -1; }
void AppConfigDefaults(void) {}
void AppPolarityLearn(void) {}
int  AppPolarityLearnBusy(void) { return 0; }
int     AppGetPolarityLearnFailed(void) { return 0; }
int32_t AppGetPolarityLearnMovedCounts(void) { return 0; }
void    AppAutotuneStartRelay(int32_t a, uint32_t m) { (void)a; (void)m; }
void    AppAutotuneStop(void) {}
int     AppAutotuneBusy(void) { return 0; }
AutotuneMethod AppAutotuneGetMethod(void) { return AUTOTUNE_METHOD_RELAY; }
AutotuneResult AppAutotuneGetResult(void) { return AUTOTUNE_RESULT_NONE; }
int32_t  AppAutotuneGetKpResultQ8(void) { return 0; }
int32_t  AppAutotuneGetKiResultQ8(void) { return 0; }
int32_t  AppAutotuneGetPosPResultQ8(void) { return 0; }
uint32_t AppAutotuneGetMeasuredPeriodTicks(void) { return 0; }
int32_t  AppAutotuneGetMeasuredGainQ8(void) { return 0; }
uint32_t AppAutotuneGetRelayProgressSeq(void) { return 0; }
uint32_t AppAutotuneGetRelayProgressTicksElapsed(void) { return 0; }
uint32_t AppAutotuneGetRelayProgressMaxTicks(void) { return 0; }
uint32_t AppAutotuneGetRelayProgressSwitchCount(void) { return 0; }
uint32_t AppAutotuneGetRelayProgressSwitchesNeeded(void) { return 0; }
int32_t  AppAutotuneGetRelayProgressPeakVelocity(void) { return 0; }
void    AppRlsStart(int32_t lambdaQ8, uint32_t glideMs) { (void)lambdaQ8; (void)glideMs; }
void    AppRlsStop(void) {}
int     AppRlsBusy(void) { return 0; }
AutotuneResult AppRlsGetResult(void) { return AUTOTUNE_RESULT_NONE; }
int32_t  AppRlsGetKpResultQ8(void) { return 0; }
int32_t  AppRlsGetKiResultQ8(void) { return 0; }
int32_t  AppRlsGetThetaAQ8(void) { return 0; }
int32_t  AppRlsGetThetaBQ8(void) { return 0; }
int64_t  AppRlsGetPTrace(void) { return 0; }
uint32_t AppRlsGetTicksObserved(void) { return 0; }
uint32_t AppRlsGetProgressSeq(void) { return 0; }
void     AppRlsSetAggressiveness(int32_t extraSquarings) { (void)extraSquarings; }
int32_t  AppRlsGetAggressiveness(void) { return 0; }
void     AppRlsApply(void) {}
void     AppAutotuneApply(void) {}
void       AppSignalStart(SignalType t, SignalTarget tg, int32_t amp, uint32_t hp, uint32_t dur) {
  (void)t; (void)tg; (void)amp; (void)hp; (void)dur;
}
void       AppSignalStop(void) {}
int        AppGetSignalActive(void) { return 0; }
SignalType   AppGetSignalType(void) { return SIGNAL_NONE; }
SignalTarget AppGetSignalTarget(void) { return SIGNAL_TARGET_TORQUE; }
int        AppGetSignalCycleStart(void) { return 0; }
int AppResetPosition(void) { return 0; }
void AppGetControlSample(AppControlSample *out) { *out = (AppControlSample){0}; }
int32_t AppGetLastVelocityActual(void) { return 0; }
int32_t AppGetLastTorqueCommand(void) { return 0; }
int32_t AppGetLastCommandedPosition(void) { return 0; }
int32_t AppGetLastCommandedVelocity(void) { return 0; }
int32_t AppGetLastElectricalAngleDeg(void) { return 0; }
int32_t AppGetLastHallSector(void) { return 0; }
int32_t EncoderGetPositionCounts(void) { return 0; }
int     EncoderZWasSeenSinceEnable(void) { return 0; }
void    UsartTransmit(const uint8_t *data, uint16_t len) { (void)data; (void)len; }
uint8_t CDCComposite_Transmit_Ch0(uint8_t *Buf, uint16_t Len) { (void)Buf; (void)Len; return USBD_OK; }
USBD_HandleTypeDef hUsbDeviceFS;
uint8_t USBD_COMPOSITE_CDC_SetTxBuffer(USBD_HandleTypeDef *pdev, uint8_t channel, uint8_t *pbuff, uint16_t length) { (void)pdev; (void)channel; (void)pbuff; (void)length; return USBD_OK; }
uint8_t USBD_COMPOSITE_CDC_TransmitPacket(USBD_HandleTypeDef *pdev, uint8_t channel) { (void)pdev; (void)channel; return USBD_OK; }

void setUp(void) {}
void tearDown(void) {}

static int IsFloorSqrt64(uint64_t x, uint64_t r) {
  return (unsigned __int128)r * r <= x && (unsigned __int128)(r + 1) * (r + 1) > x;
}

static uint64_t sState = 0x9E3779B97F4A7C15ull;
static uint64_t NextRandom(void) {
  sState ^= sState << 13; sState ^= sState >> 7; sState ^= sState << 17;
  return sState;
}

static void test_small_inputs_exhaustive(void) {
  for (uint32_t x = 0; x < (1u << 20); x++) {
    if (!IsFloorSqrt64(x, IntSqrt32(x))) TEST_FAIL_MESSAGE("IntSqrt32 small input");
    if (!IsFloorSqrt64(x, IntSqrt64(x))) TEST_FAIL_MESSAGE("IntSqrt64 small input");
  }
}

static void test_square_neighbourhoods_32(void) {
  for (uint32_t r = 1; r < 65536; r++) {
    uint32_t sq = r * r;
    TEST_ASSERT_EQUAL_UINT32(r - 1, IntSqrt32(sq - 1));
    TEST_ASSERT_EQUAL_UINT32(r, IntSqrt32(sq));
    TEST_ASSERT_EQUAL_UINT32(r, IntSqrt32(sq + 1));
  }
  TEST_ASSERT_EQUAL_UINT32(65535, IntSqrt32(UINT32_MAX));
}

static void test_square_neighbourhoods_64(void) {
  for (int i = 0; i < 200000; i++) {
    uint64_t r = NextRandom() >> (32 + (NextRandom() & 31));
    if (r == 0) continue;
    uint64_t sq = r * r;
    TEST_ASSERT_TRUE(IsFloorSqrt64(sq - 1, IntSqrt64(sq - 1)));
    TEST_ASSERT_TRUE(IsFloorSqrt64(sq, IntSqrt64(sq)));
    TEST_ASSERT_TRUE(IsFloorSqrt64(sq + 1, IntSqrt64(sq + 1)));
  }
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, IntSqrt64(UINT64_MAX));
  TEST_ASSERT_EQUAL_UINT32(1u << 31, IntSqrt64(1ull << 62));
}

static void test_random_64(void) {
  for (int i = 0; i < 1000000; i++) {
    uint64_t x = NextRandom() >> (NextRandom() & 63);
    if (!IsFloorSqrt64(x, IntSqrt64(x))) TEST_FAIL_MESSAGE("IntSqrt64 random input");
  }
}

/* RLS's covariance range: P is clamped to [0, 1e6 * 2^16]. */
static void test_rls_p_range(void) {
  const uint64_t pMax = 1000000ull * 65536;
  for (int i = 0; i < 1000000; i++) {
    uint64_t x = NextRandom() % (pMax + 1);
    if (!IsFloorSqrt64(x, IntSqrt64(x))) TEST_FAIL_MESSAGE("IntSqrt64 RLS range");
  }
  TEST_ASSERT_TRUE(IsFloorSqrt64(pMax, IntSqrt64(pMax)));
}

/* A Q8 root is the integer root of v << 8: sqrt(2.0) in Q8 is 362 (1.414). */
static void test_q8_root_without_conversion(void) {
  TEST_ASSERT_EQUAL_UINT32(362, IntSqrt64((uint64_t)(2 * 256) << 8));
  TEST_ASSERT_EQUAL_UINT32(3 * 256, IntSqrt64((uint64_t)(9 * 256) << 8));
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_small_inputs_exhaustive);
  RUN_TEST(test_square_neighbourhoods_32);
  RUN_TEST(test_square_neighbourhoods_64);
  RUN_TEST(test_random_64);
  RUN_TEST(test_rls_p_range);
  RUN_TEST(test_q8_root_without_conversion);
  return UNITY_END();
}
void AppSetCommandVelocityClamp(int32_t c) { (void)c; }
void AppSetVelocityFilterShift(int32_t c) { (void)c; }
void AppSetVelocityErrorDeadband(int32_t c) { (void)c; }
void AppSetAccelerationFeedforward(int32_t c) { (void)c; }
void AppSetVelocityJerk(int32_t c) { (void)c; }
void AppSetPositionMoveFeedforward(int32_t c) { (void)c; }
