/*
 * Native unit tests for the polarity-learn pass/fail decision (Polarity.c).
 * Pure fixed-point math, no HAL/mocks needed at all. PolarityLearnEvaluate
 * requires a minimum movement magnitude in BOTH directions before trusting
 * the observed sign -- a disconnected motor, a seized shaft, or an unplugged
 * encoder all observe zero movement, and must NOT "succeed" by silently
 * defaulting the sign to +1 -- and also rejects a pair of movements that are
 * both individually large enough but severely asymmetric (e.g. a
 * Hall-sequencing wiring fault on an external BLDC drive: moves fine one
 * way, weak/dead the other), or a pair that moved the same way. PolarityRun is
 * checked against a small inertia-plus-friction motor.
 * Run: pio test -e native
 */
#include <unity.h>
#include "Polarity.h"
#include "main.h"
#include "AppMotionStubs.h"
#include "Encoder.h"
#include "Output.h"
#include "usart.h"
#include "usbd_cdc_composite_if.h"
#include "usbd_cdc_composite.h"

/* Unused in this suite -- exist only because [env:native]'s build_src_filter
 * is env-wide, so Control.c/Ramp.c/Fault.c/Signal.c/Protocol.c (and
 * everything they call into) get linked into every test/test_* executable,
 * this one included. See platformio.ini and analog_quadrature's test suites
 * for the same pattern. */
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
uint32_t ConfigStoreGetStoredVersion(void) { return 0; }
const ConfigData *AppGetConfig(void) { return &sUnusedConfig; }
int AppSetDeviceName(const char *v) { return DeviceNameNormalize(v, sUnusedConfig.deviceName); }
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
uint32_t AppGetBuildId(const uint8_t **id) { (void)id; return 0; }
int  AppConfigSave(void) { return -1; }
int  AppConfigLoad(void) { return -1; }
void AppConfigDefaults(void) {}
void AppPolarityLearn(void) {}
int     AppPolarityLearnBusy(void) { return 0; }
int     AppGetPolarityLearnFailed(void) { return 0; }
int     AppGetPolarityLearnAsymmetric(void) { return 0; }
int32_t AppGetPolarityLearnMovedCounts(void) { return 0; }
int32_t AppGetPolarityLearnMovedCountsReverse(void) { return 0; }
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
int AppResetPosition(void) { return 0; }
void AppGetControlSample(AppControlSample *out) { *out = (AppControlSample){0}; }
int32_t AppGetLastVelocityActual(void) { return 0; }
int32_t AppGetLastTorqueCommand(void) { return 0; }
int32_t AppGetLastCommandedPosition(void) { return 0; }
int32_t AppGetLastCommandedVelocity(void) { return 0; }
int32_t AppGetLastElectricalAngleDeg(void) { return 0; }
int32_t AppGetLastHallSector(void) { return 0; }
int        AppGetSignalCycleStart(void) { return 0; }
int32_t EncoderGetPositionCounts(void) { return 0; }
int     EncoderZWasSeenSinceEnable(void) { return 0; }
void    UsartTransmit(const uint8_t *data, uint16_t len) { (void)data; (void)len; }
uint8_t CDCComposite_Transmit_Ch0(uint8_t *Buf, uint16_t Len) { (void)Buf; (void)Len; return USBD_OK; }
USBD_HandleTypeDef hUsbDeviceFS;
uint8_t USBD_COMPOSITE_CDC_SetTxBuffer(USBD_HandleTypeDef *pdev, uint8_t channel, uint8_t *pbuff, uint16_t length) { (void)pdev; (void)channel; (void)pbuff; (void)length; return USBD_OK; }
uint8_t USBD_COMPOSITE_CDC_TransmitPacket(USBD_HandleTypeDef *pdev, uint8_t channel) { (void)pdev; (void)channel; return USBD_OK; }

void setUp(void) {}
void tearDown(void) {}

static void test_no_movement_fails(void) {
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_FALSE(PolarityLearnEvaluate(0, 0, &sign, &asymmetric));
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_tiny_jitter_fails(void) {
  /* Below the threshold in one (or both) directions -- e.g. encoder
   * noise/backlash with no real motion, still must not report success. This
   * is a no-motion failure, not an asymmetry one. */
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_FALSE(PolarityLearnEvaluate(POLARITY_LEARN_MIN_MOVEMENT_COUNTS - 1,
                                           POLARITY_LEARN_MIN_MOVEMENT_COUNTS - 1, &sign, &asymmetric));
  TEST_ASSERT_FALSE(asymmetric);
  TEST_ASSERT_FALSE(PolarityLearnEvaluate(-(POLARITY_LEARN_MIN_MOVEMENT_COUNTS - 1),
                                           -(POLARITY_LEARN_MIN_MOVEMENT_COUNTS - 1), &sign, &asymmetric));
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_one_direction_below_threshold_fails_not_asymmetric(void) {
  /* Forward moves plenty, reverse barely moves at all -- still a no-motion
   * failure (that direction didn't clear the minimum), not flagged as
   * "asymmetric" (which is reserved for two directions that BOTH cleared
   * the minimum but differ too much). */
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_FALSE(PolarityLearnEvaluate(1000, POLARITY_LEARN_MIN_MOVEMENT_COUNTS - 1, &sign, &asymmetric));
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_at_threshold_succeeds(void) {
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_TRUE(PolarityLearnEvaluate(POLARITY_LEARN_MIN_MOVEMENT_COUNTS,
                                          -POLARITY_LEARN_MIN_MOVEMENT_COUNTS, &sign, &asymmetric));
  TEST_ASSERT_EQUAL_INT(1, sign);
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_positive_movement_gives_positive_sign(void) {
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_TRUE(PolarityLearnEvaluate(1000, -1000, &sign, &asymmetric));
  TEST_ASSERT_EQUAL_INT(1, sign);
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_negative_movement_gives_negative_sign(void) {
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_TRUE(PolarityLearnEvaluate(-1000, 1000, &sign, &asymmetric));
  TEST_ASSERT_EQUAL_INT(-1, sign);
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_negative_at_threshold_succeeds(void) {
  int8_t sign = 0;
  int asymmetric = 0;
  TEST_ASSERT_TRUE(PolarityLearnEvaluate(-POLARITY_LEARN_MIN_MOVEMENT_COUNTS,
                                          POLARITY_LEARN_MIN_MOVEMENT_COUNTS, &sign, &asymmetric));
  TEST_ASSERT_EQUAL_INT(-1, sign);
  TEST_ASSERT_FALSE(asymmetric);
}

static void test_asymmetry_just_over_20_percent_fails_and_flags_asymmetric(void) {
  /* Both directions individually clear the minimum, but reverse is more
   * than 20% weaker than forward (bench scenario: a Hall-sequencing wiring
   * fault on an external BLDC drive -- moves fine one way, meaningfully
   * weaker the other). Must reject the sign AND distinguish this from a
   * plain no-motion failure. smaller=10000, larger=12001 -> (12001-10000)*100
   * = 200100 > 10000*20 = 200000, just past the boundary. */
  int8_t sign = 99;
  int asymmetric = 0;
  int32_t moved_forward = 12001;
  int32_t moved_reverse = 10000;
  TEST_ASSERT_FALSE(PolarityLearnEvaluate(moved_forward, -moved_reverse, &sign, &asymmetric));
  TEST_ASSERT_TRUE(asymmetric);
  TEST_ASSERT_EQUAL_INT(99, sign);   /* untouched on failure */
}

static void test_asymmetry_at_exactly_20_percent_succeeds(void) {
  /* Some per-direction variation (cogging/stiction) is normal and must NOT
   * be flagged -- only exceeding 20% should fail. smaller=10000,
   * larger=12000 -> (12000-10000)*100 = 200000, equal to (not over) the
   * 10000*20 = 200000 boundary, so this must still succeed. */
  int8_t sign = 0;
  int asymmetric = 0;
  int32_t moved_forward = 12000;
  int32_t moved_reverse = 10000;
  TEST_ASSERT_TRUE(PolarityLearnEvaluate(moved_forward, -moved_reverse, &sign, &asymmetric));
  TEST_ASSERT_FALSE(asymmetric);
  TEST_ASSERT_EQUAL_INT(1, sign);
}

static void test_same_direction_movement_fails(void) {
  int8_t sign = 0;
  int asymmetric = 1;
  TEST_ASSERT_FALSE(PolarityLearnEvaluate(100, 100, &sign, &asymmetric));
  TEST_ASSERT_FALSE(asymmetric);
  TEST_ASSERT_EQUAL(0, sign);
}

/* A symmetric motor: unit inertia plus Coulomb friction, both in
 * milli-counts per tick per tick. Returns the status that ended the run. */
static PolarityRunStatus runOnPlant(PolarityRun *run, int friction, int initialVelocity,
                                    int *outPulsedWhileMoving) {
  const int drive = 200;
  int64_t position = 0;
  int velocity = initialVelocity;
  int previousDirection = 0;
  *outPulsedWhileMoving = 0;
  PolarityRunStart(run, 0, 200);
  for (int tick = 0; tick < 100000; tick++) {
    int direction;
    PolarityRunStatus status = PolarityRunTick(run, (int32_t)(position / 1000), &direction);
    if (status != POLARITY_RUN_BUSY) return status;
    /* "At rest" allows the settle tolerance: 2 counts in 50 ticks. */
    if (direction && !previousDirection && (velocity > 40 || velocity < -40)) *outPulsedWhileMoving = 1;
    previousDirection = direction;
    int force = direction * drive;
    if (velocity > 0) force -= friction;
    else if (velocity < 0) force += friction;
    else if (force > friction) force -= friction;
    else if (force < -friction) force += friction;
    else force = 0;
    int next = velocity + force;
    if (direction == 0 && (int64_t)next * velocity < 0) next = 0;
    velocity = next;
    position += velocity;
  }
  return POLARITY_RUN_BUSY;
}

static void test_run_pulses_only_from_rest(void) {
  static const int initialVelocity[] = { 0, 30000, -30000 };
  for (unsigned i = 0; i < sizeof(initialVelocity) / sizeof(initialVelocity[0]); i++) {
    PolarityRun run;
    int pulsedWhileMoving;
    TEST_ASSERT_EQUAL(POLARITY_RUN_DONE, runOnPlant(&run, 20, initialVelocity[i], &pulsedWhileMoving));
    TEST_ASSERT_FALSE(pulsedWhileMoving);
    TEST_ASSERT_EQUAL(run.movedForward, -run.movedReverse);
  }
}

/* Back-to-back pulses rejected this motor from 10% friction up. */
static void test_run_passes_symmetric_motor_with_friction(void) {
  static const int friction[] = { 2, 20, 60, 100 };
  for (unsigned i = 0; i < sizeof(friction) / sizeof(friction[0]); i++) {
    PolarityRun run;
    int pulsedWhileMoving;
    int8_t sign = 0;
    int asymmetric = 0;
    TEST_ASSERT_EQUAL(POLARITY_RUN_DONE, runOnPlant(&run, friction[i], 0, &pulsedWhileMoving));
    TEST_ASSERT_TRUE(PolarityLearnEvaluate(run.movedForward, run.movedReverse, &sign, &asymmetric));
    TEST_ASSERT_EQUAL(1, sign);
  }
}

static void test_run_gives_up_if_shaft_never_rests(void) {
  PolarityRun run;
  int pulsedWhileMoving;
  TEST_ASSERT_EQUAL(POLARITY_RUN_NO_SETTLE, runOnPlant(&run, 0, 0, &pulsedWhileMoving));
  TEST_ASSERT_EQUAL(0, run.movedReverse);
}

static void test_run_keeps_measurements_if_last_coast_never_ends(void) {
  PolarityRun run;
  PolarityRunStatus status = POLARITY_RUN_BUSY;
  int32_t position = 0;
  int direction, pulses = 0, previous = 0;
  PolarityRunStart(&run, position, 200);
  for (int tick = 0; tick < 100000 && status == POLARITY_RUN_BUSY; tick++) {
    status = PolarityRunTick(&run, position, &direction);
    if (direction && !previous) pulses++;
    previous = direction;
    position += direction ? direction : (pulses == 2 ? -1 : 0);
  }
  TEST_ASSERT_EQUAL(POLARITY_RUN_DONE, status);
  TEST_ASSERT_EQUAL(2, pulses);
}

int main(void) {
  UNITY_BEGIN();
  RUN_TEST(test_same_direction_movement_fails);
  RUN_TEST(test_run_pulses_only_from_rest);
  RUN_TEST(test_run_keeps_measurements_if_last_coast_never_ends);
  RUN_TEST(test_run_passes_symmetric_motor_with_friction);
  RUN_TEST(test_run_gives_up_if_shaft_never_rests);
  RUN_TEST(test_no_movement_fails);
  RUN_TEST(test_tiny_jitter_fails);
  RUN_TEST(test_one_direction_below_threshold_fails_not_asymmetric);
  RUN_TEST(test_at_threshold_succeeds);
  RUN_TEST(test_positive_movement_gives_positive_sign);
  RUN_TEST(test_negative_movement_gives_negative_sign);
  RUN_TEST(test_negative_at_threshold_succeeds);
  RUN_TEST(test_asymmetry_just_over_20_percent_fails_and_flags_asymmetric);
  RUN_TEST(test_asymmetry_at_exactly_20_percent_succeeds);
  return UNITY_END();
}

void AppSetCommandVelocityClamp(int32_t c) { (void)c; }

void AppSetVelocityFilterShift(int32_t c) { (void)c; }
void AppSetVelocityErrorDeadband(int32_t c) { (void)c; }

void AppSetAccelerationFeedforward(int32_t c) { (void)c; }

void AppSetVelocityJerk(int32_t c) { (void)c; }

void AppSetPositionMoveFeedforward(int32_t c) { (void)c; }
