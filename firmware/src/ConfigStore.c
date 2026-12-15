/*
 * Single-page flash persistence for the config record. See ConfigStore.h.
 */
#include <string.h>
#include "ConfigRecord.h"
#include "ConfigStore.h"
#include "Watchdog.h"
#include "main.h"
#include "Output.h"   /* TORQUE_FULL_SCALE for the default clamp values */

#if defined(STM32F103xB) || defined(ANALOG_SERVO_L152_SMALL)
/* The linker reserves the config page (F103 1 KiB, L1 256 B) outside the
 * code region. Use its address directly; no probing or reliance on
 * undocumented flash. */
extern const uint8_t __config_flash_start;
#define CONFIG_FLASH_PAGE_ADDR ((uint32_t)(uintptr_t)&__config_flash_start)
#else
/* Last 256B page of L152RE's 512K flash (0x08000000 + 0x80000 -
 * FLASH_PAGE_SIZE) -- L1's page size is 256B, not F103's 1KB. L1 program
 * flash only supports word (32-bit) writes. */
#define CONFIG_FLASH_PAGE_ADDR 0x0807FF00U
#endif

void ConfigDataSetDefaults(ConfigData *cfg) {
  memset(cfg, 0, sizeof(*cfg));
  strcpy(cfg->deviceName, DEVICE_NAME_DEFAULT);
  cfg->positionMoveFeedforwardQ8 = 0;
  cfg->servoMode = 0;                 /* Mode A (step/dir) */
  cfg->enabled = 0;                   /* don't auto-start on a fresh/defaulted config --
                                          see AppSetEnabled()/main()'s boot sequence */
  cfg->followingErrorHardFault = 0;   /* soft warning by default -- see Fault.h */
  /* Deliberately weak, not unity and not near-zero -- see CONFIG_DEFAULT_*_Q8's
   * comment in ConfigStore.h. DO NOT treat these as tuned -- increase/decrease
   * on the real bench while watching for oscillation (too high) or an
   * unresponsive/dead-feeling axis (too low). */
  cfg->posGainQ8 = CONFIG_DEFAULT_POS_GAIN_Q8;
  cfg->velGainKpQ8 = CONFIG_DEFAULT_VEL_GAIN_KP_Q8;
  cfg->velGainKiQ8 = CONFIG_DEFAULT_VEL_GAIN_KI_Q8;
  cfg->torqueClampMin = -TORQUE_FULL_SCALE;
  cfg->torqueClampMax = TORQUE_FULL_SCALE;
  cfg->velocityClamp = 10000;
  cfg->followingErrorLimitCounts = 0; /* 0 == disabled until configured */
  cfg->polarityLearned = 0;
  cfg->polaritySign = 1;
  cfg->zeroTrim = 0;                  /* just defaulting to zero -- tune on the bench */
  cfg->analogVelocityScaleQ8 = CONFIG_DEFAULT_ANALOG_SCALE_Q8;
  cfg->analogVelocityHysteresisCounts = CONFIG_DEFAULT_ANALOG_HYSTERESIS_COUNTS;
  cfg->sustainedCurrentMinTorque = TORQUE_FULL_SCALE / 10;   /* 10% -- see Fault.h */
  cfg->sustainedCurrentWindowTicks = CONFIG_DEFAULT_SUSTAINED_CURRENT_WINDOW_TICKS;
  cfg->rampAccelCountsPerTickPerSec = CONFIG_DEFAULT_RAMP_ACCEL;
  cfg->velocityErrorDeadbandCounts = CONFIG_DEFAULT_VELOCITY_ERROR_DEADBAND_COUNTS;
  cfg->outputTopology = 0;            /* OUTPUT_TOPOLOGY_ANALOG_TORQUE */
  cfg->commutationLearned = 0;
  cfg->commutationPolePairs = CONFIG_DEFAULT_COMMUTATION_POLE_PAIRS;
  cfg->commutationCountsPerElecRev = CONFIG_DEFAULT_COMMUTATION_COUNTS_PER_ELEC_REV;
  cfg->commutationOffsetDeg = 0;
}

/* Some L1 parts come out of reset with OPTVERR already set, and the HAL then
 * fails the first erase. Clear stale error flags so it reports only its own. */
static void UnlockFlash(void) {
  HAL_FLASH_Unlock();
#if !defined(STM32F103xB)
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_SIZERR |
                         FLASH_FLAG_OPTVERR);
#endif
}

int ConfigStoreSave(const ConfigData *cfg) {
  ConfigFlashRecord rec;
  memset(&rec, 0, sizeof(rec));
  memcpy(rec.deviceName, cfg->deviceName, sizeof(rec.deviceName));
  rec.servoMode = cfg->servoMode;
  rec.enabled = cfg->enabled;
  rec.followingErrorHardFault = cfg->followingErrorHardFault;
  rec.polarityLearned = cfg->polarityLearned;
  rec.posGainQ8 = cfg->posGainQ8;
  rec.velGainKpQ8 = cfg->velGainKpQ8;
  rec.velGainKiQ8 = cfg->velGainKiQ8;
  rec.torqueClampMin = cfg->torqueClampMin;
  rec.torqueClampMax = cfg->torqueClampMax;
  rec.velocityClamp = cfg->velocityClamp;
  rec.commandVelocityClamp = cfg->commandVelocityClamp;
  rec.velocityFilterShift = cfg->velocityFilterShift;
  rec.accelerationFeedforwardQ8 = cfg->accelerationFeedforwardQ8;
  rec.velocityJerk = cfg->velocityJerk;
  rec.positionMoveFeedforwardQ8 = cfg->positionMoveFeedforwardQ8;
  rec.followingErrorLimitCounts = cfg->followingErrorLimitCounts;
  rec.polaritySign = cfg->polaritySign;
  rec.zeroTrim = cfg->zeroTrim;
  rec.analogVelocityScaleQ8 = cfg->analogVelocityScaleQ8;
  rec.analogVelocityHysteresisCounts = cfg->analogVelocityHysteresisCounts;
  rec.sustainedCurrentMinTorque = cfg->sustainedCurrentMinTorque;
  rec.sustainedCurrentWindowTicks = cfg->sustainedCurrentWindowTicks;
  rec.rampAccelCountsPerTickPerSec = cfg->rampAccelCountsPerTickPerSec;
  rec.velocityErrorDeadbandCounts = cfg->velocityErrorDeadbandCounts;
  rec.outputTopology = cfg->outputTopology;
  rec.commutationLearned = cfg->commutationLearned;
  rec.commutationPolePairs = cfg->commutationPolePairs;
  rec.commutationCountsPerElecRev = cfg->commutationCountsPerElecRev;
  rec.commutationOffsetDeg = cfg->commutationOffsetDeg;
  rec.version = CONFIG_FLASH_VERSION;
  rec.magic = CONFIG_FLASH_MAGIC;
  rec.crc = ConfigRecordCrc(&rec, sizeof(rec));

  int ok = 1;
  WatchdogBeginFlash();
  UnlockFlash();

  FLASH_EraseInitTypeDef erase = {0};
  erase.TypeErase   = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = CONFIG_FLASH_PAGE_ADDR;
  erase.NbPages     = 1U;
  uint32_t pageError = 0U;
  if (HAL_FLASHEx_Erase(&erase, &pageError) != HAL_OK) ok = 0;

  if (ok) {
    /* L1 program-flash only supports FLASH_TYPEPROGRAM_WORD (32-bit).
     * ConfigFlashRecord's size is kept a multiple of 4 by construction. */
    const uint32_t *src = (const uint32_t *)&rec;
    uint32_t nWords = (uint32_t)(sizeof(rec) / 4U);
    for (uint32_t i = 0; i < nWords; i++) {
      uint32_t addr = CONFIG_FLASH_PAGE_ADDR + i * 4U;
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, src[i]) != HAL_OK) { ok = 0; break; }
      if (*(volatile uint32_t *)(uintptr_t)addr != src[i]) { ok = 0; break; }
    }
  }

  HAL_FLASH_Lock();
  WatchdogEndFlash();
  return ok ? 0 : -1;
}

int ConfigStoreLoad(ConfigData *out) {
  return ConfigRecordDecode((const void *)(uintptr_t)CONFIG_FLASH_PAGE_ADDR,
                            CONFIG_FLASH_RECORD_SIZE, out);
}

uint32_t ConfigStoreGetStoredVersion(void) {
  return ConfigRecordStoredVersion((const void *)(uintptr_t)CONFIG_FLASH_PAGE_ADDR,
                                   256U);
}

void ConfigStoreErase(void) {
  WatchdogBeginFlash();
  UnlockFlash();
  FLASH_EraseInitTypeDef erase = {0};
  erase.TypeErase   = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = CONFIG_FLASH_PAGE_ADDR;
  erase.NbPages     = 1U;
  uint32_t pageError = 0U;
  HAL_FLASHEx_Erase(&erase, &pageError);
  HAL_FLASH_Lock();
  WatchdogEndFlash();
}
