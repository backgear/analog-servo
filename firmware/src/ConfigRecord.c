#include "ConfigRecord.h"
#include <string.h>

/* CRC32/IEEE, reflected. Caller supplies the version-specific total size. */
uint32_t ConfigRecordCrc(const void *record, size_t size) {
  const uint8_t *p = (const uint8_t *)record + 8;
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t i = 8; i < size; i++) {
    crc ^= *p++;
    for (int bit = 0; bit < 8; bit++)
      crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
  }
  return ~crc;
}

uint32_t ConfigRecordStoredVersion(const void *data, size_t size) {
  ConfigData decoded;
  if (ConfigRecordDecode(data, size, &decoded) != 0) return 0;
  return ((const uint8_t *)data)[8];
}

int ConfigRecordDecode(const void *data, size_t size, ConfigData *out) {
  if (size < CONFIG_FLASH_RECORD_SIZE) return -1;
  const uint8_t *bytes = data;
  if (bytes[8] != CONFIG_FLASH_VERSION) return -1;
  const size_t recordSize = CONFIG_FLASH_RECORD_SIZE;

  /* memcpy also permits unaligned input buffers in native callers/tests. */
  ConfigFlashRecord record = {0};
  memcpy(&record, data, recordSize);
  if (record.magic != CONFIG_FLASH_MAGIC ||
      record.crc != ConfigRecordCrc(data, recordSize)) return -1;

  char normalized[DEVICE_NAME_SIZE];
  if (!memchr(record.deviceName, '\0', sizeof(record.deviceName)) ||
      DeviceNameNormalize(record.deviceName, normalized) != 0 ||
      strcmp(normalized, record.deviceName) != 0) return -1;

  ConfigData cfg = {0};
  memcpy(cfg.deviceName, record.deviceName, sizeof(cfg.deviceName));
  cfg.servoMode = record.servoMode;
  cfg.enabled = record.enabled;
  cfg.followingErrorHardFault = record.followingErrorHardFault;
  cfg.polarityLearned = record.polarityLearned;
  cfg.posGainQ8 = record.posGainQ8;
  cfg.velGainKpQ8 = record.velGainKpQ8;
  cfg.velGainKiQ8 = record.velGainKiQ8;
  cfg.torqueClampMin = record.torqueClampMin;
  cfg.torqueClampMax = record.torqueClampMax;
  cfg.velocityClamp = record.velocityClamp;
  cfg.followingErrorLimitCounts = record.followingErrorLimitCounts;
  cfg.polaritySign = record.polaritySign;
  cfg.zeroTrim = record.zeroTrim;
  cfg.analogVelocityScaleQ8 = record.analogVelocityScaleQ8;
  cfg.analogVelocityHysteresisCounts = record.analogVelocityHysteresisCounts;
  cfg.sustainedCurrentMinTorque = record.sustainedCurrentMinTorque;
  cfg.sustainedCurrentWindowTicks = record.sustainedCurrentWindowTicks;
  cfg.rampAccelCountsPerTickPerSec = record.rampAccelCountsPerTickPerSec;
  cfg.commandVelocityClamp = record.commandVelocityClamp;
  cfg.velocityFilterShift = record.velocityFilterShift;
  cfg.accelerationFeedforwardQ8 = record.accelerationFeedforwardQ8;
  cfg.velocityJerk = record.velocityJerk;
  cfg.positionMoveFeedforwardQ8 = record.positionMoveFeedforwardQ8;
  cfg.velocityErrorDeadbandCounts = record.velocityErrorDeadbandCounts;
  cfg.outputTopology = record.outputTopology;
  cfg.commutationLearned = record.commutationLearned;
  cfg.commutationPolePairs = record.commutationPolePairs;
  cfg.commutationCountsPerElecRev = record.commutationCountsPerElecRev;
  cfg.commutationOffsetDeg = record.commutationOffsetDeg;
  *out = cfg;
  return 0;
}
