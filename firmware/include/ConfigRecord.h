#ifndef CONFIG_RECORD_H
#define CONFIG_RECORD_H

#include <stddef.h>
#include "ConfigStore.h"

/* Private on-flash format, shared with the HAL-independent decoder/tests.
 * Bump the version on any layout change. Old records are rejected, not migrated. */
#define CONFIG_FLASH_MAGIC 0x54525153U /* "TRQS" */
#define CONFIG_FLASH_VERSION 4U
/* Preserve the deployed version-4 layout; new fields consume reserved bytes. */
#define CONFIG_FLASH_RECORD_SIZE 140U

typedef struct {
  uint32_t magic;
  uint32_t crc; /* CRC32 over bytes [8, version-specific record size) */
  uint8_t version;
  uint8_t servoMode;
  uint8_t followingErrorHardFault;
  uint8_t polarityLearned;
  int32_t posGainQ8, velGainKpQ8, velGainKiQ8;
  int32_t torqueClampMin, torqueClampMax, velocityClamp;
  int32_t followingErrorLimitCounts;
  int8_t polaritySign;
  uint8_t enabled;
  uint8_t _pad[2];
  int32_t zeroTrim;
  int32_t analogVelocityScaleQ8;
  int32_t analogVelocityHysteresisCounts;
  int32_t sustainedCurrentMinTorque;
  int32_t sustainedCurrentWindowTicks;
  int32_t rampAccelCountsPerTickPerSec;
  int32_t commandVelocityClamp;
  int32_t velocityFilterShift;
  int32_t accelerationFeedforwardQ8;
  int32_t velocityJerk;
  int32_t positionMoveFeedforwardQ8;
  int32_t velocityErrorDeadbandCounts;
  char deviceName[DEVICE_NAME_SIZE];
  uint8_t outputTopology;
  uint8_t commutationLearned;
  uint8_t _pad2[2];
  int32_t commutationPolePairs;
  int32_t commutationCountsPerElecRev;
  int32_t commutationOffsetDeg;
  uint8_t _reserved[8]; /* zero-filled on save; shrink for new fields */
} ConfigFlashRecord;

_Static_assert(sizeof(ConfigFlashRecord) == CONFIG_FLASH_RECORD_SIZE, "flash record size");
_Static_assert(CONFIG_FLASH_RECORD_SIZE <= 256U, "record must fit L152 flash page");
_Static_assert(CONFIG_FLASH_RECORD_SIZE % 4U == 0U, "L152 writes whole words");
uint32_t ConfigRecordCrc(const void *record, size_t size);
/* Decode the current layout only. Reject old/unknown versions, bad CRC, short data or
 * invalid names; leave *out untouched on failure. Never writes flash. */
int ConfigRecordDecode(const void *data, size_t size, ConfigData *out);
/* Original version of a valid supported record, or 0 on rejection. */
uint32_t ConfigRecordStoredVersion(const void *data, size_t size);

#endif
