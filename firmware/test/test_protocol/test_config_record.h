/* HAL-independent loader tests, run by test_protocol.c. */
#include "ConfigRecord.h"

static void assert_config_rejected(const void *data, size_t size) {
  ConfigData cfg, before;
  memset(&cfg, 0x5a, sizeof(cfg));
  memcpy(&before, &cfg, sizeof(before));
  TEST_ASSERT_EQUAL_UINT32(0, ConfigRecordStoredVersion(data, size));
  TEST_ASSERT_EQUAL_INT(-1, ConfigRecordDecode(data, size, &cfg));
  TEST_ASSERT_EQUAL_MEMORY(&before, &cfg, sizeof(cfg));
}

static ConfigFlashRecord config_record_fixture(void) {
  ConfigFlashRecord record = {0};
  record.magic = CONFIG_FLASH_MAGIC;
  record.version = CONFIG_FLASH_VERSION;
  strcpy(record.deviceName, "kevin-servo");
  record.velGainKpQ8 = 16;
  record.zeroTrim = -44;
  record.outputTopology = 1;
  record.commutationLearned = 1;
  record.commutationPolePairs = 7;
  record.commutationCountsPerElecRev = 4096;
  record.commutationOffsetDeg = -30;
  record.crc = ConfigRecordCrc(&record, sizeof(record));
  return record;
}

static void test_config_rejects_old_versions(void) {
  ConfigFlashRecord record = config_record_fixture();
  for (unsigned version = 0; version < CONFIG_FLASH_VERSION; version++) {
    record.version = version;
    record.crc = ConfigRecordCrc(&record, sizeof(record));
    assert_config_rejected(&record, sizeof(record));
  }
}

static void test_config_rejects_corrupt_unknown_and_short_records(void) {
  ConfigFlashRecord record = config_record_fixture();
  for (size_t n = 0; n < sizeof(record); n++)
    assert_config_rejected(&record, n);
  uint8_t data[sizeof(record)];
  for (size_t i = 0; i < sizeof(data); i++) {
    memcpy(data, &record, sizeof(data));
    data[i] ^= 0x80;
    assert_config_rejected(data, sizeof(data));
  }
  record.version = 255;
  record.crc = ConfigRecordCrc(&record, sizeof(record));
  assert_config_rejected(&record, sizeof(record));
}

static void test_config_current_name_and_validation(void) {
  ConfigFlashRecord record = config_record_fixture();
  ConfigData cfg;
  /* Unaligned input must work, and decode must not modify the record. */
  uint8_t data[sizeof(record) + 1];
  memcpy(data + 1, &record, sizeof(record));
  TEST_ASSERT_EQUAL_INT(0, ConfigRecordDecode(data + 1, sizeof(record), &cfg));
  TEST_ASSERT_EQUAL_MEMORY(&record, data + 1, sizeof(record));
  TEST_ASSERT_EQUAL_UINT32(CONFIG_FLASH_VERSION,
                           ConfigRecordStoredVersion(data + 1, sizeof(record)));
  TEST_ASSERT_EQUAL_STRING("kevin-servo", cfg.deviceName);
  TEST_ASSERT_EQUAL_INT32(16, cfg.velGainKpQ8);
  TEST_ASSERT_EQUAL_INT32(-44, cfg.zeroTrim);
  TEST_ASSERT_EQUAL_INT(1, cfg.outputTopology);
  TEST_ASSERT_EQUAL_INT(1, cfg.commutationLearned);
  TEST_ASSERT_EQUAL_INT32(7, cfg.commutationPolePairs);
  TEST_ASSERT_EQUAL_INT32(4096, cfg.commutationCountsPerElecRev);
  TEST_ASSERT_EQUAL_INT32(-30, cfg.commutationOffsetDeg);
  record.deviceName[0] = 'K'; /* valid CRC but not canonical */
  record.crc = ConfigRecordCrc(&record, sizeof(record));
  assert_config_rejected(&record, sizeof(record));
  memset(record.deviceName, 'x', sizeof(record.deviceName));
  record.crc = ConfigRecordCrc(&record, sizeof(record));
  assert_config_rejected(&record, sizeof(record));
  record.deviceName[0] = '\0';
  record.crc = ConfigRecordCrc(&record, sizeof(record));
  assert_config_rejected(&record, sizeof(record));
}
