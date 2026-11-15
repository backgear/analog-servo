#include "DeviceName.h"
#include <string.h>

int DeviceNameNormalize(const char *value, char out[DEVICE_NAME_SIZE]) {
  char name[DEVICE_NAME_SIZE];
  size_t n = strlen(value);
  if (!n || n >= sizeof(name)) return -1;
  for (size_t i = 0; i < n; i++) {
    char c = value[i];
    if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-')) return -1;
    name[i] = c;
  }
  name[n] = '\0';
  if (n >= 6 && !strcmp(name + n - 6, "-servo")) n -= 6;
  if (!n || n > 16 || name[0] == '-' || name[n - 1] == '-') return -1;
  memcpy(name + n, "-servo", 7);
  memcpy(out, name, n + 7);
  return 0;
}
