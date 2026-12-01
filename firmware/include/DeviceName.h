#ifndef DEVICE_NAME_H
#define DEVICE_NAME_H

/* Up to 16 ASCII letters/digits/hyphens, plus "-servo" and NUL. */
#define DEVICE_NAME_SIZE 24
#define DEVICE_NAME_DEFAULT "default-servo"

/* Accept a base name or an already suffixed name; lowercase, append -servo.
 * Reject invalid/overlong names without changing out. */
int DeviceNameNormalize(const char *value, char out[DEVICE_NAME_SIZE]);

#endif
