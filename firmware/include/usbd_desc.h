#ifndef USBD_DESC_H
#define USBD_DESC_H

#include "usbd_def.h"

extern USBD_DescriptorsTypeDef FS_Desc;
/* Snapshot the configured product name before starting USB. */
void USBD_SetProductName(const char *name);

#endif /* USBD_DESC_H */
