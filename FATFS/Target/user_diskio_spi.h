#pragma once

#include "ff.h"
#include "diskio.h"
#include "stm32l4xx_hal.h"   // ??????

#define USER_LUN0   0

/* ???? SPI FatFs Driver ???(? user_diskio.c ?) */
DSTATUS USER_SPI_initialize (BYTE drv);
DSTATUS USER_SPI_status     (BYTE drv);
DRESULT USER_SPI_read       (BYTE drv, BYTE *buff, DWORD sector, UINT count);
#if _USE_WRITE
DRESULT USER_SPI_write      (BYTE drv, const BYTE *buff, DWORD sector, UINT count);
#endif
#if _USE_IOCTL
DRESULT USER_SPI_ioctl      (BYTE drv, BYTE cmd, void *buff);
#endif

