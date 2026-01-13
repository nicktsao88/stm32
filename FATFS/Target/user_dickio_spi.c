#include "stm32l4xx_hal.h"
#include "main.h"          // ????? CS ? GPIO ??
#include "ff.h"
#include "diskio.h"
#include "user_diskio_spi.h"
#include <string.h>
#include "print_fnc.h"
/*------------------------- ??????????? --------------------------*/

/* 1) ????? SPI:????? SPI Handle ??,?? hspi1 / hspi2 */
extern SPI_HandleTypeDef hspi1;

#define SD_SPI_HANDLE      hspi1

/* 2) CS ??:????????? */
#ifndef SD_CS_GPIO_Port
#define SD_CS_GPIO_Port    GPIOA     // TODO: ?????? Port
#define SD_CS_Pin          GPIO_PIN_4 // TODO: ?????? Pin
#endif

/* 3) SPI ????(??:???;??:????)
      ??:? BR ??? Disable SPI,? Enable ?? */
#define FCLK_SLOW() do { \
    __HAL_SPI_DISABLE(&SD_SPI_HANDLE); \
    MODIFY_REG(SD_SPI_HANDLE.Instance->CR1, SPI_CR1_BR, SPI_BAUDRATEPRESCALER_256); \
    __HAL_SPI_ENABLE(&SD_SPI_HANDLE); \
} while(0)

#define FCLK_FAST() do { \
    __HAL_SPI_DISABLE(&SD_SPI_HANDLE); \
    MODIFY_REG(SD_SPI_HANDLE.Instance->CR1, SPI_CR1_BR, SPI_BAUDRATEPRESCALER_8); \
    __HAL_SPI_ENABLE(&SD_SPI_HANDLE); \
} while(0)

#define CS_HIGH()  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET)
#define CS_LOW()   HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET)

/*------------------------------ ???? -----------------------------------*/

static volatile DSTATUS Stat = STA_NOINIT;  /* ?????? */
static BYTE CardType;                       /* ?????? */

static uint32_t spiTimerTickStart;
static uint32_t spiTimerTickDelay;

/*------------------------------ Timer ??? --------------------------------*/

static void SPI_Timer_On(uint32_t waitTicks)
{
    spiTimerTickStart = HAL_GetTick();
    spiTimerTickDelay = waitTicks;
}

static uint8_t SPI_Timer_Status(void)
{
    return ((HAL_GetTick() - spiTimerTickStart) < spiTimerTickDelay);
}

/*------------------------------ SPI ???? --------------------------------*/

/* ? byte ?? */
static BYTE xchg_spi(BYTE dat)
{
    BYTE rxDat;
    HAL_SPI_TransmitReceive(&SD_SPI_HANDLE, &dat, &rxDat, 1, HAL_MAX_DELAY);
    return rxDat;
}

/* ? byte ?? */
static void rcvr_spi_multi(BYTE *buff, UINT btr)
{
    while (btr--) {
        *buff++ = xchg_spi(0xFF);
    }
}

/* ? byte ?? */
#if _USE_WRITE
static void xmit_spi_multi(const BYTE *buff, UINT btx)
{
    HAL_SPI_Transmit(&SD_SPI_HANDLE, (uint8_t*)buff, btx, HAL_MAX_DELAY);
}
#endif

/* ??? ready:?? 0xFF */
static int wait_ready(UINT wt)
{
    BYTE d;
    uint32_t t0 = HAL_GetTick();

    do {
        d = xchg_spi(0xFF);
    } while ((d != 0xFF) && ((HAL_GetTick() - t0) < wt));

    return (d == 0xFF);
}

/* ???? */
static void despiselect(void)
{
    CS_HIGH();
    xchg_spi(0xFF);   /* ??? dummy clock */
}

/* ????? ready */
static int spiselect(void)
{
    CS_LOW();
    xchg_spi(0xFF);

    if (wait_ready(500)) return 1;

    despiselect();
    return 0;
}

/*----------------------------- MMC/SD ???? ------------------------------*/

#define CMD0    (0)
#define CMD1    (1)
#define ACMD41  (0x80+41)
#define CMD8    (8)
#define CMD9    (9)
#define CMD10   (10)
#define CMD12   (12)
#define ACMD13  (0x80+13)
#define CMD16   (16)
#define CMD17   (17)
#define CMD18   (18)
#define CMD23   (23)
#define ACMD23  (0x80+23)
#define CMD24   (24)
#define CMD25   (25)
#define CMD32   (32)
#define CMD33   (33)
#define CMD38   (38)
#define CMD55   (55)
#define CMD58   (58)

/* ?????? */
#define CT_MMC      0x01
#define CT_SD1      0x02
#define CT_SD2      0x04
#define CT_SDC      (CT_SD1|CT_SD2)
#define CT_BLOCK    0x08

/*----------------------------- ?????/? --------------------------------*/

/* ??? data block (512 bytes) */
static int rcvr_datablock(BYTE *buff, UINT btr)
{
    BYTE token;

    SPI_Timer_On(200);
    do {
        token = xchg_spi(0xFF);
    } while ((token == 0xFF) && SPI_Timer_Status());

    if (token != 0xFE) return 0;    /* ??? DataStart token */

    rcvr_spi_multi(buff, btr);
    xchg_spi(0xFF); xchg_spi(0xFF); /* ?? CRC */

    return 1;
}

/* ??? data block (512 bytes) */
#if _USE_WRITE
static int xmit_datablock(const BYTE *buff, BYTE token)
{
    BYTE resp;

    if (!wait_ready(500)) return 0;

    xchg_spi(token);
    if (token != 0xFD) {
        xmit_spi_multi(buff, 512);
        xchg_spi(0xFF); xchg_spi(0xFF); /* Dummy CRC */

        resp = xchg_spi(0xFF);
        if ((resp & 0x1F) != 0x05) return 0;
    }
    return 1;
}
#endif

/*------------------------------ ???? -------------------------------------*/

static BYTE send_cmd(BYTE cmd, DWORD arg)
{
    BYTE n, res;

    if (cmd & 0x80) {        /* ACMD<n> ?? CMD55 */
        cmd &= 0x7F;
        res = send_cmd(CMD55, 0);
        if (res > 1) return res;
    }

    if (cmd != CMD12) {
        despiselect();
        if (!spiselect()) return 0xFF;
    }

    /* ? command packet */
    xchg_spi(0x40 | cmd);
    xchg_spi((BYTE)(arg >> 24));
    xchg_spi((BYTE)(arg >> 16));
    xchg_spi((BYTE)(arg >> 8));
    xchg_spi((BYTE)arg);

    n = 0x01;               /* Dummy CRC */
    if (cmd == CMD0) n = 0x95;
    if (cmd == CMD8) n = 0x87;
    xchg_spi(n);

    if (cmd == CMD12) xchg_spi(0xFF); /* CMD12 ???? byte */

    n = 10;
    do {
        res = xchg_spi(0xFF);
        if (cmd == CMD0) {
            char msg[32];
            sprintf(msg, "CMD0 resp try: 0x%02X\r\n", res);
            
				}
    } while ((res & 0x80) && --n);

    return res;
}

/*============================================================================*/
/*                  ????? user_diskio.c ?????                       */
/*============================================================================*/
extern UART_HandleTypeDef huart4;


/* ??? SD ? */
DSTATUS USER_SPI_initialize(BYTE drv)
{
    BYTE n, cmd, ty, ocr[4];

    if (drv != 0) return STA_NOINIT;
		
    despiselect();
    if (Stat & STA_NODISK) return Stat;

    FCLK_SLOW();
    for (n = 10; n; n--) xchg_spi(0xFF); /* 80 clocks */
		
    ty = 0;
    if (send_cmd(CMD0, 0) == 1) {    /* ? Idle ?? */
				
        /* ======= SD v2 ?? ======= */
        if (send_cmd(CMD8, 0x1AA) == 1) {
            for (n = 0; n < 4; n++) ocr[n] = xchg_spi(0xFF);
            if (ocr[2] == 0x01 && ocr[3] == 0xAA) {

                /* ? HAL_GetTick ? 1 ? timeout,??? SPI_Timer_On/Status */
                uint32_t t0 = HAL_GetTick();
                while (1) {
                    if (send_cmd(ACMD41, 1UL << 30) == 0) break;  // ?? ready
                    if (HAL_GetTick() - t0 > 1000) break;         // timeout 1s
                }

                if ((HAL_GetTick() - t0) <= 1000 && send_cmd(CMD58, 0) == 0) {
                    for (n = 0; n < 4; n++) ocr[n] = xchg_spi(0xFF);
                    ty = (ocr[0] & 0x40) ? (CT_SD2 | CT_BLOCK) : CT_SD2;
                }
            }
        }
        /* ======= SD v1 / MMC ?? ======= */
        else {
            if (send_cmd(ACMD41, 0) <= 1) {
                ty = CT_SD1; cmd = ACMD41;
            } else {
                ty = CT_MMC; cmd = CMD1;
            }

            uint32_t t0 = HAL_GetTick();
            while (1) {
                if (send_cmd(cmd, 0) == 0) break;      // ready
                if (HAL_GetTick() - t0 > 1000) break;  // timeout 1s
            }

            if ((HAL_GetTick() - t0 > 1000) || send_cmd(CMD16, 512) != 0) {
                ty = 0;
            }
        }
				
    }
    else {
        ty = 0;
        BYTE r0 = send_cmd(CMD0, 0);

        char msg[32];

        Stat = STA_NOINIT;
        despiselect();
        return Stat;
    }

    CardType = ty;
    despiselect();

    if (ty) {
        FCLK_FAST();
        Stat &= ~STA_NOINIT;
    } else {
        Stat = STA_NOINIT;
    }
    return Stat;
}

/* ???? */
DSTATUS USER_SPI_status(BYTE drv)
{
    if (drv) return STA_NOINIT;
    return Stat;
}

/* ??? Sector */
DRESULT USER_SPI_read(BYTE drv, BYTE *buff, DWORD sector, UINT count)
{
    if (drv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;

    if (!(CardType & CT_BLOCK)) sector *= 512;

    if (count == 1) {
        if ((send_cmd(CMD17, sector) == 0) && rcvr_datablock(buff, 512))
            count = 0;
    } else {
        if (send_cmd(CMD18, sector) == 0) {
            do {
                if (!rcvr_datablock(buff, 512)) break;
                buff += 512;
            } while (--count);
            send_cmd(CMD12, 0);
        }
    }
    despiselect();

    return count ? RES_ERROR : RES_OK;
}

/* ??? Sector */
#if _USE_WRITE
DRESULT USER_SPI_write(BYTE drv, const BYTE *buff, DWORD sector, UINT count)
{
    if (drv || !count) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;
    if (Stat & STA_PROTECT) return RES_WRPRT;

    if (!(CardType & CT_BLOCK)) sector *= 512;

    if (count == 1) {
        if ((send_cmd(CMD24, sector) == 0) && xmit_datablock(buff, 0xFE))
            count = 0;
    } else {
        if (CardType & CT_SDC) send_cmd(ACMD23, count);
        if (send_cmd(CMD25, sector) == 0) {
            do {
                if (!xmit_datablock(buff, 0xFC)) break;
                buff += 512;
            } while (--count);
            if (!xmit_datablock(0, 0xFD)) count = 1;
        }
    }
    despiselect();

    return count ? RES_ERROR : RES_OK;
}
#endif

/* ?????? */
#if _USE_IOCTL
DRESULT USER_SPI_ioctl(BYTE drv, BYTE cmd, void *buff)
{
    DRESULT res;
    BYTE n, csd[16];
    DWORD csize;

    if (drv) return RES_PARERR;
    if (Stat & STA_NOINIT) return RES_NOTRDY;

    res = RES_ERROR;

    switch (cmd) {
    case CTRL_SYNC:
        if (spiselect()) res = RES_OK;
        break;

    case GET_SECTOR_COUNT:
        if ((send_cmd(CMD9, 0) == 0) && rcvr_datablock(csd, 16)) {
            if ((csd[0] >> 6) == 1) {
                csize = csd[9] + ((WORD)csd[8] << 8) +
                        ((DWORD)(csd[7] & 63) << 16) + 1;
                *(DWORD*)buff = csize << 10;
            } else {
                n = (csd[5] & 15) + ((csd[10] & 0x80) >> 7) +
                    ((csd[9] & 3) << 1) + 2;
                csize = (csd[8] >> 6) + ((WORD)csd[7] << 2) +
                        ((WORD)(csd[6] & 3) << 10) + 1;
                *(DWORD*)buff = csize << (n - 9);
            }
            res = RES_OK;
        }
        break;

    case GET_BLOCK_SIZE:
        *(DWORD*)buff = 128;    /* ????? 128 sector/block */
        res = RES_OK;
        break;

    default:
        res = RES_PARERR;
    }

    despiselect();
    return res;
}
#endif
