#ifndef __CFLASH_H__
#define __CFLASH_H__

/* 供本文件调用的函数声明 */
#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"

/* STM32F103C8T6的FLash有64KB ,十六进制表示为0x10000 烧录程序区域,程序大小在Temple.map最后*/
#define ADDR_FLASH_PAGE_64 ((uint32_t)0x08010000) /* End of Flash addr:64KB */
#define ADDR_FLASH_PAGE_63 ((uint32_t)0x0800FC00) /* Flash: 63KB */
#define ADDR_FLASH_PAGE_62 ((uint32_t)0x0800F800) /* Flash: 62KB */
#define ADDR_FLASH_PAGE_61 ((uint32_t)0x0800F400) /* Flash: 61KB */
#define ADDR_FLASH_PAGE_60 ((uint32_t)0x0800F000) /* Flash: 60KB */
#define ADDR_FLASH_PAGE_0 ((uint32_t)0x08000000)  /* StartFlash:0KB */

/* FLASH读写测试结果 */
#define FLASH_ERROR -1  /* 错误（擦除、写入错误） */
#define FLASH_SUCCESS 0 /* 成功 */
#define FLASH_FAILED 1  /* 失败 */


int xFlashErase(uint32_t uAddr);

int xFlashWriteByte(uint32_t uAddr, uint8_t *pWriteBuf, uint8_t uSize);
int xFlashWriteHalfWord(uint32_t uAddr, uint16_t *pWriteBuf, uint8_t uSize);
int xFlashWriteWord(uint32_t uAddr, uint32_t *pWriteBuf, uint8_t uSize);
int xFlashWriteFloat(uint32_t uAddr, float *pWriteBuf, uint8_t uSize);

int xFlashReadByte(uint32_t uAddr, uint8_t *uReadBuf, uint8_t uSize);
int xFlashReadHalfWord(uint32_t uAddr, uint16_t *uReadBuf, uint8_t uSize);
int xFlashReadWord(uint32_t uAddr, uint32_t *uReadBuf, uint8_t uSize);
int xFlashReadFloat(uint32_t uAddr, float *uReadBuf, uint8_t uSize);

#endif /* __CFLASH_H__ */
