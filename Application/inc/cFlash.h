#ifndef __CFLASH_H__
#define __CFLASH_H__
#include "wSystem.h"
// 打印写入读取的数据
// #define FALSH_DEBUG

// 数据类型枚举
typedef union 
{
    float fData;
    uint32_t uData;
    int32_t iData;
} _DataType;

// 用于存储的flash起始位置
#define ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_62)      /* Flash: 62KB~63KB */
#define TEST_ADDR_FLASH ((uint32_t)ADDR_FLASH_PAGE_61) /* Flash: 61KB~62KB */

/* STM32F103C8T6的FLash有64KB ,十六进制表示为0x10000 烧录程序区域,程序大小在Temple.map最后*/
#define ADDR_FLASH_PAGE_64 ((uint32_t)0x08010000) /* EndFlash:64KB */
#define ADDR_FLASH_PAGE_63 ((uint32_t)0x0800FC00) /* Flash: 63KB */
#define ADDR_FLASH_PAGE_62 ((uint32_t)0x0800F800) /* Flash: 62KB */
#define ADDR_FLASH_PAGE_61 ((uint32_t)0x0800F400) /* Flash: 61KB */
#define ADDR_FLASH_PAGE_60 ((uint32_t)0x0800F000) /* Flash: 60KB */
#define ADDR_FLASH_PAGE_0 ((uint32_t)0x08000000)  /* StartFlash:0KB */
/* FLASH读写测试结果 */
#define FLASH_ERROR -1  /* 错误（擦除、写入错误） */
#define FLASH_SUCCESS 0 /* 成功 */
#define FLASH_FAILED 1  /* 失败 */

/* 供本文件调用的函数声明 */
#include "cFlash.h"

/********************************************************************
 * @brief FLash测试，测试写入读取FLash一个块，写入指定数据读取指定数据，比对是否一致
 *
 * @return int 返回 0:失败,1:成功
 *******************************************************************/
int xFlash_Test(void);

/********************************************************************
 * @brief xFlashErase:擦除Flash地址块区的内容
 *
 * @param uAddr Flash块地址
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashErase(uint32_t uAddr);

/********************************************************************
 * @brief xFlashWriteHalfWord:将双字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteHalfWord(uint32_t uAddr, uint16_t *pWriteBuf, uint8_t uSize);

/********************************************************************
 * @brief xFlashWriteHalfWord:将四字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteWord(uint32_t uAddr, uint32_t *pWriteBuf, uint8_t uSize);

/********************************************************************
 * @brief xFlashWriteHalfWord:将四字节浮点数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteFloat(uint32_t uAddr, float *pWriteBuf, uint8_t uSize);

/********************************************************************
 * @brief xFlashRead:从Flash块的读取2字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashReadHalfWord(uint32_t uAddr, uint16_t *uReadBuf, uint8_t uSize);

/********************************************************************
 * @brief xFlashRead:从Flash块的读取4字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashReadWord(uint32_t uAddr, uint32_t *uReadBuf, uint8_t uSize);

/******************************************************************
 * @brief xFlashRead:从Flash块的读取4字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 ******************************************************************/
int xFlashReadFloat(uint32_t uAddr, float *uReadBuf, uint8_t uSize);

#endif /* __CFLASH_H__ */
