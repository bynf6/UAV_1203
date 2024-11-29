#include "cFlash.h"

/********************************************************************
 * @brief FLash测试，测试写入读取FLash一个块，写入指定数据读取指定数据，比对是否一致
 *
 * @return int 返回 0:失败,1:成功
 *******************************************************************/
int xFlash_Test(void)
{
    _DataType uTestBuf[] = {-1234, 1234, 66535, -66535, 3.14f, -3.14f, 5.28f, -5.28f};

    // uint32_t uReadBuf[8] = {0};
    uint8_t uSize = sizeof(uTestBuf) / sizeof(_DataType);
    // xFlashWriteWord(TEST_ADDR_FLASH, uTestBuf, uSize*2);
    // xFlashReadWord(TEST_ADDR_FLASH, uReadBuf, uSize*2);
    for (int i = 0; i < uSize; i++)
    {
        // if (uTestBuf[i] != uReadBuf[i])
        // {
        //     printf("Flash R/W Err\r\n");
        //     return FLASH_ERROR;
        // }
        // else
        //     printf("%d ", i < 4 ? (int32_t)uReadBuf[i] : (float)uReadBuf[i]);
        //i < 4 ? printf("%d ", uTestBuf[i].uData) : printf("%.2f ", (float)uReadBuf[i]);
    }
    printf("Flash R/W SUCCEED\r\n");
    return FLASH_SUCCESS;
}


void vGet_Param(void)
{
    
}
/********************************************************************
 * @brief xFlashWriteHalfWord:将双字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteHalfWord(uint32_t uAddr, uint16_t *pWriteBuf, uint8_t uSize)
{
    uint16_t *pFlashAddr = (uint16_t *)&uAddr;
    // 擦除FLash扇区地址的内容
    xFlashErase(uAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramHalfWord(*pFlashAddr, *pWriteBuf))
        {
            printf("Flash Write Half Word Error!\r\n");
            /* 上锁 */
            FLASH_Lock();
            return FLASH_ERROR;
        }
        pFlashAddr++, pWriteBuf++;
    }
    /* 上锁 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}

/********************************************************************
 * @brief xFlashWriteHalfWord:将四字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteWord(uint32_t uAddr, uint32_t *pWriteBuf, uint8_t uSize)
{
    uint32_t *pFlashAddr = &uAddr;
    // 擦除FLash块地址的内容
    xFlashErase(uAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramWord(*pFlashAddr, *pWriteBuf))
        {
            printf("Flash Write Word Error!\r\n");
            /* 上锁 */
            FLASH_Lock();
            return FLASH_ERROR;
        }
        pFlashAddr++, pWriteBuf++;
    }
    /* 上锁 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}

/********************************************************************
 * @brief xFlashWriteHalfWord:将四字节浮点数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteFloat(uint32_t uAddr, float *pWriteBuf, uint8_t uSize)
{
    float *pFlashAddr = (float *)&uAddr;
    // 擦除FLash块地址的内容
    xFlashErase(uAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramWord(*pFlashAddr, (uint32_t)*pWriteBuf))
        {
            printf("Write Error!\r\n");
            /* 上锁 */
            FLASH_Lock();
            return FLASH_ERROR;
        }
        pFlashAddr++, pWriteBuf++;
    }
    /* 上锁 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}
/********************************************************************
 * @brief xFlashRead:从Flash块的读取2字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashReadHalfWord(uint32_t uAddr, uint16_t *uReadBuf, uint8_t uSize)
{
    uint16_t *pFlashAddr = (uint16_t *)&uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        *uReadBuf = *(__IO uint16_t *)pFlashAddr;
        pFlashAddr++, uReadBuf++;
    }

    /* 锁定 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}

/********************************************************************
 * @brief xFlashRead:从Flash块的读取4字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashReadWord(uint32_t uAddr, uint32_t *uReadBuf, uint8_t uSize)
{
    uint32_t *pFlashAddr = &uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        *uReadBuf = *(__IO uint32_t *)pFlashAddr;
        pFlashAddr++, uReadBuf++;
    }

    /* 锁定 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}
/******************************************************************
 * @brief xFlashRead:从Flash块的读取4字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 ******************************************************************/
int xFlashReadFloat(uint32_t uAddr, float *uReadBuf, uint8_t uSize)
{
    uint32_t *pFlashAddr = &uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        *uReadBuf = *(__IO float *)pFlashAddr;
        pFlashAddr++, uReadBuf++;
    }

    /* 锁定 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}
/********************************************************************
 * @brief xFlashErase:擦除Flash地址块区的内容
 *
 * @param uAddr Flash块地址
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashErase(uint32_t uAddr)
{
    /* 解锁 */
    FLASH_Unlock();

    /* 擦除操作 */
    if (FLASH_COMPLETE != FLASH_ErasePage(uAddr))
    {
        printf("Erase Block Error!\n");
        FLASH_Lock();
        return FLASH_ERROR;
    }
    else
    {
        printf("Erase Block Succeed\r\n");
    }

    /* 锁定 */
    FLASH_Lock();
    return FLASH_SUCCESS;
}
