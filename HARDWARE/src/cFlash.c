#include "cFlash.h"
#include "cInterface.h"
/********************************************************************
 * @brief 将1字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteByte(uint32_t uAddr, uint8_t *pWriteBuf, uint8_t uSize)
{
    uint32_t pFlashAddr = uAddr;
    // 擦除FLash扇区地址的内容
    xFlashErase(pFlashAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramOptionByteData((uint32_t)pFlashAddr, *pWriteBuf))
        {
            PRINT_INFO("Flash Write Half Word Error!\r\n");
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
 * @brief 将双字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteHalfWord(uint32_t uAddr, uint16_t *pWriteBuf, uint8_t uSize)
{
    uint32_t pFlashAddr = uAddr;

    // 擦除FLash扇区地址的内容
    xFlashErase(pFlashAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramHalfWord((uint32_t)pFlashAddr, *pWriteBuf))
        {
            PRINT_INFO("Flash Write Half Word Error!\r\n");
            /* 上锁 */
            FLASH_Lock();
            return FLASH_ERROR;
        }
        pFlashAddr += 2, pWriteBuf++;
    }
    /* 上锁 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}

/********************************************************************
 * @brief 将四字节数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteWord(uint32_t uAddr, uint32_t *pWriteBuf, uint8_t uSize)
{
    uint32_t pFlashAddr = uAddr;
    // 擦除FLash块地址的内容
    xFlashErase(pFlashAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramWord((uint32_t)pFlashAddr, (uint32_t)*pWriteBuf))
        {

            PRINT_INFO("Flash Write Word Error!\r\n");
            /* 上锁 */
            FLASH_Lock();
            return FLASH_ERROR;
        }
        pFlashAddr += 4, pWriteBuf++;
    }
    /* 上锁 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}

/********************************************************************
 * @brief 将四字节浮点数据写入Flash地址块
 *
 * @param uAddr 写入的Flash扇区地址
 * @param pWriteBuf 写入数据的地址
 * @param uSize 写入的数据长度
 * @return int 返回：FLASH_SUCCESS写入成功，FLASH_ERROR擦除失败
 *******************************************************************/
int xFlashWriteFloat(uint32_t uAddr, float *pWriteBuf, uint8_t uSize)
{
    uint32_t pFlashAddr = uAddr;
    // 擦除FLash块地址的内容
    xFlashErase(pFlashAddr);
    /* 解锁 */
    FLASH_Unlock();

    /* 写入操作 */
    for (int i = 0; i < uSize; i++)
    {
        if (FLASH_COMPLETE != FLASH_ProgramWord((uint32_t)pFlashAddr, (uint32_t)*pWriteBuf))
        {
            PRINT_INFO("Write Error!\r\n");
            /* 上锁 */
            FLASH_Lock();
            return FLASH_ERROR;
        }
        pFlashAddr += 4, pWriteBuf++;
    }
    /* 上锁 */
    FLASH_Lock();

    return FLASH_SUCCESS;
}

/********************************************************************
 * @brief 从Flash块的读取1字节数据
 *
 * @param uAddr 读取的Flash块地址
 * @param uReadBuf 读取数据存放地址
 * @param uSize 读取数据数量
 * @return int 返回：0读取成功，1读取失败，-1擦除失败
 *******************************************************************/
int xFlashReadByte(uint32_t uAddr, uint8_t *uReadBuf, uint8_t uSize)
{
    // 读取数据的flash地址
    uint32_t pFlashAddr = uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        // 数据读取并转化为uint8_t
        *uReadBuf = *(__IO uint8_t *)pFlashAddr;
        pFlashAddr++, uReadBuf++;
    }

    /* 锁定 */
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
    // 读取数据的flash地址
    uint32_t pFlashAddr = uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        // 数据读取并转化为uint16_t
        *uReadBuf = *(__IO uint16_t *)pFlashAddr;
        pFlashAddr += 2, uReadBuf++;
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
    // 读取数据的flash地址
    uint32_t pFlashAddr = uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        // 数据读取并转化为uint32_t
        *uReadBuf = *(__IO uint32_t *)pFlashAddr;
        pFlashAddr += 4, uReadBuf++;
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
    // 读取数据的flash地址
    uint32_t pFlashAddr = uAddr;

    /* 解锁 */
    FLASH_Unlock();

    /* 读取操作 */
    for (int i = 0; i < uSize; i++)
    {
        // 数据读取并转化为float型
        *uReadBuf = *(__IO float *)pFlashAddr;
        pFlashAddr += 4, uReadBuf++;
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
        PRINT_INFO("Erase Block Error!\n");
        FLASH_Lock();
        return FLASH_ERROR;
    }

    /* 锁定 */
    FLASH_Lock();
    return FLASH_SUCCESS;
}
