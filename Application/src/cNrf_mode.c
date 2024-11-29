#include "cNrf_mode.h"
#include "wSysTick_Delay.h"
#include "cSPI.h"
#include "wCommunication.h"

NRF_Receive NRF_Rx_Buf;
u8 guNRF_Head_Len = 4; // 帧头2个加1个功能字加1位数据长度

u8 RxBuf[RX_PLOAD_WIDTH]; // 接收数据缓存
u8 TxBuf[RX_PLOAD_WIDTH]; // 发送数据缓存

_UAV_NRF Leader1, Leader2, Follower1, Follower2, Follower3, G1, G2;
u8 Leader1_ADDR[TX_ADR_WIDTH] = {L1, 0xE7, 0xD3, 0xF0, 0x35}; // 领导者1发送地址
u8 Leader2_ADDR[TX_ADR_WIDTH] = {L2, 0xE7, 0xD3, 0xF0, 0x35}; // 领导者2发送地址

u8 Follower1_ADDR[TX_ADR_WIDTH] = {F1, 0xE7, 0xD3, 0xF0, 0x35}; // 跟随者1接收地址
u8 Follower2_ADDR[TX_ADR_WIDTH] = {F2, 0xE7, 0xD3, 0xF0, 0x35}; // 跟随者2接收地址
u8 Follower3_ADDR[TX_ADR_WIDTH] = {F3, 0xE7, 0xD3, 0xF0, 0x35}; // 跟随者3接收地址

u8 Ground1_ADDR[TX_ADR_WIDTH] = {Ground1, 0x43, 0x10, 0x10, 0x01}; // 接收领导者1数据接收地址
u8 Ground2_ADDR[TX_ADR_WIDTH] = {Ground2, 0x43, 0x10, 0x10, 0x01}; // 接收领导者2数据接收地址

u8 Remote_ADDR[TX_ADR_WIDTH] = {0x34, 0x43, 0x10, 0x10, 0x01}; // 遥控器控制接收地址

E_FUC_MODE xWhoamI(_UAV_NRF *UAV);

// #define test_board

/*************************************************************
 *NRF Rx接收信息解码
 **************************************************************/
u8 nNRF_RX_Frame_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    u8 *uBuf = NULL;
    s16 sTem[20] = {0};

    uBuf = uNRF_Rx_OK(NRF_SPIx);

    u8 sum = 0;
    if (uBuf != NULL)
    {
        // uLen接收的数据长度：uBuf[3]+4
        u8 uLen = *(uBuf + guNRF_Head_Len - 1) + guNRF_Head_Len;
        // 功能字Buf[2]
        E_FUC_MODE eFuc_M = (E_FUC_MODE)*(uBuf + guNRF_Head_Len - 2);
        // 帧头2+功能字1+数据长度1=4
        u8 uBias = guNRF_Head_Len;
        for (u8 i = 0; i < uLen; i++)
            sum += *(uBuf + i);

        if (!(sum == uBuf[uLen]))
            return 0; // 判断sum校验位
        if (!(*(uBuf) == FHead[0] && *(uBuf + 1) == FHead[1]))
            return 0; // 判断帧头(遥控到无人机)
        // printf("eFuc_M %d\n", eFuc_M);
        // printf("Send = %d\n", Send);
        switch (eFuc_M)
        {
        case Send: // 获得遥控值RPY thr
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            NRF_Rx_Buf.yaw = sTem[1];
            NRF_Rx_Buf.thr = sTem[2];
            NRF_Rx_Buf.roll = sTem[3];
            NRF_Rx_Buf.pitch = sTem[4];
            NRF_Rx_Buf.AUX1 = sTem[5];
            NRF_Rx_Buf.AUX2 = sTem[6];
            NRF_Rx_Buf.AUX3 = sTem[6];
            NRF_Rx_Buf.AUX4 = sTem[7];
            NRF_Rx_Buf.AUX5 = sTem[8];
            NRF_Rx_Buf.AUX6 = sTem[9];

            break;
        }
        case FUC_RCDATA : // 获得遥控值RPY thr
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            NRF_Rx_Buf.yaw = sTem[0];
            NRF_Rx_Buf.thr = sTem[1];
            NRF_Rx_Buf.roll = sTem[2];
            NRF_Rx_Buf.pitch = sTem[3];
            NRF_Rx_Buf.AUX1 = sTem[4];
            NRF_Rx_Buf.AUX2 = sTem[5];
            NRF_Rx_Buf.AUX3 = sTem[6];
            NRF_Rx_Buf.AUX4 = sTem[7];
            NRF_Rx_Buf.AUX5 = sTem[8];
            NRF_Rx_Buf.AUX6 = sTem[9];
            // printf("rpythr  = %d %d %d %d\r\n", NRF_Rx_Buf.yaw, NRF_Rx_Buf.thr, NRF_Rx_Buf.pitch, NRF_Rx_Buf.roll);

            break;
        }
        //     // 由哪个无人机发送的数据
        // case FUC_LEADER1:
        // {
        //     vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
        //     UAV->uCnt = sTem[0];
        //     UAV->fPos[0] = sTem[1];
        //     UAV->fPos[1] = sTem[2];
        //     UAV->fVel[0] = sTem[3];
        //     UAV->fVel[1] = sTem[4];
        //     break;
        // }
        // case FUC_LEADER2:
        // {
        //     vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
        //     UAV->uCnt = sTem[0];
        //     UAV->fPos[0] = sTem[1];
        //     UAV->fPos[1] = sTem[2];
        //     UAV->fVel[0] = sTem[3];
        //     UAV->fVel[1] = sTem[4];
        //     break;
        // }
        //     // 改变收发模式
        // case CHANGE:
        //     vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
        //     // 数据1计数，数据2为发送地址
        //     UAV->uCnt = sTem[0];
        //     break;
        //     // 接收基站请求的发送指令与其他无人机通讯
        // case Send:
        //     vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
        //     UAV->uCnt = sTem[0];
        //     if (NRF_SPIx == NRF1_SPIx)
        //         printf("SPI1 %d\n", sTem[0]);
        //     else
        //         printf("SPI2 %d\n", sTem[0]);
        //     // // 获取发送的地址
        //     // vAddr_Decode(UAV, sTem[1]);
        //     // printf("%d:", UAV->uCnt);
        //     // for (int i = 0; i < UAV->uCnt; i++)
        //     // {
        //     //     printf(" %d", UAV->Send_Addr[i]);
        //     // }
        //     // while (1)
        //     //     ;
        //     break;
        default:
            printf("eFuc_M = %x Out\r\n", eFuc_M);
            break;
        }
        if (UAV != NULL)
            // 接收计数
            UAV->RX_Time++;

        return 1;
    }
    else
        return 0;
}
/*************************************************************
 * 广播监听所有信息，解码UAV和地面站广播的信息
 * 地面站广播无人机队形，所有无人机的Pos
 * 地面站指定无人机
 **************************************************************/
u8 nNRF_RX_INFO_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    u8 *uBuf = NULL;
    s16 sTem[20] = {0};
    // 定位广播的无人机
    static _UAV_NRF *RX_UAV = NULL;

    // 接收来自何处的信息
    uBuf = uNRF_Rx_Info(NRF_SPIx, UAV);
    u8 sum = 0;

    if (uBuf != NULL)
    {
        // uLen接收的数据长度：uBuf[3]+4
        u8 uLen = *(uBuf + guNRF_Head_Len - 1) + guNRF_Head_Len;
        // 功能字Buf[2]
        E_FUC_MODE eFuc_M = (E_FUC_MODE)*(uBuf + guNRF_Head_Len - 2);
        // 帧头2+功能字1+数据长度1=4
        u8 uBias = guNRF_Head_Len;
        for (u8 i = 0; i < uLen; i++)
            sum += *(uBuf + i);

        if (!(sum == uBuf[uLen]))
            return 0; // 判断sum校验位
        if (!(*(uBuf) == FHead[0] && *(uBuf + 1) == FHead[1]))
            return 0; // 判断帧头(遥控到无人机)

        // 通过地址确定是哪个无人机发送的
        switch (UAV->uReSendAddr)
        {
            // 地面站指定队形
        case 0:
            RX_UAV = &G1;
            break;
            // 领导者1信息
        case 1:
            RX_UAV = &Leader1;
            break;
            // 领导者2信息
        case 2:
            RX_UAV = &Leader2;
            break;
            // 跟随者1信息
        case 3:
            RX_UAV = &Follower1;
            break;
            // 跟随者2信息
        case 4:
            RX_UAV = &Follower2;
            break;
            // 跟随者3信息
        case 5:
            RX_UAV = &Follower3;
            break;

        default:
            RX_UAV = NULL;
            break;
        }

        switch (eFuc_M)
        {

        default:
            printf("eFuc_M = %x Out\r\n", eFuc_M);
            break;

            // 若功能字为leader1,使L1广播一次自身位置
        case FUC_LEADER1:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            // 存入信息
            vSet_UAV_INFO(RX_UAV, &sTem[0]);
            // 计数转发送模式
            if (UAV == &Leader2)
                UAV->Flag = 1;
            break;

            // 若功能字为leader2,使L2广播一次自身位置
        case FUC_LEADER2:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            // 存入信息
            vSet_UAV_INFO(RX_UAV, &sTem[0]);
            // 计数转发送模式
            if (UAV == &Follower1)
                UAV->Flag = 1;
            break;

            // 若功能字为Follower1,使F1广播一次自身位置
        case FUC_FOLLOWER1:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            // 存入信息
            vSet_UAV_INFO(RX_UAV, &sTem[0]);
            // 计数转发送模式
            if (UAV == &Follower2)
                UAV->Flag = 1;
            break;

            // 若功能字为Follower2,使F2广播一次自身位置
        case FUC_FOLLOWER2:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            vSet_UAV_INFO(RX_UAV, &sTem[0]);
            // 计数转发送模式
            if (UAV == &Follower3)
                UAV->Flag = 1;
            break;

            // 若功能字为Follower3,使F3广播一次自身位置
        case FUC_FOLLOWER3:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            vSet_UAV_INFO(RX_UAV, &sTem[0]);
            // 计数转发送模式
            if (UAV == &G1)
                UAV->Flag = 1;
            break;

        case FUC_GROUND:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            vSet_UAV_INFO(RX_UAV, &sTem[0]);
            // 计数转发送模式
            if (UAV == &Leader1)
                UAV->Flag = 1;
            break;

        case Send:
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            // 计数转发送模式
            UAV->Flag = 1;
            printf("%d", sTem[0]);
            // vSet_UAV_INFO(RX_UAV, &sTem[0]);

            break;
        }

        // 若接收到指定地址的数据，进入发送模式
        if (UAV->Flag)
        {
            UAV->Flag = 0;
            // printf("TX %d ", UAV->pSelf_Addr[0]);
#ifndef test_board
            vUAV_TX(UAV, (UAV_ADDR)UAV->pSelf_Addr[0]);
            vUAV_NRF_Mode(UAV, NRF_SPIx);
            UAV->uLastWakeTime = uGetSysTickCnt();
#endif
        }

        // 接收计数
        UAV->RX_Time++;

        return 1;
    }
    else
        return 0;
}

/****************************************************************
 * NRF Tx发送信息编码
 ****************************************************************/
u8 vNRF_TX_Frame_Encode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    vDelay_ms(20);
    static int i = 0, Status;
    i++;
    // 发送位置速度加速度最多32个字节，16位数据，两轴位置，速度，加速度(可选高度)
    u8 uHlen = sizeof(FHead) / sizeof(FHead[0]);
    u8 uCnt;
    float fUAV_Status[10] = {i};

    u8 uLen = sizeof(fUAV_Status) / sizeof(fUAV_Status[0]);

    // 发送数据，存在发送不达可能，发送完毕后自动进入接受模式
    fUAV_Status[1] = UAV->pSelf_Addr[0];
    uCnt = uTx_FtoS16(FHead, uHlen, xWhoamI(UAV), FCHECK_SUM, TxBuf, fUAV_Status, uLen, 1);
    Status = uNRF_Frame_Send(TxBuf, uCnt, NRF_SPIx);

#ifndef test_board
    vUAV_RX(UAV);
    vUAV_NRF_Mode(UAV, NRF_SPIx);
#endif

    // 检查发送状态
    return xCheck_Send_Status(UAV, Status);
}

/*********************************************END OF FILE**********************/
// 无人机编队通讯模式控制
void vUAV_NRF_Mode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    UAV->uLastWakeTime = uGetSysTickCnt();
    switch (UAV->Mode)
    {
    // UAV发送模式
    case TX_MODE:
        // printf("add %d", UAV->pSelf_Addr[0]);
        vNRF_TX_Mode(UAV->uChannel, UAV->pTX_Addr, NRF_SPIx);
        break;

    // UAV接收模式配置或遥控器接收配置
    case RX_MODE:
        vNRF_RX_ALL(UAV->uChannel, NRF_SPIx);
        break;

    default:
        break;
    }
}

int uUAV_Swarm(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{

    if (UAV->Mode == TX_MODE)
        return vNRF_TX_Frame_Encode(UAV, NRF_SPIx);
    else
        // return nNRF_RX_Frame_Decode(UAV, NRF_SPIx);
        return nNRF_RX_INFO_Decode(UAV, NRF_SPIx);
}

/**
 * @brief 无人机通讯结构体初始化
 *
 * @param UAV
 * @param addr
 */
void vUAV_Init(_UAV_NRF *UAV, UAV_ADDR addr)
{
    UAV->pSelf_Addr = xGetAddr(addr);
    UAV->Mode = RX_MODE;
    UAV->pTX_Addr = NULL;
    UAV->uChannel = CHANNEL;
    UAV->uLastWakeTime = uGetSysTickCnt();
}

/**
 * @brief 无人机写为发送模式，并写入发送地址
 *
 * @param UAV 无人机通信结构体
 */
void vUAV_TX(_UAV_NRF *UAV, UAV_ADDR send_addr)
{
    UAV->pTX_Addr = xGetAddr(send_addr);
    UAV->Mode = TX_MODE;
}

/**
 * @brief 无人机写为接收模式
 *
 * @param UAV 无人机通信结构体
 */
void vUAV_RX(_UAV_NRF *UAV)
{
    UAV->pTX_Addr = NULL;
    UAV->Mode = RX_MODE;
}

/**
 * @brief
 *
 * @param UAV
 * @param uStatus
 * @return int  发送成功返回1，发送失败返回0
 */
int xCheck_Send_Status(_UAV_NRF *UAV, uint8_t uStatus)
{
    // 诊断发送数据
    if (uStatus == MAX_RT)
        UAV->TX_MAX++;
    else if (uStatus == TX_DS)
    {
        // printf("Send\r\n");
        UAV->TX_Send++;
        return 1;
    }
    else
        UAV->TX_Err++;

    return 0;
}
/***************************************************************************
 * @brief  配置NRF模块进入接收模式
 * @param
 *		@arg uChannel：选择nRF的通信频段0-125之间
 *		@arg NRF_SPIx：选择SPIx
 * @retval 无
 **************************************************************************/
void vNRF_RX_Mode(u8 uChannel, u8 *TxAddr, SPI_TypeDef *NRF_SPIx)
{
    if (TxAddr == NULL)
    {
        printf("NULL addr\n");
        return;
    }

    // printf("channel %d RX addr %d %d %d %d %d\r\n", uChannel, TxAddr[0], TxAddr[1], TxAddr[2], TxAddr[3], TxAddr[4]);
    /*CE拉低，配置工作模式*/
    vNRF_CE_LOW(NRF_SPIx);

    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P0, TxAddr, RX_ADR_WIDTH, NRF_SPIx); // 设置RX节点地址0
    uNRF_WriteBuf(NRF_WRITE_REG + TX_ADDR, TxAddr, TX_ADR_WIDTH, NRF_SPIx);    // 写TX节点地址
    uNRF_WriteReg(NRF_WRITE_REG + SETUP_RETR, 0x1a, NRF_SPIx);                 // 设置自动重发间隔时间:500us + 86us;最大自动重发次数:10次 2M波特率下
    uNRF_WriteReg(NRF_WRITE_REG + EN_AA, 0x01, NRF_SPIx);                      // 使能通道0的自动应答
    uNRF_WriteReg(NRF_WRITE_REG + EN_RXADDR, 0x01, NRF_SPIx);                  // 使能通道0的接收地址
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P0, RX_PLOAD_WIDTH, NRF_SPIx);         // 设置数据管道0的有效数据宽度

    uNRF_WriteReg(NRF_WRITE_REG + RF_CH, uChannel, NRF_SPIx); // 设置射频的通信频道
    uNRF_WriteReg(NRF_WRITE_REG + RF_SETUP, 0x0f, NRF_SPIx);  // 设置TX发射参数,0db增益,2Mbps,低噪声增益开启

    uNRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0f, NRF_SPIx); // IRQ收发中断使能,16位CRC,接收模式

    /*CE拉高，进入接收模式*/
    vNRF_CE_HIGH(NRF_SPIx);
    // vDelay_us(15);
}

/***************************************************************************
 * @brief 配置NRF模块进入发送模式
 *
 * @param uChannel 选择nRF的通信频段0-125之间
 * @param TxAddr 发射地址
 * @param NRF_SPIx 选择NRF模块
 * @param uNum 地址长度
 **************************************************************************/
void vNRF_TX_Mode(u8 uChannel, u8 *TxAddr, SPI_TypeDef *NRF_SPIx)
{
    if (TxAddr == NULL)
    {
        printf("NULL addr\n");
        return;
    }
    /*CE拉低，配置工作模式*/
    vNRF_CE_LOW(NRF_SPIx);
    // printf("channel %d TX addr %d %d %d %d %d\r\n", uChannel, TxAddr[0], TxAddr[1], TxAddr[2], TxAddr[3], TxAddr[4]);
    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P0, TxAddr, TX_ADR_WIDTH, NRF_SPIx); // 为了应答接收设备，接收通道0地址和发送地址相同
    uNRF_WriteBuf(NRF_WRITE_REG + TX_ADDR, TxAddr, TX_ADR_WIDTH, NRF_SPIx);    // 为使能ACK,配置发射方的发射地址TX_ADR_WIDTH

    uNRF_WriteReg(NRF_WRITE_REG + EN_AA, 0x01, NRF_SPIx);     // 使能数据管道0的自动应答ACK
    uNRF_WriteReg(NRF_WRITE_REG + EN_RXADDR, 0x01, NRF_SPIx); // 使能数据管道0接收地址

    uNRF_WriteReg(NRF_WRITE_REG + SETUP_RETR, 0x1a, NRF_SPIx); // 设置自动重发间隔时间:500us + 86us;最大自动重发次数:10次 2M波特率下

    uNRF_WriteReg(NRF_WRITE_REG + RF_CH, uChannel, NRF_SPIx); // 设置射频的通信频道
    uNRF_WriteReg(NRF_WRITE_REG + RF_SETUP, 0x0f, NRF_SPIx);  // 设置TX发射参数,0db增益,2Mbps,低噪声增益开启

    uNRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0e, NRF_SPIx); // IRQ中断使能,16位CRC,发送模式

    /*CE拉高，进入发送模式*/
    vNRF_CE_HIGH(NRF_SPIx);
    // vDelay_us(15);
}

/**
 * @brief 返回发送地址指针
 *
 * @param addr
 * @return u8* 地址指针
 */
u8 *xGetAddr(UAV_ADDR addr)
{
    switch (addr)
    {
    case L1:
        return &Leader1_ADDR[0];
    case L2:
        return &Leader2_ADDR[0];
    case F1:
        return &Follower1_ADDR[0];
    case F2:
        return &Follower2_ADDR[0];
    case F3:
        return &Follower3_ADDR[0];
    case Ground1:
        return &Ground1_ADDR[0];
    case Ground2:
        return &Ground2_ADDR[0];
    case Remote_Addr:
        return &Remote_ADDR[0];

    default:
        return NULL;
    }
}

// 确认发送的是哪个
E_FUC_MODE xWhoamI(_UAV_NRF *UAV)
{
    if (UAV == &Leader1)
    {
        return FUC_LEADER1;
    }
    else if (UAV == &Leader2)
    {
        return FUC_LEADER2;
    }
    else if (UAV == &Follower1)
    {
        return FUC_FOLLOWER1;
    }
    else if (UAV == &Follower2)
    {
        return FUC_FOLLOWER2;
    }
    else if (UAV == &Follower3)
    {
        return FUC_FOLLOWER3;
    }
    else
    {
        return FUC_GROUND;
    }
}

void vSet_UAV_INFO(_UAV_NRF *UAV, s16 *data)
{
    UAV->fPos[0] = data[0];
    UAV->fPos[1] = data[1];
    UAV->fVel[0] = data[2];
    UAV->fVel[1] = data[3];
}
/**
 * @brief 监听广播
 *
 * @param uChannel
 * @param NRF_SPIx
 */
void vNRF_RX_ALL(u8 uChannel, SPI_TypeDef *NRF_SPIx)
{

    /*CE拉低，配置工作模式*/
    vNRF_CE_LOW(NRF_SPIx);

    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P0, (u8 *)Ground1_ADDR, RX_ADR_WIDTH, NRF_SPIx); // 设置RX节点地址0
    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P1, (u8 *)Leader1_ADDR, RX_ADR_WIDTH, NRF_SPIx); // 设置RX节点地址1
    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P2, &Leader2_ADDR[0], 1, NRF_SPIx);              // 设置RX节点地址2
    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P3, &Follower1_ADDR[0], 1, NRF_SPIx);            // 设置RX节点地址3
    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P4, &Follower2_ADDR[0], 1, NRF_SPIx);            // 设置RX节点地址4
    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P5, &Follower3_ADDR[0], 1, NRF_SPIx);            // 设置RX节点地址5

    uNRF_WriteReg(NRF_WRITE_REG + SETUP_RETR, 0x1a, NRF_SPIx);         // 设置自动重发间隔时间:500us + 86us;最大自动重发次数:10次 2M波特率下
    uNRF_WriteReg(NRF_WRITE_REG + EN_AA, 0x3f, NRF_SPIx);              // 使能通道0的自动应答
    uNRF_WriteReg(NRF_WRITE_REG + EN_RXADDR, 0x3f, NRF_SPIx);          // 使能通道0的接收地址
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P0, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道0的有效数据宽度
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P1, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道1的有效数据宽度
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P2, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道2的有效数据宽度
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P3, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道3的有效数据宽度
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P4, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道4的有效数据宽度
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P5, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道5的有效数据宽度

    uNRF_WriteReg(NRF_WRITE_REG + RF_CH, uChannel, NRF_SPIx); // 设置射频的通信频道
    uNRF_WriteReg(NRF_WRITE_REG + RF_SETUP, 0x0f, NRF_SPIx);  // 设置TX发射参数,0db增益,2Mbps,低噪声增益开启

    uNRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0f, NRF_SPIx); // IRQ收发中断使能,16位CRC,接收模式

    /*CE拉高，进入接收模式*/
    vNRF_CE_HIGH(NRF_SPIx);
    // vDelay_us(15);
}

void vNRF_RX_Remote(u8 uChannel, SPI_TypeDef *NRF_SPIx)
{

    /*CE拉低，配置工作模式*/
    vNRF_CE_LOW(NRF_SPIx);

    uNRF_WriteBuf(NRF_WRITE_REG + RX_ADDR_P0, (u8 *)Remote_ADDR, RX_ADR_WIDTH, NRF_SPIx); // 设置RX节点地址0

    uNRF_WriteReg(NRF_WRITE_REG + SETUP_RETR, 0x1a, NRF_SPIx);         // 设置自动重发间隔时间:500us + 86us;最大自动重发次数:10次 2M波特率下
    uNRF_WriteReg(NRF_WRITE_REG + EN_AA, 0x01, NRF_SPIx);              // 使能通道0的自动应答
    uNRF_WriteReg(NRF_WRITE_REG + EN_RXADDR, 0x01, NRF_SPIx);          // 使能通道0的接收地址
    uNRF_WriteReg(NRF_WRITE_REG + RX_PW_P0, RX_PLOAD_WIDTH, NRF_SPIx); // 设置数据管道0的有效数据宽度

    uNRF_WriteReg(NRF_WRITE_REG + RF_CH, uChannel, NRF_SPIx); // 设置射频的通信频道
    uNRF_WriteReg(NRF_WRITE_REG + RF_SETUP, 0x0f, NRF_SPIx);  // 设置TX发射参数,0db增益,2Mbps,低噪声增益开启

    uNRF_WriteReg(NRF_WRITE_REG + CONFIG, 0x0f, NRF_SPIx); // IRQ收发中断使能,16位CRC,接收模式

    /*CE拉高，进入接收模式*/
    vNRF_CE_HIGH(NRF_SPIx);
    // vDelay_us(15);
}
/**************************************************************************
 * @brief 用于从nRF的接收缓冲区中读出数据
 *
 * @param NRF_SPIx 选择NRF模块
 * @return u8* 返回数据地址指针或空地址
 *************************************************************************/
u8 *uNRF_Rx_Info(SPI_TypeDef *NRF_SPIx, _UAV_NRF *UAV)
{
    extern u8 suRxBuf[RX_PLOAD_WIDTH]; // 接收数据缓存

    u8 uState;
    vNRF_CE_HIGH(NRF_SPIx); // 进入接收模式

    // 若寄存器存在数据则直接读出，否则等待接收
    if (xNRF_Read_IRQ(NRF_SPIx) == 0)
    {
    }
    else
    {
        // 超时自动重发机制
        if (!xGet_NRFx_Semaphore(NRF_SPIx)) // 等待数据
        {
            UAV->uLastWakeTime = uGetSysTickCnt();
            vUAV_TX(UAV, (UAV_ADDR)UAV->pSelf_Addr[0]);
            vUAV_NRF_Mode(UAV, NRF_SPIx);
            printf("UAV %d SELF CHANGE\n", UAV->pSelf_Addr[0]);
            return NULL;
        }
    }

    vNRF_CE_LOW(NRF_SPIx); // 进入待机模式

    uState = uNRF_ReadReg(STATUS, NRF_SPIx); // 读取status寄存器的值
    uNRF_WriteReg(NRF_WRITE_REG + STATUS, uState, NRF_SPIx);

    vNRF_CE_HIGH(NRF_SPIx); // 进入接收模式
    /*判断是否接收到数据*/
    if (uState & RX_DR) // 接收到数据
    {
        uNRF_ReadBuf(RD_RX_PLOAD, suRxBuf, RX_PLOAD_WIDTH, NRF_SPIx); // 读取数据
        uNRF_WriteReg(FLUSH_RX, NOP, NRF_SPIx);                       // 清除RX FIFO寄存器
        // printf("from '%d' ", (uState & 0x0e) >> 1);
        UAV->uReSendAddr = (uState & 0x0e) >> 1;
        return suRxBuf;
    }
    else
    {
        printf("RX NULL\r\n");
        return NULL;
    }
}
