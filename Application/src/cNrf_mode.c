#include "cNrf_mode.h"
#include "wSysTick_Delay.h"
#include "cSPI.h"
#include "wCommunication.h"
#include "semphr.h"
#define MAVLINK_ALIGNED_FIELDS 0
#include "common/mavlink.h"
extern volatile uint16_t RC_Cnt;
extern volatile TickType_t RC_LastFrameTick;
extern volatile uint8_t RC_FrameSeen;
NRF_Receive NRF_Rx_Buf;
/* Keep MAVLink RC values in the 1000-2000 range expected by cRemote.c. */
static int16_t sRC_MapStick(uint16_t value)
{
    return (int16_t)value;
}

/* 按钮状态转换 */
static int16_t sRC_MapButton(uint16_t value)
{
    return (value >= 1500U) ? 2000 : 1000;
}
u8 guNRF_Head_Len = 4; // 帧头2个加1个功能字加1位数据长度

u8 RxBuf[RX_PLOAD_WIDTH]; // 接收数据缓存
u8 TxBuf[RX_PLOAD_WIDTH]; // 发送数据缓存

_UAV_NRF *UAV_Self = &Follower2;
_UAV_NRF Leader1, Leader2, Follower1, Follower2, Follower3, G1, G2;
u8 Leader1_ADDR[TX_ADR_WIDTH] = {L1, 0xE7, 0xD3, 0xF0, 0x35}; // 领导者1发送地址
u8 Leader2_ADDR[TX_ADR_WIDTH] = {L2, 0xE7, 0xD3, 0xF0, 0x35}; // 领导者2发送地址

u8 Follower1_ADDR[TX_ADR_WIDTH] = {F1, 0xE7, 0xD3, 0xF0, 0x35}; // 跟随者1接收地址
u8 Follower2_ADDR[TX_ADR_WIDTH] = {F2, 0xE7, 0xD3, 0xF0, 0x35}; // 跟随者2接收地址
u8 Follower3_ADDR[TX_ADR_WIDTH] = {F3, 0xE7, 0xD3, 0xF0, 0x35}; // 跟随者3接收地址

u8 Ground1_ADDR[TX_ADR_WIDTH] = {Ground1, 0x43, 0x10, 0x10, 0x01}; // 接收领导者1数据接收地址

u8 Remote_ADDR[TX_ADR_WIDTH] = {0x34, 0x43, 0x10, 0x10, 0x01}; // 遥控器控制接收地址

E_FUC_MODE xWhoamI(_UAV_NRF *UAV);
u8 xWhereFrom(E_FUC_MODE Func_Mode);
// #define test_board

/*************************************************************
 *NRF Rx接收信息解码，用于接收遥控器数据
 **************************************************************/
u8 nRemote_RX_Frame_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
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
        E_FUC_MODE eFuc_M = (E_FUC_MODE) * (uBuf + guNRF_Head_Len - 2);
        // 帧头2+功能字1+数据长度1=4
        u8 uBias = guNRF_Head_Len;
        for (u8 i = 0; i < uLen; i++)
            sum += *(uBuf + i);

        if (!(sum == uBuf[uLen]))
            return 0; // 判断sum校验位
        if (!(*(uBuf) == FHead[0] && *(uBuf + 1) == FHead[1]))
            return 0; // 判断帧头(遥控到无人机)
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
        case FUC_RCDATA: // 获得遥控值RPY thr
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
            break;
        }

        default:
            // printf("eFuc_M = %x Out\r\n", eFuc_M);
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
/*****************************************************************************************************/
/*****************************************************************************************************/
/*****************************************************************************************************/
/*****************************************************************************************************/
/*********************************************END OF FILE*********************************************/
/*****************************************************************************************************/
/*****************************************************************************************************/
/*****************************************************************************************************/
/*****************************************************************************************************/
/**
 *
 * @brief 无人机集群通讯接收程序
 *
 * @param UAV 进入接受模式的无人机
 * @param NRF_SPIx 使用哪个SPI
 * @return u8 是否成功接收
 */
u8 nSwarm_RX_Frame_Decode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    u8 *uBuf = NULL;
    s16 sTem[20] = {0};

    uBuf = uNRF_Rx_OK(NRF_SPIx);

    u8 sum = 0;
    if (uBuf != NULL)
    {

        // UAV->uLastWakeTime = uGetSysTickCnt();
        // uLen接收的数据长度：uBuf[3]+4
        u8 uLen = *(uBuf + guNRF_Head_Len - 1) + guNRF_Head_Len;
        // 功能字Buf[2]
        E_FUC_MODE eFuc_M = (E_FUC_MODE) * (uBuf + guNRF_Head_Len - 2);
        // 帧头2+功能字1+数据长度1=4
        u8 uBias = guNRF_Head_Len;
        for (u8 i = 0; i < uLen; i++)
            sum += *(uBuf + i);

        if (!(sum == uBuf[uLen]))
            return 0; // 判断sum校验位
        if (!(*(uBuf) == FHead[0] && *(uBuf + 1) == FHead[1]))
            return 0; // 判断帧头(遥控到无人机)
        // 若发送的主机是他本身要传递广播的哪个主机，且本身处于TX状态2
        if (xWhereFrom(eFuc_M) == UAV->xNext_Addr && UAV->Connect == TX_Status2)
        {
            xSemaphoreGive(hConnect_Ready);
        };
        switch (eFuc_M)
        {
            // 接收地面站数据
        case FUC_GROUND:
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            G1.uCnt = sTem[0];
            G1.fPos[0] = sTem[1];
            G1.fPos[1] = sTem[2];

            G1.Flag++;
            // UAV->fVel[0] = sTem[3];
            // UAV->fVel[1] = sTem[4];
            break;
        }
            // 接收Leader1无人机数据
        case FUC_LEADER1:
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            Leader1.Flag++;
            vSet_UAV_INFO(&Leader1, &sTem[0]);
            break;
        }
        // 接收Follower1无人机数据
        case FUC_FOLLOWER1:
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            Follower1.Flag++;
            vSet_UAV_INFO(&Follower1, &sTem[0]);
            break;
        }
            // 接收Follower2无人机数据
        case FUC_FOLLOWER2:
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            Follower2.Flag++;
            vSet_UAV_INFO(&Follower2, &sTem[0]);
            break;
        }
            // 接收方，广播权交接校验状态1
        case Connect_Build1:
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            u8 Data = sTem[0];
            UAV->test = Data;

            // 若自身为接收广播权的主机，对应首地址，进入接收方的接收状态1
            if (Data == UAV->pSelf_Addr[0])
            {
                UAV->Connect = RX_Status1;
            }
            break;
        }
            // 发送方，广播权交接校验状态2
        case Connect_Build2:
        {
            vBuf_BtoI(sTem, uBuf, uBias, (uLen - uBias) / 2);
            u8 Data = sTem[0];
            // 若为传递广播权的主机，完成接收返回响应包和自身首地址，且本机出于发送方状态2
            if (Data == UAV->xNext_Addr)
            {
                // if (UAV->Connect == TX_Status2)
                {
                    xSemaphoreGive(hConnect_Ready);
                }
            }
            break;
        }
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

        default:
            printf("Swarm Rx eFuc_M = %x Out\r\n", eFuc_M);
            break;
        }
        // 接收计数
        if (UAV != NULL)
            UAV->RX_Time++;

        return 1;
    }
    else
        return 0;
}

/**
 * @brief 无人机集群发送数据函数
 *
 * @param UAV
 * @param NRF_SPIx
 * @return u8
 */
u8 nSwarm_TX_Frame_Encode(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    static int i = 0, Status;
    i++;

    u8 uHlen = sizeof(FHead) / sizeof(FHead[0]);
    u8 uCnt;
    float fUAV_Status[6] = {i};

    u8 uLen = sizeof(fUAV_Status) / sizeof(fUAV_Status[0]);

    // 发送数据，存在发送不达可能，发送完毕后自动进入接收模式
    fUAV_Status[1] = 3.14f;
    // 暂只传输整数类型数据
    uCnt = uTx_FtoS16(FHead, uHlen, xWhoamI(UAV), FCHECK_SUM, TxBuf, fUAV_Status, uLen, 1000);
    Status = uNRF_Frame_Send(TxBuf, uCnt, NRF_SPIx);
    if (i == 5)
    {
        i = 0;
    }
    // 检查发送状态
    return xCheck_Send_Status(UAV, Status);
}

/**
 * @brief 两次校验，将发送模式传递到下个主机
 *
 * @return true
 * @return false
 */
bool xTransfer_BroadCast(_UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    u8 uHlen = sizeof(FHead) / sizeof(FHead[0]);
    u8 uCnt, Status;
    float Data;
    switch (UAV->Connect)
    {
        // 发送方，广播权校验状态1
    case TX_Status1:
        if (UAV->Mode != TX_MODE)
        {
            vUAV_NRF_Mode(TX_MODE, UAV, Self_NRF_SPIx);
        }
        // 数据包为下个获取广播权的主机地址
        Data = (float)UAV->xNext_Addr;
        // 发送方，发送校验包，包含接收广播权的主机首地址
        uCnt = uTx_FtoS16(FHead, uHlen, Connect_Build1, FCHECK_SUM, TxBuf, &Data, 1, 1);
        Status = uNRF_Frame_Send(TxBuf, uCnt, NRF_SPIx);
        // 检查发送状态,若成功发送，则进入状态2等待响应包数据
        // if (xCheck_Send_Status(UAV, Status))
        {
            vUAV_NRF_Mode(RX_MODE, UAV, Self_NRF_SPIx);
            UAV->Connect = TX_Status2;
            UAV->Flag = 0;
        }
        break;

        // 发送方，广播权校验状态2
        // 确认接收到数据，进入接收模式
    case TX_Status2:
        UAV->Flag++;
        // 发送方，传递广播权，获取校验包的响应数据，完成交接工作
        if (xSemaphoreTake(hConnect_Ready, 0))
        {
            UAV->uLastWakeTime = uGetSysTickCnt();
            UAV->Connect = Complete;
            vReset_Info(UAV_Self);
        }
        if (UAV->Flag >= 5)
        {
            UAV->Connect = TX_Status1;
            UAV->Flag = 0;
        }
        break;

        // 接收方，广播权接收状态1，返回给发送方一个响应包，数据包含自己的首地址
    case RX_Status1:
        if (UAV->Mode != TX_MODE)
        {
            vUAV_NRF_Mode(TX_MODE, UAV, Self_NRF_SPIx);
        }
        UAV->Connect = RX_Status2;
        break;
    case RX_Status2:

        Data = (float)UAV->pSelf_Addr[0];
        // 填充数据，发送传递值
        uCnt = uTx_FtoS16(FHead, uHlen, Connect_Build2, FCHECK_SUM, TxBuf, &Data, 1, 1);
        Status = uNRF_Frame_Send(TxBuf, uCnt, NRF_SPIx);

        // 检查发送状态,若成功发送，则进入状态2等待数据
        if (xCheck_Send_Status(UAV, Status))
        {
            UAV->uLastWakeTime = uGetSysTickCnt();
            UAV->Connect = Complete;
            vReset_Info(UAV_Self);
        }
        break;

        // 交接完成
    case Complete:
        return true;
        break;

    case err404:
        vUAV_NRF_Mode(RX_MODE, UAV, Self_NRF_SPIx);
        UAV->Connect = Complete;
        break;
    default:
        UAV->Connect = err404;
        break;
    }
    return false;
}
// 无人机编队通讯模式控制
void vUAV_NRF_Mode(NRF24L01_MODE MODE, _UAV_NRF *UAV, SPI_TypeDef *NRF_SPIx)
{
    UAV->Mode = MODE;
    switch (UAV->Mode)
    {
    // UAV发送模式
    case TX_MODE:
        vNRF_TX_Mode(UAV->uChannel, UAV->pSelf_Addr, NRF_SPIx);
        break;

    // UAV接收模式配置或遥控器接收配置
    case RX_MODE:
        vNRF_RX_ALL(UAV->uChannel, NRF_SPIx);
        break;

    default:
        break;
    }
    // UAV->uLastWakeTime = uGetSysTickCnt();
}

/**
 * @brief 无人机初始化函数
 *
 * @param UAV
 */
void vSwarmUAV_Init(_UAV_NRF *UAV)
{
    UAV_ADDR addr = xWhereFrom(xWhoamI(UAV));
    vUAV_Init(UAV, addr);
    switch (addr)
    {
    case L1:
        UAV->xNext_Addr = F1;
        break;
    case F1:
        UAV->xNext_Addr = F2;
        break;
    case F2:
        UAV->xNext_Addr = Ground1;
        break;
    case Ground1:
        UAV->xNext_Addr = L1;
        break;

    default:
        break;
    }
    vUAV_NRF_Mode(RX_MODE, UAV, Self_NRF_SPIx);
}
/**
 * @brief 无人机通讯结构体 初始化
 *
 * @param UAV
 * @param addr
 */
void vUAV_Init(_UAV_NRF *UAV, UAV_ADDR addr)
{
    UAV->Mode = Empty;
    UAV->Connect = Complete;
    UAV->uChannel = CHANNEL;
    UAV->pSelf_Addr = xGetAddr(addr);
    UAV->uLastWakeTime = uGetSysTickCnt();
}

/**
 * @brief 检查当前信息是否发送成功，写入状态量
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
        UAV->TX_Send++;
        // UAV->uLastWakeTime = uGetSysTickCnt();
        return 1;
    }
    else
        UAV->TX_Err++;

    return 0;
}

/**
 * @brief 无人机进入接收模式，监听指定频道的信息
 *
 * @param uChannel
 * @param TxAddr
 * @param NRF_SPIx
 */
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

/**
 * @brief 将无人机配置为发送模式，指定频道和地址发送信息
 *
 * @param uChannel
 * @param TxAddr
 * @param NRF_SPIx
 */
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
 * @brief 返回当前地址的首地址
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

    case Remote_Addr:
        return &Remote_ADDR[0];

    default:
        return NULL;
    }
}

/**
 * @brief 确定当前无人机发送的频道
 *
 * @param UAV
 * @return E_FUC_MODE
 */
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

/**
 * @brief 通过功能字判断从哪个主机来
 *
 * @param Func_Mode
 * @return u8*
 */
u8 xWhereFrom(E_FUC_MODE Func_Mode)
{
    switch (Func_Mode)
    {
    case FUC_LEADER1:
        return Leader1_ADDR[0];
    case FUC_LEADER2:
        return Leader2_ADDR[0];
    case FUC_FOLLOWER1:
        return Follower1_ADDR[0];
    case FUC_FOLLOWER2:
        return Follower2_ADDR[0];
    case FUC_FOLLOWER3:
        return Follower3_ADDR[0];
    case FUC_GROUND:
        return Ground1_ADDR[0];

    case Remote_Addr:
        return Remote_ADDR[0];

    default:
        return NULL;
    }
}

/**
 * @brief 写入当前无人机位置信息
 *
 * @param UAV
 * @param data
 */
void vSet_UAV_INFO(_UAV_NRF *UAV, s16 *data)
{
    UAV->fPos[0] = data[0];
    UAV->fPos[1] = data[1];
    UAV->fPos[2] = data[2];
    UAV->fVel[0] = data[3];
    UAV->fVel[1] = data[4];
    UAV->fVel[2] = data[5];
}

/**
 * @brief 无人机配置为监听模式，监听频段信号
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

/**
 * @brief 将Nrf配置为遥控模式
 *
 * @param uChannel
 * @param NRF_SPIx
 */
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

/**
 * @brief 重置无人机的接发数据信息
 *
 * @param UAV
 */
void vReset_Info(_UAV_NRF *UAV)
{
    UAV->Flag = 0;
    UAV->TX_MAX = 0;
    UAV->TX_Send = 0;
    UAV->TX_Err = 0;
    UAV->Time = 0;
    UAV->RX_Time = 0; // 接收次数
    G1.Flag = 0;
    Leader1.Flag = 0;
    Follower1.Flag = 0;
    Follower2.Flag = 0;
}

/**
 * @brief DIY270 遥控器 MAVLink 接收任务
 * @note  通过 nRF24L01 接收 32 字节载荷，解析 RC_CHANNELS_OVERRIDE 并写入 NRF_Rx_Buf
 */
void vRemote_MAVLink_Test_Task(void *parameter)
{
    static mavlink_message_t mavMsg;
    static mavlink_status_t mavStatus;
    mavlink_rc_channels_override_t rc;
    u8 *pRxBuf;
    u8 i;

    (void)parameter;

    /* 初始化 nRF24L01 遥控接收模式（频道 40） */
    vNRF_RX_Remote(40, Self_NRF_SPIx);
    printf("\r\n[RC TEST] MAVLink RX READY\r\n");
    printf("RF Channel = 40\r\n");

    while (1)
    {
        pRxBuf = uNRF_Rx_OK(Self_NRF_SPIx);
        if (pRxBuf == NULL)
        {
            vTaskDelay(1);
            continue;
        }

        /* 逐字节送入 MAVLink 解析器 */
        for (i = 0; i < RX_PLOAD_WIDTH; i++)
        {
            if (!mavlink_parse_char(MAVLINK_COMM_0, pRxBuf[i], &mavMsg, &mavStatus))
                continue;
            if (mavMsg.msgid != MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE)
                continue;

            mavlink_msg_rc_channels_override_decode(&mavMsg, &rc);

            /* 校验 CH1~CH8 基础通道有效范围（900~2100） */
            if (rc.chan1_raw < 900 || rc.chan1_raw > 2100 ||
                rc.chan2_raw < 900 || rc.chan2_raw > 2100 ||
                rc.chan3_raw < 900 || rc.chan3_raw > 2100 ||
                rc.chan4_raw < 900 || rc.chan4_raw > 2100 ||
                rc.chan5_raw < 900 || rc.chan5_raw > 2100 ||
                rc.chan6_raw < 900 || rc.chan6_raw > 2100 ||
                rc.chan7_raw < 900 || rc.chan7_raw > 2100 ||
                rc.chan8_raw < 900 || rc.chan8_raw > 2100)
            {
                continue;
            }

            taskENTER_CRITICAL();

            /* 摇杆通道：CH1 油门、CH2 俯仰、CH9 横滚（兼容旧 8 通道发射端默认回中 1500） */
            NRF_Rx_Buf.thr   = sRC_MapStick(rc.chan1_raw);
            NRF_Rx_Buf.pitch = sRC_MapStick(rc.chan2_raw);
            if (rc.chan9_raw >= 900U && rc.chan9_raw <= 2100U)
                NRF_Rx_Buf.roll = sRC_MapStick(rc.chan9_raw);
            else
                NRF_Rx_Buf.roll = 1500;

            /* 按键通道：CH3 解锁、CH4 上锁、CH5 右转、CH6 后移、CH7 左转、CH8 前移 */
            NRF_Rx_Buf.AUX1 = sRC_MapButton(rc.chan3_raw);
            NRF_Rx_Buf.AUX2 = sRC_MapButton(rc.chan4_raw);
            NRF_Rx_Buf.AUX3 = sRC_MapButton(rc.chan5_raw);
            NRF_Rx_Buf.AUX4 = sRC_MapButton(rc.chan6_raw);
            NRF_Rx_Buf.AUX5 = sRC_MapButton(rc.chan7_raw);
            NRF_Rx_Buf.AUX6 = sRC_MapButton(rc.chan8_raw);

            /* 兼容旧偏航字段 */
            if (NRF_Rx_Buf.AUX3 && !NRF_Rx_Buf.AUX5)
                NRF_Rx_Buf.yaw = 4095;
            else if (NRF_Rx_Buf.AUX5 && !NRF_Rx_Buf.AUX3)
                NRF_Rx_Buf.yaw = 0;
            else
                NRF_Rx_Buf.yaw = 2048;

            RC_Cnt++;
            RC_LastFrameTick = xTaskGetTickCount();
            RC_FrameSeen = 1U;

            taskEXIT_CRITICAL();
        }
    }
}

