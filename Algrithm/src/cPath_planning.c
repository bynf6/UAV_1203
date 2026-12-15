#include "cPath_planning.h"
#include "cMatrix.h"
#include "wEstimation.h"

// 轨迹跟踪结构体
Path_Planner Track_path;

/**
 * @brief 三次曲线插值法实现路径规划,获取路径上的一系列点
 * 输入目标位置，直接获取路径(修改)
 * 根据起始点和终点的pos(X,Y) Vel(X,Y)，起始时间和终止时间，生成一条轨迹
 *
 * @param fPosX 终点位置x
 * @param fPosY 终点位置yz
 * @param fTime 时间
 * @param fYaw 偏航角
 * @param fVel 线速度
 */
void vCreate_Path(float fPosX, float fPosY, float fTime)
{
    float fUAV_Vel[3] = {0, 0, 0};
    float fGround_Vel[3] = {0};
    // 速度初值确保路径从无人机的前向生成
    vBodyToWorld(fEBDCM, &fUAV_Vel[0], &fGround_Vel[0]);
    // 起点
    _Path_point xStart_Point = {

        .fPos[0] = xGet_Pos(X),
        .fPos[1] = xGet_Pos(Y),
        .fVel[0] = xGet_Vel(X) + fGround_Vel[0],
        .fVel[1] = xGet_Vel(Y) + fGround_Vel[1],
        .fTime = 0,
    };

    // 终点
    _Path_point xEnd_Point = {

        .fPos[0] = fPosX,
        .fPos[1] = fPosY,
        .fVel[0] = 0,
        .fVel[1] = 0,
        .fTime = fTime,

    };
    // PRINT_INFO("Start ");
    // vShow_Path_Point(xStart_Point);
    // PRINT_INFO("End ");
    // vShow_Path_Point(xEnd_Point);

    Track_path.Point_num = 100;
    vCalculatePath_3polynomial(xStart_Point, xEnd_Point, &Track_path.fPath[0]);
    // 获取轨迹的path_num个离散点数据
    // for (int i = 0; i < path_num; i++)
    // {
    //     printf("(%4.2f,%4.2f)\n", Track_path.fPath[i].x, Track_path.fPath[i].y);
    // }
    // vShow_HeapSize();
}

/**
 * @brief 三次多项式，曲线插值法获取路径点
 *
 * @param xStart_point 起始点
 * @param xEnd_point 终点
 * @param pxPath_Points 路径结构体，将生成的路径存入该结构体
 */
void vCalculatePath_3polynomial(_Path_point xStart_point, _Path_point xEnd_point, _Point *pxPath_Points)
{
    taskENTER_CRITICAL(); // Enter the critical area //进入临界区

    // 使用0.6Kb
    int degree = 3; // 多项式维度
    // 状态矩阵，X多项式系数矩阵，Y多项式系数矩阵
    Mat P_status, X_coefficients, Y_coefficients;

    // 横项状态，纵向状态
    Mat X_status, Y_status;
    Mat P_Inv;
    int num = degree + 1; // 矩阵维度

    // printf("before 当前剩余堆内存大小: %d 字节\r\n", xPortGetFreeHeapSize()); // 查询当前剩余堆内存大小

    //  初始化
    MatCreate(&P_status, num, num); // 状态矩阵
    MatCreate(&P_Inv, num, num);    // 状态矩阵的逆

    MatCreate(&X_coefficients, num, 1); // x多项式系数矩阵
    MatCreate(&Y_coefficients, num, 1); // y多项式系数矩阵
    MatCreate(&X_status, num, 1);       // x起点终点期望状态矩阵
    MatCreate(&Y_status, num, 1);       // y起点终点期望状态矩阵
    // printf("mid 当前剩余堆内存大小: %d 字节\r\n", xPortGetFreeHeapSize()); // 查询当前剩余堆内存大小

    // 三次多项式计算
    float t0_1 = xStart_point.fTime;
    float t0_2 = t0_1 * t0_1;
    float t0_3 = t0_2 * t0_1;

    float t1_1 = xEnd_point.fTime;
    float t1_2 = t1_1 * t1_1;
    float t1_3 = t1_2 * t1_1;

    float P_Val[] = {
        1 * t0_3, 1 * t0_2, 1 * t0_1, 1,
        3 * t0_2, 2 * t0_1, 1, 0,
        1 * t1_3, 1 * t1_2, 1 * t1_1, 1,
        3 * t1_2, 2 * t1_1, 1 * 1, 0

    };

    float X_status_Val[] = {xStart_point.fPos[0], xStart_point.fVel[0], xEnd_point.fPos[0], xEnd_point.fVel[0]};
    float Y_status_Val[] = {xStart_point.fPos[1], xStart_point.fVel[1], xEnd_point.fPos[1], xEnd_point.fVel[1]};

    // 赋值
    MatSetVal(&P_status, P_Val);
    MatSetVal(&X_status, X_status_Val);
    MatSetVal(&Y_status, Y_status_Val);
    // 计算
    MatInv(&P_status, &P_Inv);
    MatMul(&P_Inv, &X_status, &X_coefficients);
    MatMul(&P_Inv, &Y_status, &Y_coefficients);

    // 打印多项式系数
    // printf("X多项式系数:");
    // MatDump(&X_coefficients);
    // printf("Y多项式系数:");
    // MatDump(&Y_coefficients);

    // 获取轨迹的path_num个离散点数据
    for (int i = 1; i <= path_num; i++)
    {
        float dt_1 = i * (xEnd_point.fTime - xStart_point.fTime) / (float)path_num;
        float dt_2 = dt_1 * dt_1;
        float dt_3 = dt_2 * dt_1;
        pxPath_Points[i - 1].x = dt_3 * X_coefficients.element[0][0] + dt_2 * X_coefficients.element[1][0] + dt_1 * X_coefficients.element[2][0] + 1 * X_coefficients.element[3][0];
        pxPath_Points[i - 1].y = dt_3 * Y_coefficients.element[0][0] + dt_2 * Y_coefficients.element[1][0] + dt_1 * Y_coefficients.element[2][0] + 1 * Y_coefficients.element[3][0];
    }
    // vShow_HeapSize();

    MatDelete(&P_status);       // 状态矩阵
    MatDelete(&P_Inv);          // 状态矩阵的逆
    MatDelete(&X_coefficients); // x多项式系数矩阵
    MatDelete(&Y_coefficients); // y多项式系数矩阵
    MatDelete(&X_status);       // x起点终点期望状态矩阵
    MatDelete(&Y_status);       // y起点终点期望状态矩阵

    // vShow_HeapSize();
    taskEXIT_CRITICAL(); // 退出临界区
}

/******************************************************************
 * @brief 打印端点数据
 *
 * @param point 端点结构体
 *******************************************************************/
void vShow_Path_Point(_Path_point point)
{
    PRINT_INFO("pos:(%4.2f,%4.2f)  time:%4.2f  vel:(%4.2f,%4.2f)\n", point.fPos[0], point.fPos[1], point.fTime, point.fVel[0], point.fVel[1]);
}

/**
 * @brief 测试生成路径规划程序
 *
 */
void vTest(void)
{

    u32 t1 = time;
    // 起点
    _Path_point xStart_Point = {
        .fPos[0] = 100,
        .fPos[1] = 100,
        .fTime = 0,
        .fVel[0] = 0,
        .fVel[1] = 100,
    };
    // 终点
    _Path_point xEnd_Point = {
        .fPos[0] = 300,
        .fPos[1] = 300,
        .fTime = 10,
        .fVel[0] = 0,
        .fVel[1] = 100,
    };

    // vShow_point(xStart_Point);
    // vShow_point(xEnd_Point);

    vCalculatePath_3polynomial(xStart_Point, xEnd_Point, &Track_path.fPath[0]);
    printf("time= %d \n", time - t1);
    // 获取轨迹的path_num个离散点数据
    for (int i = 0; i < path_num; i += 10)
    {
        printf("(%4.2f,%4.2f)\n", Track_path.fPath[i].x, Track_path.fPath[i].y);
    }
}

// 光流跟踪
/**
 * @brief 光流跟踪任务
 *
 */
void vOF_Track(void)
{
    // 左肩两次按键
    if (Q_Alt.Mode == TRACKING)
    {
        vPath_Loop2();
    }
    else
        Track_path.Cnt = 0;
}

/**
 * @brief 定义一条跟踪路径
 *
 */
void vLoad_Path(void)
{
    Track_path.Point_num = 4;
    for (int i = 0; i < Track_path.Point_num; i++)
    {
        (i < 2) ? (Track_path.fPath[i].x = Ctrl_Alt.fStay_Pos[X] + Pos_dis) : (Track_path.fPath[i].x = 0);
        (i > 0 && i < 3) ? (Track_path.fPath[i].y = Ctrl_Alt.fStay_Pos[Y] + Pos_dis) : (Track_path.fPath[i].y = 0);
    }
}

/**
 * @brief 路径跟踪和起飞流程，通过其他函数修改轨迹跟踪的位置，在此处实现
 *
 */
void vPath_Loop(void)
{

    static int j = 0;
    switch (Track_path.Cnt)
    {
    // 记录当前时间
    case 0:
        // 写入路径
        // vLoad_Path();
        Track_path.Cnt++, Track_path.Time = uGetSysTickCnt();
        break;

    case 1:
        // 2s后进入起飞模式，定高飞行
        if (xTimeOut(Track_path.Time, Timeout))
        {
            // 原地起飞
            vSet_PosXY(Ctrl_Alt.fStay_Pos[X], Ctrl_Alt.fStay_Pos[Y]);
            Ctrl_Alt.Fly_State = TAKE_OFF;
            Track_path.Cnt++, Track_path.Time = uGetSysTickCnt();
        }
        break;

    case 2:
        // 若进入飞行模式且定高
        if (Ctrl_Alt.Fly_State == FLYING)
        {
            if (xTimeOut(Track_path.Time, Timeout) && xIs_Arrived())
                Track_path.Cnt++, Track_path.Time = uGetSysTickCnt(), j = 0;
        }
        else
            Track_path.Time = uGetSysTickCnt();
        break;

    case 3:
        // 根据路径移动
        // 前往该点位
        vSet_PosXY(Track_path.fPath[j].x, Track_path.fPath[j].y);
        // 若到达目标位置,停留Time,然后去下一个点位
        if (xIs_Arrived())
        {
            if (xTimeOut(Track_path.Time, Timeout))
                j++;

            // 若路径遍历完，进入降落模式
            if (j == Track_path.Point_num)
                j = 0, Track_path.Cnt++;
        }
        else
            Track_path.Time = uGetSysTickCnt();

        break;
    case 4:
        // 降落
        Ctrl_Alt.Fly_State = LANDING;
        if (Q_Alt.Mode == LOCK)
            Track_path.Cnt++;
        break;
    default:
        j = 0;
        Track_path.Cnt = 0;
        break;
    }
}

/**
 * @brief 路径跟踪和起飞流程，通过其他函数修改轨迹跟踪的位置，在此处实现(需要debug)
 *
 */
uint8_t testi = 0;
void vPath_Loop2(void)
{
    static int Pos_num = 4;
    static int i = 0;
    {
        switch (Track_path.Cnt)
        {
        // 记录当前时间
        case 0:
        {
            // 创建路径
            switch (i)
            {
            case 0:
                vCreate_Path(xGet_Pos(X) + Pos_dis, xGet_Pos(Y), 10);
                break;

            case 1:
                vCreate_Path(xGet_Pos(X), xGet_Pos(Y) + Pos_dis, 10);
                break;

            case 2:
                vCreate_Path(xGet_Pos(X) - Pos_dis, xGet_Pos(Y), 10);
                break;

            case 3:
                vCreate_Path(xGet_Pos(X), xGet_Pos(Y) - Pos_dis, 10);
                break;

            default:
                Track_path.Point_num = 0;
                break;
            }
        }

            Track_path.Cnt++, Track_path.Time = uGetSysTickCnt();
            break;

        case 1:
            // 3s后进入起飞模式，定高飞行
            if (xTimeOut(Track_path.Time, Timeout))
            {
                if (Ctrl_Alt.Fly_State != FLYING)
                    Ctrl_Alt.Fly_State = TAKE_OFF;    // 起飞状态
                vSet_PosXY(xGet_Pos(X), xGet_Pos(Y)); // 原地定点起飞
                Track_path.Cnt++, Track_path.Time = uGetSysTickCnt();
            }

            break;

        case 2:
        
            // 若进入飞行模式且定高,纯路径跟踪
            if (Ctrl_Alt.Fly_State == FLYING)
            {
                // 先稳定3秒
                if (xTimeOut(Track_path.Time, Timeout))
                {
                    // 路径跟踪
                    if (xPath_Track())
                    {
                        Track_path.Cnt++, Track_path.Time = uGetSysTickCnt();
                    }
                }
            }
            break;

        case 3: // 到达终点后停顿3s
            if (xTimeOut(Track_path.Time, Timeout))
            {
                i++;
                if (i < Pos_num)
                    Track_path.Cnt = 0;
                // 若所有点都经过，则降落
                else
                    Track_path.Cnt++;
                Track_path.Time = uGetSysTickCnt();
            }
            break;
        case 4:
            i = 0;
            // 降落
            Ctrl_Alt.Fly_State = LANDING;
            if (Q_Alt.Mode == LOCK)
                Track_path.Cnt++;
            break;
        default:
            testi = 0;
            Track_path.Cnt = 0;
            Track_path.Time = uGetSysTickCnt();
            break;
        }
    }
}

/**
 * @brief 遍历所有的路径点，直到终点
 *
 * @return true
 * @return false
 */
bool xPath_Track(void)
{
    if (testi < Track_path.Point_num)
    {
        vSet_PosXY(Track_path.fPath[testi].x, Track_path.fPath[testi].y);
        if (xIs_Arrived())
            testi++;

        return false;
    }
    else
    {
        testi = 0;
        return true;
    }
}
/**
 * @brief 查询无人机是否到达目标位置
 *
 * @return true 已到达
 * @return false 未到达
 */
bool xIs_Arrived(void)
{
    if (sqrt((xPosX_Pid.fErr * xPosX_Pid.fErr) + (xPosY_Pid.fErr * xPosY_Pid.fErr)) < 50.f)
        return true;
    else
        return false;
}

/**
 * @brief 检测时间是否超时
 *
 * @param uCurrentTime 检测的时间
 * @param uTime_out 超时时间
 * @return true 已超时
 * @return false 未超时
 */
bool xTimeOut(u32 uCurrentTime, u32 uTime_out)
{
    if (uGetSysTickCnt() - uCurrentTime >= uTime_out)
        return true;
    else
        return false;
}
