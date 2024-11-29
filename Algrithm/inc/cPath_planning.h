#ifndef __CPATH_PLANNING_H__
#define __CPATH_PLANNING_H__

#include "wSystem.h"

typedef struct
{
    float fPos[2]; // 位置 cm
    float fVel[2]; // 速度 cm/s
    float fTime; // 到达时间
    /* data */
} _Path_point;

typedef struct
{
    float x; // 位置x cm
    float y; // 位置y cm

} _Point;

typedef struct
{

    _Point fPath[100];
    int Point_num;
    int Cnt;
    u32 Time;
    /* data */
} Path_Planner;

#define path_num 100

// 轨迹跟踪结构体
extern Path_Planner Track_path;

/**
 * @brief 三次曲线插值法实现路径规划,获取路径上的一系列点
 * 输入目标位置，直接获取路径(修改)
 * 根据起始点和终点的pos(X,Y) Vel(X,Y)，起始时间和终止时间，生成一条轨迹
 *
 * @param fPosX 终点位置x
 * @param fPosY 终点位置y
 * @param fTime 时间
 * @param fYaw 偏航角
 * @param fVel 线速度
 */
void vCreate_Path(float fPosX, float fPosY, float fTime);
/*********************************************************************
 * 三次多项式，曲线插值法获取路径点
 ********************************************************************/
void vCalculatePath_3polynomial(_Path_point xStart_point, _Path_point xEnd_point, _Point *pxPath_Points);

/******************************************************************
 * @brief 打印端点数据
 *
 * @param point 端点结构体
 *******************************************************************/
void vShow_Path_Point(_Path_point point);

/**
 * @brief 测试路径规划程序
 *
 */
void vTest(void);

void vOF_Track(void);

void vPath_Loop(void);

bool xIs_Arrived(void);

bool xTimeOut(u32 uCurrentTime, u32 uTime_out);

#endif /* __CPATH_PLANNING_H__ */
