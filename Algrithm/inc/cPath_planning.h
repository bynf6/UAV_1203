#ifndef __CPATH_PLANNING_H__
#define __CPATH_PLANNING_H__

#include "wSystem.h"

typedef struct
{
    float fPos[2]; // 位置 cm
    float fVel[2]; // 速度 cm/s
    float fTime;   // 到达时间
    /* data */
} _Path_point;

typedef struct
{
    float x; // 位置x cm
    float y; // 位置y cm

} _Point;

typedef struct
{
    _Point fPath[100]; // 轨迹规划路径点
    uint8_t Point_num; // 路径点数量
    uint8_t Cnt;       // 纯路径跟踪计数
    u32 Time;          // 纯路径跟踪时间规划
} Path_Planner;

#define path_num 100
#define Pos_dis 100
#define Timeout 3000

// 轨迹跟踪结构体
extern Path_Planner Track_path;

void vCreate_Path(float fPosX, float fPosY, float fTime);
void vCalculatePath_3polynomial(_Path_point xStart_point, _Path_point xEnd_point, _Point *pxPath_Points);

void vShow_Path_Point(_Path_point point);

void vTest(void);
void vOF_Track(void);

void vPath_Loop(void);
void vPath_Loop2(void);

bool xPath_Track(void);
bool xIs_Arrived(void);

bool xTimeOut(u32 uCurrentTime, u32 uTime_out);

#endif /* __CPATH_PLANNING_H__ */
