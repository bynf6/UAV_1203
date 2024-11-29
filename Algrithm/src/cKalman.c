#include "cKalman.h"

/*-------------------------------------------------------------------------------*/

// 删除滤波过程的估计矩阵
static void svDelete_EKF_Predict_Mat(void);
// 创建滤波过程的估计矩阵
static void svCreate_EKF_Predict_Mat(int A_size, int Data_size);

/**
 * @brief 扩展卡尔曼滤波矩阵初始化
 *
 * @param Data_Dims 基站数目:4
 * @param Dimension 解算坐标维度:3
 * @param fUWB_dt UWB采样频率
 */
void vEKF_Init(int Data_Dims, int Dimension, float fUWB_dt)
{
    taskENTER_CRITICAL(); // Enter the critical area //进入临界区

    float dt2 = fUWB_dt * fUWB_dt, dt = fUWB_dt;
    UWB_EKF.Data_Dims = Data_Dims;      // 基站维度
    UWB_EKF.Pos_Dims = Dimension;       // 坐标维度
    UWB_EKF.State_Dims = Dimension * 2; // 状态转移矩阵维度

    // 可调
    float Q_K = 1e1;   // 过程协方差矩阵Q系数
    float R_K = 0.2e0; // 观测协方差矩阵R系数
    float P_K = 1e-2;  // 协方差矩阵系数

    // 状态转移矩阵A的数值
    float A_Val[] = {
        1, 0, 0, dt, 0, 0,
        0, 1, 0, 0, dt, 0,
        0, 0, 1, 0, 0, dt,
        0, 0, 0, 1, 0, 0,
        0, 0, 0, 0, 1, 0,
        0, 0, 0, 0, 0, 1};

    // 系统输入矩阵数值
    float B_Val[] = {
        0.5 * dt2, 0, 0,
        0, 0.5 * dt2, 0,
        0, 0, 0.5 * dt2,
        dt, 0, 0,
        0, dt, 0,
        0, 0, dt};

    // 基站坐标,第一行为X轴,第二行为Y轴,第三行为Z轴
    float Anchor_Data[3][4] = {
        {0, 3.4, 3.4, 0},
        {0, 0, 3.4, 3.4},
        {1.66, 1.66, 1.66, 1.66},
    };
    // 初始化基站坐标
    float Anchor_Val[UWB_EKF.Pos_Dims * UWB_EKF.Data_Dims];
    for (int i = 0; i < UWB_EKF.Pos_Dims; i++)
        for (int j = 0; j < UWB_EKF.Data_Dims; j++)
            Anchor_Val[j + i * UWB_EKF.Data_Dims] = Anchor_Data[i][j];

    // 创建矩阵
    vEKF_Mat_Create(UWB_EKF.State_Dims, UWB_EKF.Data_Dims, UWB_EKF.Pos_Dims);

    // 矩阵赋值
    MatSetVal(&UWB_EKF.Anchors, Anchor_Val); // 基站坐标矩阵Anchors
    MatSetVal(&UWB_EKF.A, A_Val);            // 状态转移矩阵A
    MatZeros(&UWB_EKF.Xplus);                // Xplus初始化,状态为[X,Y,Z,Vx,Vy,Vz]'
    Mat_DotMul(MatEye(&UWB_EKF.Pplus), P_K); // 协方差矩阵Pplus
    Mat_DotMul(MatEye(&UWB_EKF.R), R_K);     // 测量噪声矩阵R初始化

    // 创建输入矩阵B
    MatCreate(&UWB_EKF.B, UWB_EKF.State_Dims, UWB_EKF.State_Dims / 2);
    MatSetVal(&UWB_EKF.B, B_Val);

    // 计算过程协方差矩阵
    Mat B, B_T;
    MatCreate(&UWB_EKF.B, UWB_EKF.State_Dims, UWB_EKF.State_Dims / 2);
    MatCreate(&B_T, UWB_EKF.State_Dims / 2, UWB_EKF.State_Dims);

    MatSetVal(&UWB_EKF.B, B_Val);
    MatTrans(&UWB_EKF.B, &B_T);

    // 过程噪声矩阵Q初始化
    Mat_DotMul(MatMul(&UWB_EKF.B, &B_T, &UWB_EKF.Q), Q_K);

    MatDelete(&B);
    MatDelete(&B_T);

    // 创建过程矩阵
    svCreate_EKF_Predict_Mat(UWB_EKF.State_Dims, UWB_EKF.Data_Dims); // 58

    taskEXIT_CRITICAL(); // 退出临界区
}

/***********************************************************************************
 * vEKF
 * 输入基站矩阵，测量值，Pplus,Xplus
 * 获取三维滤波坐标
 **********************************************************************************/
void vEKF(Mat *Anchors, Mat *Input_Data, Mat *Pplus, Mat *Xplus)
{

    vKalman_Predict(Xplus, Pplus, &UWB_EKF.Xminus, &UWB_EKF.Pminus, &UWB_EKF.A, &UWB_EKF.Q);                             // 预测步125
    vKalman_Jacobian(&UWB_EKF.Xminus, Anchors, &UWB_EKF.H, &UWB_EKF.Est_Y);                                              // 雅各比矩阵9
    xKalman_Kk(&UWB_EKF.Kk, &UWB_EKF.Pminus, &UWB_EKF.H, &UWB_EKF.R);                                                    // 卡尔曼增益617
    vKalman_Update(Xplus, Pplus, &UWB_EKF.Xminus, &UWB_EKF.Pminus, Input_Data, &UWB_EKF.Kk, &UWB_EKF.H, &UWB_EKF.Est_Y); // 308

    if (Xplus->element[2][0] > 2)
    {
        Xplus->element[2][0] = 1.5;
    }

    // printf("Xplus	");
    // MatDump(Xplus);
    // printf("%d %d %d %d \n", t1, t2, t3, t4);

    // printf(" %d\r\n", xPortGetFreeHeapSize());
}

/*********************************************************************
 * EKF_Mat_Create
 * 输入状态矩阵维度,测量矩阵维度和坐标维度
 * 初始化EKF矩阵
 ********************************************************************/
void vEKF_Mat_Create(int A_size, int Data_size, int Dimension)
{
    // 创建状态矩阵Xplus,协方差矩阵Pplus,测量矩阵Y,基站坐标矩阵BS
    MatCreate(&UWB_EKF.Xplus, A_size, 1);      // 状态矩阵
    MatCreate(&UWB_EKF.Pplus, A_size, A_size); // 协方差矩阵

    MatCreate(&UWB_EKF.Anchors, Dimension, Data_size); // 基站矩阵

    MatCreate(&UWB_EKF.Input_Data, Data_size, 1); // 测量矩阵

    MatCreate(&UWB_EKF.A, A_size, A_size);       // 状态转移矩阵A
    MatCreate(&UWB_EKF.Q, A_size, A_size);       // 过程协方差矩阵Q
    MatCreate(&UWB_EKF.R, Data_size, Data_size); // 观测协方差矩阵R
}

/***********************************************************************************
 * vKalman_Update
 * 卡尔曼更新步
 * 输入Xplus,Pplus,Xminus,Pminus
 * 测量数据Y,卡尔曼增益Kk,观测矩阵H,估计数据Est_Y
 * 更新Xplus, Pplus
 **********************************************************************************/
void vKalman_Update(Mat *Xplus, Mat *Pplus, Mat *Xminus, Mat *Pminus, Mat *Y, Mat *Kk, Mat *H, Mat *Est_Y)
{
    Mat X_2, dY;        // K*(Y-Est_Y),Y-Est_Y
    Mat Eye, P_KH, P_1; // I,KH,(I - P_KH)

    MatCreate(&dY, UWB_EKF.Data_Dims, 1);
    MatCreate(&X_2, UWB_EKF.State_Dims, 1);

    MatCreate(&Eye, UWB_EKF.State_Dims, UWB_EKF.State_Dims);
    MatCreate(&P_KH, UWB_EKF.State_Dims, UWB_EKF.State_Dims);
    MatCreate(&P_1, UWB_EKF.State_Dims, UWB_EKF.State_Dims);

    // 更新步
    // 更新 Xplus = Xminus + K * ( Y - Est_Y )
    //  dY = ( Y - Est_Y );

    // printf("Y - Est_Y	");
    MatSub(Y, Est_Y, &dY);

    // X_2 = K * (Y - Est_Y);
    MatMul(Kk, &dY, &X_2);

    // Xplus = Xminus + X_2 = Xminus + K * (Y - Est_Y);
    // printf("Xplus	");
    MatAdd(Xminus, &X_2, Xplus);

    // 更新 Pplus = (I - K * H) * Pminus
    MatEye(&Eye);
    // P_KH = K * H
    MatMul(Kk, H, &P_KH);
    // P_1 = (I - P_KH) = (I - K * H)
    MatSub(&Eye, &P_KH, &P_1);

    // Pplus = P_1 * Pminus = (I - K * H) * Pminus
    // printf("Pplus	");
    MatMul(&P_1, Pminus, Pplus);

    MatDelete(&dY);
    MatDelete(&X_2);
    MatDelete(&Eye);
    MatDelete(&P_KH);
    MatDelete(&P_1);
}

/***********************************************************************************
 * vKalman_Predict
 * 输入Xminus,BS,H,Est_Y
 * 计算雅各比矩阵H和估计的测量值Est_Y
 **********************************************************************************/
void vKalman_Jacobian(Mat *Xminus, Mat *BS, Mat *H, Mat *Est_Y)
{
    float fTemp;
    int i, j;
    // 计算雅各比矩阵H和估计矩阵Est_Y
    // 估计值Est_Y清零
    MatZeros(Est_Y);
    MatZeros(H);
    for (i = 0; i < BS->col; i++)
    {
        for (j = 0; j < BS->row; j++)
        {
            fTemp = BS->element[j][i] - Xminus->element[j][0];
            H->element[i][j] = -2 * fTemp;
            if (j == 2) // 标签Z轴永远小于基站高度
            {
                H->element[i][j] = -fabs(H->element[i][j]);
            }
            Est_Y->element[i][0] += fTemp * fTemp;
            // printf("Temp = %4.2f  ",fTemp);
        }
    }
}

/***********************************************************************************
 * vKalman_Predict
 * 输入Xplus,Pplus,Xminus,Pminus,A,Q
 * 卡尔曼预测步，估计状态
 **********************************************************************************/
void vKalman_Predict(Mat *Xplus, Mat *Pplus, Mat *Xminus, Mat *Pminus, Mat *A, Mat *Q)
{
    Mat Pminus_Mid1, Pminus_Mid2, A_T;

    MatCreate(&Pminus_Mid1, UWB_EKF.State_Dims, UWB_EKF.State_Dims);
    MatCreate(&A_T, UWB_EKF.State_Dims, UWB_EKF.State_Dims);
    MatCreate(&Pminus_Mid2, UWB_EKF.State_Dims, UWB_EKF.State_Dims);

    // 初始化A转置
    MatTrans(A, &A_T);

    // 预测步
    // Xminus = A * Xplus(k-1)
    MatMul(A, Xplus, Xminus);

    /************************************************************/
    // 估计值添加IMU输入
    Mat Input_IMU, Input_Mid1, Xminus_Mid1;

    // IMU数据矩阵Input_IMU、输入中间矩阵Input_Mid1
    MatCreate(&Input_IMU, UWB_EKF.Pos_Dims, 1);
    MatCreate(&Input_Mid1, UWB_EKF.State_Dims, 1);
    // Input_Mid1中间矩阵
    MatCreate(&Xminus_Mid1, UWB_EKF.State_Dims, 1);

    MatCopy(Xminus, &Xminus_Mid1);

    MatSetVal(&Input_IMU, &EstData.Dead_Acc[0]);
    MatMul(&UWB_EKF.B, &Input_IMU, &Input_Mid1);
    MatAdd(&Xminus_Mid1, &Input_Mid1, Xminus);

    MatDelete(&Input_IMU);
    MatDelete(&Input_Mid1);
    MatDelete(&Xminus_Mid1);
    /************************************************************/

    // 预测步
    // Pminus = A * Pplus(k-1) * A' + Q

    //  Pminus_Mid1 = A * Pplus(k-1);
    MatMul(A, Pplus, &Pminus_Mid1);

    // Pminus_Mid2 = mid1 * A';
    MatMul(&Pminus_Mid1, &A_T, &Pminus_Mid2);

    // Pminus = Pminus_Mid2 + Q = A * Pplus(k-1) * A' + Q;
    MatAdd(&Pminus_Mid2, Q, Pminus);

    MatDelete(&Pminus_Mid1);
    MatDelete(&Pminus_Mid2);
    MatDelete(&A_T);
}

/***********************************************************************************
 * xKalman_K
 * 输入卡尔曼增益Kk,Pminus,雅各比矩阵H,观测协方差矩阵R
 * 计算卡尔曼增益Kk
 * 返回卡尔曼增益句柄
 **********************************************************************************/
Mat *xKalman_Kk(Mat *Kk, Mat *Pminus, Mat *H, Mat *R)
{
    // 中间矩阵
    Mat H_T, K_PH_T, K_Inv, K_HPH_T, K_HPH_T_R;

    MatCreate(&H_T, UWB_EKF.State_Dims, UWB_EKF.Data_Dims);
    MatCreate(&K_PH_T, UWB_EKF.State_Dims, UWB_EKF.Data_Dims);
    MatCreate(&K_HPH_T, UWB_EKF.Data_Dims, UWB_EKF.Data_Dims);
    MatCreate(&K_HPH_T_R, UWB_EKF.Data_Dims, UWB_EKF.Data_Dims);
    MatCreate(&K_Inv, UWB_EKF.Data_Dims, UWB_EKF.Data_Dims);

    // 初始化H转置
    MatTrans(H, &H_T);

    // 计算卡尔曼增益K = (Pminus*H') * inv(H * Pminus * H' + R );

    // K_PH_T = Pminus*H'
    MatMul(Pminus, &H_T, &K_PH_T);

    // K_HPH_T = H*K_PH_T = H * Pminus * H'
    MatMul(H, &K_PH_T, &K_HPH_T);

    // K_HPH_T_R = K_HPH_T + R = H * Pminus * H' + R
    MatAdd(&K_HPH_T, R, &K_HPH_T_R);

    // 求逆
    MatInv(&K_HPH_T_R, &K_Inv);

    // 赋值K = (Pminus*H') * inv(H * Pminus * H' + R );
    MatMul(&K_PH_T, &K_Inv, Kk);

    MatDelete(&H_T);
    MatDelete(&K_PH_T);
    MatDelete(&K_HPH_T);
    MatDelete(&K_HPH_T_R);
    MatDelete(&K_Inv);

    return Kk;
}

/**
 * @brief 创建滤波过程的估计矩阵
 *
 * @param A_size 状态维度
 * @param Data_size 输入数据维度
 */
static void svCreate_EKF_Predict_Mat(int A_size, int Data_size)
{

    MatCreate(&UWB_EKF.Xminus, A_size, 1);      // 更新步X-
    MatCreate(&UWB_EKF.Pminus, A_size, A_size); // 更新步P-

    // 雅各比矩阵H，估计的测量值Est_Y
    MatCreate(&UWB_EKF.H, Data_size, A_size);
    MatCreate(&UWB_EKF.Est_Y, Data_size, 1);
    // 卡尔曼增益
    MatCreate(&UWB_EKF.Kk, A_size, Data_size);
}

/**
 * @brief 删除滤波过程的估计矩阵
 *
 */
static void svDelete_EKF_Predict_Mat(void)
{
    // 删除矩阵
    MatDelete(&UWB_EKF.Xminus);
    MatDelete(&UWB_EKF.Pminus);

    MatDelete(&UWB_EKF.H);
    MatDelete(&UWB_EKF.Est_Y);

    MatDelete(&UWB_EKF.Kk);
}
