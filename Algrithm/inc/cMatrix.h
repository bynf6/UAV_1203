#ifndef __CMATRIX_H__
#define __CMATRIX_H__
#include <stdio.h>
#include <stdlib.h>
typedef struct  {
	int row, col;
	float **element;
}Mat;

#define MAT_LEGAL_CHECKING

#define min(a, b) ((a) > (b) ? (b) : (a))
#define equal(a, b) ((a - b) < 1e-7 && (a - b) > -(1e-7))

/**
 * @brief 删除矩阵
 * 
 * @param mat 传入矩阵句柄
 */
void MatDelete(Mat* mat);

/**
 * @brief 创建矩阵，返回矩阵句柄
 *
 * @param mat 矩阵句柄
 * @param row 矩阵行数
 * @param col 矩阵列数
 * @return Mat* 返回矩阵句柄
 */
Mat *MatCreate(Mat *mat, int row, int col);

/**
 * @brief 矩阵赋值，要求矩阵行列乘积等于数组长度
 * 
 * @param mat 矩阵句柄
 * @param val 数值指针
 * @return Mat* 返回矩阵句柄
 */
Mat *MatSetVal(Mat *mat, float *val);

/**
 * @brief 打印矩阵
 *
 * @param mat 矩阵句柄
 */
void MatDump(const Mat *mat);

/**
 * @brief 将矩阵置0
 *
 * @param mat 矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatZeros(Mat *mat);

/**
 * @brief 将矩阵置为单位阵
 *
 * @param mat 矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatEye(Mat *mat);

/**
 * @brief  矩置相加 dst = src1 + src2
 *
 * @param src1 左矩阵句柄
 * @param src2 右矩阵句柄
 * @param dst 结果矩阵句柄
 * @return Mat* 返回结果矩阵句柄
 */
Mat *MatAdd(Mat *src1, Mat *src2, Mat *dst);

/**
 * @brief  矩置相减 dst = src1 - src2
 *
 * @param src1 左矩阵句柄
 * @param src2 右矩阵句柄
 * @param dst 结果矩阵句柄
 * @return Mat* 返回结果矩阵句柄
 */
Mat *MatSub(Mat *src1, Mat *src2, Mat *dst);

/**
 * @brief 矩阵相乘 dst = src1 * src2
 *
 * @param src1 左矩阵句柄
 * @param src2 右矩阵句柄
 * @param dst 结果矩阵句柄
 * @return Mat* 返回结果矩阵句柄
 */
Mat *MatMul(Mat *src1, Mat *src2, Mat *dst);

/**
 * @brief 矩阵点乘
 *
 * @param mat 矩阵句柄
 * @param val 点乘数值
 * @return Mat* 返回矩阵句柄
 */
Mat *Mat_DotMul(Mat *mat, float val);

/**
 * @brief 矩阵元素自身点乘val阶，返回矩阵句柄
 *
 * @param mat 矩阵句柄
 * @param val 阶数
 * @return Mat* 返回矩阵句柄
 */
Mat *Mat_DotSelf(Mat *mat, int val);

/**
 * @brief 矩阵转置 dst = src'
 *
 * @param src 原矩阵句柄
 * @param dst 转置矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatTrans(Mat *src, Mat *dst);

/**
 * @brief 求行列式
 *
 * @param mat 矩阵句柄
 * @return float 返回行列式的值
 */
float MatDet(Mat *mat);

/**
 * @brief 求伴随阵dst = adj(src)
 *
 * @param src 原矩阵句柄
 * @param dst 伴随阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatAdj(Mat *src, Mat *dst);

/**
 * @brief  求逆矩阵dst = src^(-1)
 *
 * @param src 原矩阵句柄
 * @param dst 逆矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatInv(Mat *src, Mat *dst);

/**
 * @brief 矩阵拷贝dst = src
 *
 * @param src 原矩阵句柄
 * @param dst 拷贝矩阵句柄
 */
void MatCopy(Mat *src, Mat *dst);

#endif /*__CMATRIX_H__*/
