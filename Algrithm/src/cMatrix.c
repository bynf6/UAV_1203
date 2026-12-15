#include "cMatrix.h"
#include "wSystem.h"

/************************************************************************/
/*                          Private Function                            */
/************************************************************************/
/*********************************
 * 交换两个值
 *********************************/
void swap(int *a, int *b)
{
    int m;
    m = *a;
    *a = *b;
    *b = m;
}

void perm(int list[], int k, int m, int *p, Mat *mat, float *det)
{
    int i;

    if (k > m)
    {
        float res = mat->element[0][list[0]];

        for (i = 1; i < mat->row; i++)
        {
            res *= mat->element[i][list[i]];
        }

        if (*p % 2)
        {
            // odd is negative
            *det -= res;
        }
        else
        {
            // even is positive
            *det += res;
        }
    }
    else
    {
        // if the element is 0, we don't need to calculate the value for this permutation
        if (!equal(mat->element[k][list[k]], 0.0f))
            perm(list, k + 1, m, p, mat, det);
        for (i = k + 1; i <= m; i++)
        {
            if (equal(mat->element[k][list[i]], 0.0f))
                continue;
            swap(&list[k], &list[i]);
            *p += 1;
            perm(list, k + 1, m, p, mat, det);
            swap(&list[k], &list[i]);
            *p -= 1;
        }
    }
}

/************************************************************************/
/*                           Public Function                            */
/************************************************************************/

/**
 * @brief 创建矩阵，返回矩阵句柄
 *
 * @param mat 矩阵句柄
 * @param row 矩阵行数
 * @param col 矩阵列数
 * @return Mat* 返回矩阵句柄
 */
Mat *MatCreate(Mat *mat, int row, int col)
{
    int i;
    // if (mat->element != NULL)
    // {
    //     printf("Mat exist\r\n");
    //     return NULL;
    // }
    mat->element = (float **)pvPortMalloc(row * sizeof(float *));
    if (mat->element == NULL)
    {
        printf("mat create fail empty!\n");
        return NULL;
    }
    for (i = 0; i < row; i++)
    {
        mat->element[i] = (float *)pvPortMalloc(col * sizeof(float));
        if (mat->element[i] == NULL)
        {
            int j;
            printf("mat create fail!\n");
            vShow_HeapSize();
            for (j = 0; j < i; j++)
                vPortFree(mat->element[j]);
            vPortFree(mat->element);
            mat->element = NULL;
            return NULL;
        }
    }

    mat->row = row;
    mat->col = col;

    return mat;
}

/**
 * @brief 删除矩阵
 *
 * @param mat 传入矩阵句柄
 */
void MatDelete(Mat *mat)
{
    int i;

    if (mat == NULL || mat->element == NULL)
        return;

    for (i = 0; i < mat->row; i++)
        vPortFree(mat->element[i]);
    vPortFree(mat->element);
    mat->element = NULL;
    mat->row = 0;
    mat->col = 0;
}

/**
 * @brief 设置矩阵的值，要求矩阵行列乘积等于数组长度
 *
 * @param mat 矩阵句柄
 * @param val 数值指针
 * @return Mat* 返回矩阵句柄
 */
Mat *MatSetVal(Mat *mat, float *val)
{
    int row, col;

    for (row = 0; row < mat->row; row++)
    {
        for (col = 0; col < mat->col; col++)
        {
            mat->element[row][col] = val[col + row * mat->col];
        }
    }

    return mat;
}

/**
 * @brief 矩阵点乘
 *
 * @param mat 矩阵句柄
 * @param val 点乘数值
 * @return Mat* 返回矩阵句柄
 */
Mat *Mat_DotMul(Mat *mat, float val)
{
    int row, col;

    for (row = 0; row < mat->row; row++)
    {
        for (col = 0; col < mat->col; col++)
        {
            mat->element[row][col] *= val;
        }
    }

    return mat;
}

/**
 * @brief 矩阵元素自身点乘val阶，返回矩阵句柄
 *
 * @param mat 矩阵句柄
 * @param val 阶数
 * @return Mat* 返回矩阵句柄
 */
Mat *Mat_DotSelf(Mat *mat, int val)
{
    int row, col;

    for (row = 0; row < mat->row; row++)
    {
        for (col = 0; col < mat->col; col++)
        {
            for (int i = 0; i < val - 1; i++)
                mat->element[row][col] = mat->element[row][col] * mat->element[row][col];
        }
    }

    return mat;
}

/************************************************************************
 * 矩阵点乘，返回矩阵句柄
 ***********************************************************************/
Mat *Mat_DotSub(Mat *mat, float val)
{
    int row, col;

    for (row = 0; row < mat->row; row++)
    {
        for (col = 0; col < mat->col; col++)
        {
            mat->element[row][col] -= val;
        }
    }

    return mat;
}

/**
 * @brief 打印矩阵
 *
 * @param mat 矩阵句柄
 */
void MatDump(const Mat *mat)
{

#ifdef MAT_LEGAL_CHECKING
    if (mat == NULL)
    {
        return;
    }
#endif

    printf("(%dx%d)\n", mat->row, mat->col);
    for (int row = 0; row < mat->row; row++)
    {
        for (int col = 0; col < mat->col; col++)
        {
            printf("%.4f\t", mat->element[row][col]);
        }
        printf("\n");
    }
}

/**
 * @brief 将矩阵置0
 *
 * @param mat 矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatZeros(Mat *mat)
{
    int row, col;

    for (row = 0; row < mat->row; row++)
    {
        for (col = 0; col < mat->col; col++)
        {
            mat->element[row][col] = 0.0f;
        }
    }

    return mat;
}

/**
 * @brief 将矩阵置为单位阵
 *
 * @param mat 矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatEye(Mat *mat)
{
    int i;

    MatZeros(mat);
    for (i = 0; i < min(mat->row, mat->col); i++)
    {
        mat->element[i][i] = 1.0f;
    }

    return mat;
}

/**
 * @brief  矩置相加 dst = src1 + src2
 *
 * @param src1 左矩阵句柄
 * @param src2 右矩阵句柄
 * @param dst 结果矩阵句柄
 * @return Mat* 返回结果矩阵句柄
 */
Mat *MatAdd(Mat *src1, Mat *src2, Mat *dst)
{
    int row, col;

#ifdef MAT_LEGAL_CHECKING
    if (!(src1->row == src2->row && src2->row == dst->row && src1->col == src2->col && src2->col == dst->col))
    {
        printf("err check, unmatch matrix for MatAdd\n");
        MatDump(src1);
        MatDump(src2);
        MatDump(dst);
        return NULL;
    }
#endif

    for (row = 0; row < src1->row; row++)
    {
        for (col = 0; col < src1->col; col++)
        {
            dst->element[row][col] = src1->element[row][col] + src2->element[row][col];
        }
    }

    return dst;
}

/**
 * @brief  矩置相减 dst = src1 - src2
 *
 * @param src1 左矩阵句柄
 * @param src2 右矩阵句柄
 * @param dst 结果矩阵句柄
 * @return Mat* 返回结果矩阵句柄
 */
Mat *MatSub(Mat *src1, Mat *src2, Mat *dst)
{
    int row, col;

#ifdef MAT_LEGAL_CHECKING
    if (!(src1->row == src2->row && src2->row == dst->row && src1->col == src2->col && src2->col == dst->col))
    {
        printf("err check, unmatch matrix for MatSub\n");

        MatDump(src1);
        MatDump(src2);
        MatDump(dst);
        return NULL;
    }
#endif

    for (row = 0; row < src1->row; row++)
    {
        for (col = 0; col < src1->col; col++)
        {
            dst->element[row][col] = src1->element[row][col] - src2->element[row][col];
        }
    }

    return dst;
}

/**
 * @brief 矩阵相乘 dst = src1 * src2
 *
 * @param src1 左矩阵句柄
 * @param src2 右矩阵句柄
 * @param dst 结果矩阵句柄
 * @return Mat* 返回结果矩阵句柄
 */
Mat *MatMul(Mat *src1, Mat *src2, Mat *dst)
{
    int row, col;
    int i;
    float temp;
#ifdef MAT_LEGAL_CHECKING
    if (src1->col != src2->row || src1->row != dst->row || src2->col != dst->col)
    {
        printf("err check, unmatch matrix for MatMul\n");
        MatDump(src1);
        MatDump(src2);
        MatDump(dst);
        return NULL;
    }
#endif

    for (row = 0; row < dst->row; row++)
    {
        for (col = 0; col < dst->col; col++)
        {
            temp = 0.0f;
            for (i = 0; i < src1->col; i++)
            {
                temp += src1->element[row][i] * src2->element[i][col];
            }
            dst->element[row][col] = temp;
        }
    }

    return dst;
}

/**
 * @brief 矩阵转置dst = src'
 *
 * @param src 原矩阵句柄
 * @param dst 转置矩阵句柄
 * @return Mat* 返回句柄
 */
Mat *MatTrans(Mat *src, Mat *dst)
{
    int row, col;

#ifdef MAT_LEGAL_CHECKING
    if (src->row != dst->col || src->col != dst->row)
    {
        printf("err check, unmatch matrix for MatTranspose\n");
        MatDump(src);
        MatDump(dst);
        return NULL;
    }
#endif

    for (row = 0; row < dst->row; row++)
    {
        for (col = 0; col < dst->col; col++)
        {
            dst->element[row][col] = src->element[col][row];
        }
    }

    return dst;
}

/**
 * @brief 求行列式
 *
 * @param mat 矩阵句柄
 * @return float 返回行列式的值
 */
float MatDet(Mat *mat)
{
    float det = 0.0f;
    int plarity = 0;
    int *list;
    int i;

#ifdef MAT_LEGAL_CHECKING
    if (mat->row != mat->col)
    {
        printf("err check, not a square matrix for MatDetermine\n");
        MatDump(mat);
        return 0.0f;
    }
#endif

    list = (int *)pvPortMalloc(sizeof(int) * mat->col);
    if (list == NULL)
    {
        printf("malloc list fail\n");
        return 0;
    }
    for (i = 0; i < mat->col; i++)
        list[i] = i;

    perm(list, 0, mat->row - 1, &plarity, mat, &det);
    vPortFree(list);

    return det;
}

/**
 * @brief 求伴随阵dst = adj(src)
 *
 * @param src 原矩阵句柄
 * @param dst 伴随阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatAdj(Mat *src, Mat *dst)
{
    Mat smat;
    int row, col;
    int i, j, r, c;
    float det;

#ifdef MAT_LEGAL_CHECKING
    if (src->row != src->col || src->row != dst->row || src->col != dst->col)
    {
        printf("err check, not a square matrix for MatAdj\n");
        MatDump(src);
        MatDump(dst);
        return NULL;
    }
#endif

    if (MatCreate(&smat, src->row - 1, src->col - 1) == NULL)
        return NULL;

    for (row = 0; row < src->row; row++)
    {
        for (col = 0; col < src->col; col++)
        {
            r = 0;
            for (i = 0; i < src->row; i++)
            {
                if (i == row)
                    continue;
                c = 0;
                for (j = 0; j < src->col; j++)
                {
                    if (j == col)
                        continue;
                    smat.element[r][c] = src->element[i][j];
                    c++;
                }
                r++;
            }
            det = MatDet(&smat);
            if ((row + col) % 2)
                det = -det;
            dst->element[col][row] = det;
        }
    }

    MatDelete(&smat);

    return dst;
}

/**
 * @brief  求逆矩阵dst = src^(-1)
 *
 * @param src 原矩阵句柄
 * @param dst 逆矩阵句柄
 * @return Mat* 返回矩阵句柄
 */
Mat *MatInv(Mat *src, Mat *dst)
{
    Mat adj_mat;
    float det;
    int row, col;

#ifdef MAT_LEGAL_CHECKING
    if (src->row != src->col || src->row != dst->row || src->col != dst->col)
    {
        printf("err check, not a square matrix for MatInv\n");
        MatDump(src);
        MatDump(dst);
        return NULL;
    }
#endif
    det = MatDet(src);

    if (equal(det, 0.0f))
    {
        printf("err, determinate is 0 for MatInv\n");
        return NULL;
    }

    if (MatCreate(&adj_mat, src->row, src->col) == NULL)
        return NULL;
    if (MatAdj(src, &adj_mat) == NULL)
    {
        MatDelete(&adj_mat);
        return NULL;
    }

    for (row = 0; row < src->row; row++)
    {
        for (col = 0; col < src->col; col++)
            dst->element[row][col] = adj_mat.element[row][col] / det;
    }

    MatDelete(&adj_mat);

    return dst;
}

/**
 * @brief 矩阵拷贝dst = src
 *
 * @param src 原矩阵句柄
 * @param dst 拷贝矩阵句柄
 */
void MatCopy(Mat *src, Mat *dst)
{
    int row, col;

#ifdef MAT_LEGAL_CHECKING
    if (src->row != dst->row || src->col != dst->col)
    {
        printf("err check, unmathed matrix for MatCopy \n");
        MatDump(src);
        MatDump(dst);
        return;
    }
#endif
    for (row = 0; row < src->row; row++)
    {
        for (col = 0; col < src->col; col++)
            dst->element[row][col] = src->element[row][col];
    }
}
