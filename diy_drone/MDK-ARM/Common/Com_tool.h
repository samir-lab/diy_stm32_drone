#ifndef __COM_TOOL_H__
#define __COM_TOOL_H__

#include "main.h"

#define FAST_MATH_TABLE_SIZE  512


/**
 * @brief 限制某个数值在一定的范围内
 * @param value 要限制的数值
 * @param min 最小值
 * @param max 最大值
 * @return 限制后的数值
 */
int16_t Com_Tool_Limit(int16_t value, int16_t min, int16_t max);

/**
 * @brief 限制位置值在一定范围内
 * @param value 要限制的数值
 * @param limit 限制范围
 * @return 限制后的数值
 */
float Com_Tool_FLOAT_Limit(float value, float limit);


/**
 * @brief Instance structure for the floating-point matrix structure.
 */
typedef struct
{
    uint16_t numRows;     /**< number of rows of the matrix.     */
    uint16_t numCols;     /**< number of columns of the matrix.  */
    float *pData;     /**< points to the data of the matrix. */
} matrix_instance_f32;

/**
 * @brief 计算均值
 * @param pSrc 输入数组
 * @param blockSize 数组长度
 * @param pResult 输出均值
 */
void Com_Tool_mean_f32(float * pSrc, uint32_t blockSize, float * pResult);

/**
 * @brief 矩阵转置
 * @param pSrc 输入矩阵
 * @param pDst 输出矩阵
 */
void Com_Tool_mat_trans_f32(matrix_instance_f32 * pSrc, matrix_instance_f32 * pDst);

/**
 * @brief 矩阵乘法
 * @param pSrcA 矩阵A
 * @param pSrcB 矩阵B
 * @param pDst 矩阵C
 */
void Com_Tool_mat_mult_f32(matrix_instance_f32 * pSrcA, matrix_instance_f32 * pSrcB, matrix_instance_f32 * pDst);

/**
 * @brief 计算cos值
 * @param x 输入值
 * @return cos值
 */
float Com_Tool_cos_f32(float x);
/**
 *  @brief 计算sin值
 *  @param x 输入值
 *  @return sin值
 */
float Com_Tool_sin_f32(float x);
#endif // __COM_TOOL_H__
