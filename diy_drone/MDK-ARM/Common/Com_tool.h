#ifndef __COM_TOOL_H__
#define __COM_TOOL_H__

#include "main.h"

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
 * @brief 计算均值
 * @param pSrc 输入数组
 * @param blockSize 数组长度
 * @param pResult 输出均值
 */
void Com_Tool_mean_f32(float * pSrc, uint32_t blockSize, float * pResult);
#endif // __COM_TOOL_H__
