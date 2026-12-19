#include "Com_tool.h"


/**
 * @brief 限制某个数值在一定的范围内
 * @param value 要限制的数值
 * @param min 最小值
 * @param max 最大值
 * @return 限制后的数值
 */
int16_t Com_Tool_Limit(int16_t value, int16_t min, int16_t max){
    if(value < min){
        return min;
    }else if(value > max){
        return max;
    }else{
        return value;
    }
}

float Com_Tool_FLOAT_Limit(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void Com_Tool_mean_f32(float * pSrc, uint32_t blockSize, float * pResult)
{
  float sum = 0.0f;                          /* Temporary result storage */
  uint32_t blkCnt;                               /* loop counter */

  /* Loop over blockSize number of values */
  blkCnt = blockSize;


  while (blkCnt > 0U)
  {
    /* C = (A[0] + A[1] + A[2] + ... + A[blockSize-1]) */
    sum += *pSrc++;

    /* Decrement the loop counter */
    blkCnt--;
  }

  /* C = (A[0] + A[1] + A[2] + ... + A[blockSize-1]) / blockSize  */
  /* Store the result to the destination */
  *pResult = sum / (float) blockSize;
}
