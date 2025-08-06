#ifndef __ALGORITHM_H
#define __ALGORITHM_H

#include "stdint.h"
#include "rtthread.h"

#ifndef fp32
typedef float fp32;
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define DEG_TO_RAD  0.0174532925199432f

#define GET_BIT(reg, bit)   (((reg) >> bit) & 0x01)
#define ABS(x)              ((x) < 0 ? -(x) : (x))

#define MALLOC rt_malloc
/* 角度边界处理 */
#define BOUNDARY_PROCESS(var, ref, exp, max)  \
    if ((ref) - (exp) >= (max / 2)) {         \
        var = (ref)-max;                      \
    } else if ((ref) - (exp) <= -(max / 2)) { \
        var = (ref) + max;                    \
    } else {                                  \
        var = (ref);                          \
    }

typedef struct {
    fp32 input;         //输入数据
    fp32 out;           //输出数据
    fp32 min_value;     //限幅最小值
    fp32 max_value;     //限幅最大值
    fp32 frame_period;  //时间间隔
} ramp_function_source_t;

typedef struct {
    fp32 input;         //输入数据
    fp32 out;           //滤波输出的数据
    fp32 num;           //滤波参数
    fp32 frame_period;  //滤波的时间间隔 单位 s
} first_order_filter_type_t;

typedef struct {
    fp32 Kp;
    fp32 value[2];  //误差项 0最新 1上一次
} feedforward_type_t;

typedef struct
{
    float *pBuf;
    uint8_t ItemNum;
    uint8_t ItemCnt;
    uint8_t ItemIdx;
    float fSum;
    float out;
}RollingMeanFilterValue;

typedef struct
{
    float Last_P;
    float Now_P;
    float out;
    float Kg;
    float Q;
    float R;
}Kalman;

void ramp_init(ramp_function_source_t *ramp_source_type);
void ramp_calc(ramp_function_source_t *ramp_source_type, fp32 input, fp32 step);
void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num);
fp32 first_order_filter_calc(first_order_filter_type_t *first_order_filter_type, fp32 input);
void feedforward_init(feedforward_type_t *handle, fp32 parameter);
fp32 feedforward_calc(feedforward_type_t *handle, fp32 set);
void RollingMeanFilter_Init(RollingMeanFilterValue *Filter,uint8_t ItemNum);
float RollingMeanFilter(RollingMeanFilterValue *Filter, float input);
void Kalman_Init(Kalman *kfp, float Q, float R);
float KalmanFilter(Kalman *kfp,float input);

#ifdef __cplusplus
}
#endif

#endif
