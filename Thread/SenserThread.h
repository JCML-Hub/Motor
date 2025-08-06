#ifndef __SENSERTHREAD_H_
#define __SENSERTHREAD_H_

#include "main.h"
#include "rtthread.h"
typedef struct{
    float angle; // 角度
    float speed; // 速度
    int32_t rotations; // 圈数
    float Current_A; // 电流A
    float Current_B; // 电流B
    float Current_C; // 电流C
    float temp; // 温度
    float voltage; // 电压
} SenserData_t;

extern rt_mq_t senser_mq; // 消息队列

void updateEncoder(void);
float getAngle(void);
void Senser_entry(void *parameter);

#endif

