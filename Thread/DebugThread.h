//
// Created by mulai on 2024/9/27.
//

#ifndef DEBUGTHREAD_H
#define DEBUGTHREAD_H
#include "main.h"
#include "Vofa.h"
#include "rtthread.h"

#define DEBUG_BY_UART
// #define DEBUG_BY_USB

typedef enum {
    Send_Normal = 0,
    Send_JustFloat = 1,
    Send_String = 2
} Method_t;

#pragma pack(1)
typedef struct {
    char Name[10];
    uint8_t Count;
    float Data[6];

    Method_t Method;
} MessageNode_t;
#pragma pack()

extern Vofa_HandleTypedef vofa;
void Init();
void Print(const char *format, ...);
void SendFloat(const char Name[], int Count, ...);
void SendToVofa(const char Name[], int Count, ...);
void Output(const char *str, int len);
static uint8_t float_to_str(char *strBuffer, float num, int precision);
void StartTask02(void *argument);

#endif //INFATRY_BALANCE_DEBUGTASK_H
