//
// Created by mulai on 2024/9/27.
//
#include "stdarg.h"
#include "string.h"
#include "stdio.h"
#include "DebugThread.h"
#include "rtthread.h"
#include "usart.h"

rt_mq_t debug_mq;
rt_thread_t debug_thread;
Vofa_HandleTypedef vofa;

void Output(const char *str, int len) {
#ifdef DEBUG_BY_UART
  HAL_UART_Transmit_DMA(&huart2, (uint8_t *)str, len);
#endif
}

void SendFloat(const char *Name, int Count, ...) {
  va_list args;
  MessageNode_t msg;
  //转存数据到msg中
  msg.Method = Send_Normal;

  strcpy(msg.Name,Name);
  msg.Count = Count;

  va_start(args, Count);
  for(uint8_t i = 0; i < Count; i++){//提取参数
    msg.Data[i] = va_arg(args, double);
  }

  va_end(args);
  rt_mq_send(debug_mq, &msg, sizeof(MessageNode_t));
}
/*
 * 定义一个Print输出函数，但由于队列的长度有限，只能发20个字符以内的数据
 * */
void Print(const char *format, ...) {
  MessageNode_t msg;
  va_list args;
  const char *str;
  msg.Method = Send_String;

  va_start(args, format);
  msg.Count = vsnprintf((char *)str, 128, (char *)format, args);
  va_end(args);
  Output(str,msg.Count);
  rt_mq_send(debug_mq, &msg, sizeof(MessageNode_t));
}

void SendToVofa(const char *Name, int Count, ...) {
  va_list args;
  MessageNode_t msg;
  //转存数据到msg中
  msg.Method = Send_JustFloat;

  strcpy(msg.Name,Name);
  msg.Count = Count;

  va_start(args, Count);
  for(uint8_t i = 0; i < Count; i++){//提取参数
    msg.Data[i] = (float)va_arg(args, double);
  }

  va_end(args);
  rt_mq_send(debug_mq, &msg, sizeof(MessageNode_t));
}

uint8_t float_to_str(char *strBuffer, float num, int precision) {
  // 计算字符串的长度
  uint8_t len = snprintf(NULL, 0, "%.*f", precision, num)+1;
  // 分配足够的内存来存储字符串
  char* str = (char*)rt_malloc(len * sizeof(char));
  // 使用sprintf将浮点数转换为字符串
  snprintf(str, len, "%.*f", precision, num);
  strcat(strBuffer, str);
  rt_free(str);
  return len;
}

void Vofa_SendDataCallBack(Vofa_HandleTypedef *handle, uint8_t *data, uint16_t length){
  Output((char*)data,length);
}
void DebugThread(void *parameter)
{
  /* USER CODE BEGIN Debug_Task_Entry */
  debug_mq = rt_mq_create("debug_MQ", sizeof(MessageNode_t), 5, RT_IPC_FLAG_FIFO);
  MessageNode_t ReadyToSend;
  /* Infinite loop */
  for(;;)
  {
    //接收数据
    rt_mq_recv(debug_mq, &ReadyToSend, sizeof(MessageNode_t), RT_WAITING_FOREVER);
    if(ReadyToSend.Method == Send_Normal){
      char *str = (char *)rt_malloc(64);//此处只能直接申请一个足够大的区域去暂存数据
      uint8_t msgLen = rt_sprintf(str,"%s",ReadyToSend.Name);
      for(uint8_t i = 0; i < ReadyToSend.Count; i++){
        msgLen += float_to_str(str,ReadyToSend.Data[i], 4);
        if (i == ReadyToSend.Count-1)	break;//最后一次不加分隔
        strcat(str, ",");msgLen++;
      }
      strcat(str,"\r\n");
      Output(str,msgLen);
      rt_free(str);
    }
    else if(ReadyToSend.Method == Send_JustFloat){
      Vofa_JustFloat(&vofa,ReadyToSend.Data, ReadyToSend.Count);
    } else if(ReadyToSend.Method == Send_String){
      Output((char *)&ReadyToSend.Data,ReadyToSend.Count);
    }
    rt_thread_mdelay(80);
  }
  /* USER CODE END Debug_Task_Entry */
}
int DebugThread_Init(void)
{
  /* USER CODE BEGIN Debug_Task_Init */
  debug_thread = rt_thread_create("DebugThread", DebugThread, RT_NULL,
                                               1024, 10, 50);
  if (debug_thread != RT_NULL){
    rt_thread_startup(debug_thread);
    // rt_kprintf("DebugThread started successfully!\n");
  }
  return 1;
  /* USER CODE END Debug_Task_Init */
}

INIT_APP_EXPORT(DebugThread_Init);



