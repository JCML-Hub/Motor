/*
 * @Author: jcml mulaii@qq.com
 * @Date: 2025-07-31 23:52:46
 * @LastEditors: jcml mulaii@qq.com
 * @LastEditTime: 2025-08-01 02:02:41
 * @FilePath: \Motor\Library\Conmunicate.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef __CONMUNICATE_H
#define __CONMUNICATE_H

#include "rtthread.h"
#include "Algorithm.h"
#include "fdcan.h"

typedef struct{
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8]; //CAN发送数据
}CAN_TxFrame_t;


typedef struct{
    uint32_t Identifier;    // 标识符
    uint8_t  Data[8];       // 数据
}Cmd_mq_t;

typedef struct{
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8]; //CAN接收数据
    Cmd_mq_t Cmd_mq; // 命令消息队列
}CAN_RxFrame_t;


extern rt_mq_t CAN_mq;


void CAN_SendData(uint32_t id, uint8_t *data);
void CAN_FilterConfig(void);
#endif
