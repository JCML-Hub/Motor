/*
 * @Author: jcml mulaii@qq.com
 * @Date: 2025-07-31 23:52:46
 * @LastEditors: jcml mulaii@qq.com
 * @LastEditTime: 2025-08-01 03:09:17
 * @FilePath: \Motor\Library\Conmunicate.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "Conmunicate.h"
#include "main.h"
#include "fdcan.h"
#include "rtthread.h"

CAN_TxFrame_t CAN_TxFrame = {
  .hfdcan = &hfdcan1,
  .TxHeader = {
    .Identifier 				  = 0x280U,
    .IdType 					    = FDCAN_STANDARD_ID,  // 标准标识符
    .TxFrameType 				  = FDCAN_DATA_FRAME,   // 数据帧
    .DataLength 				  = FDCAN_DLC_BYTES_8,  // 数据长度为8字节
    .ErrorStateIndicator  = FDCAN_ESI_ACTIVE,   // 错误状态指示器
    .BitRateSwitch 			  = FDCAN_BRS_OFF,      // 波特率切换关闭
    .FDFormat 					  = FDCAN_CLASSIC_CAN,  // 使用经典CAN格式
    .TxEventFifoControl 	= FDCAN_NO_TX_EVENTS, // 不使用Tx事件FIFO
    .MessageMarker 			  = 0,                  // 消息标记
  }
};
CAN_RxFrame_t CAN_RxFrame = {0};


int CAN_Filter_Config(void){
  FDCAN_FilterTypeDef FDCAN1_FilterConfig;
	
	FDCAN1_FilterConfig.IdType = FDCAN_STANDARD_ID;
  FDCAN1_FilterConfig.FilterIndex = 0;
  FDCAN1_FilterConfig.FilterType = FDCAN_FILTER_MASK;
  FDCAN1_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  FDCAN1_FilterConfig.FilterID1 = 0x00000000; 
  FDCAN1_FilterConfig.FilterID2 = 0x00000000; 
  
	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_FilterConfig) != HAL_OK){
		Error_Handler();
	}
		
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK){
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK){
    Error_Handler();
  }
 
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK){
    Error_Handler();
  }
  return 1;
}
INIT_APP_EXPORT(CAN_Filter_Config);

void CAN_SendData(uint32_t id, uint8_t *data){
  CAN_TxFrame.TxHeader.Identifier = id;
  
  for(uint8_t i = 0; i < 8; i++){
    CAN_TxFrame.TxData[i] = data[i];
  }
  
  if(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &CAN_TxFrame.TxHeader, CAN_TxFrame.TxData) != HAL_OK){
    Error_Handler();
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ID){
  rt_interrupt_enter();
  if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &CAN_RxFrame.RxHeader, CAN_RxFrame.RxData) != HAL_OK){
    Error_Handler();
  }

  CAN_RxFrame.Cmd_mq.Identifier = CAN_RxFrame.RxHeader.Identifier;
  rt_memcpy(CAN_RxFrame.Cmd_mq.Data, CAN_RxFrame.RxData, 8);
  if(CAN_mq != RT_NULL){
    rt_mq_send(CAN_mq, &CAN_RxFrame.Cmd_mq, sizeof(Cmd_mq_t));
  }
 
  rt_interrupt_leave();
}