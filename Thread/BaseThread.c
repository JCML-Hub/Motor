#include "BaseThread.h"
#include "MainThread.h"
#include "rtthread.h"
#include "EEPROM.h"
#include "DTek_TLE5012B.h"
#include "tim.h"
#include "adc.h"
// #include "i2c.h"

#pragma clang diagnostic ignored "-Wincompatible-function-pointer-types"

rt_thread_t basethread;

// 初始化基础线程
int BaseThreadInit(){
	basethread = rt_thread_create("BaseThread", basethread_entry, RT_NULL, 1024, 10, 20);
	rt_thread_startup(basethread);
	return 1;
}

void basethread_entry(void *parameter){
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_4);
	
	while(RT_TRUE){
		
		TIM3->CCR2 = 1000;
		TIM3->CCR3 = 0;
		TIM3->CCR4 = 0;
		rt_thread_mdelay(100);
		TIM3->CCR2 = 0;
		TIM3->CCR3 = 1000;
		TIM3->CCR4 = 0;
		rt_thread_mdelay(100);
		TIM3->CCR2 = 0;
		TIM3->CCR3 = 0;
		TIM3->CCR4 = 1000;
		rt_thread_mdelay(100);
	}
}

// void I2C_Scan(I2C_HandleTypeDef *hi2c){
//     uint8_t data;
//     for (uint16_t address = 1; address < 127; address++){
//         if (HAL_I2C_Mem_Read(hi2c, address << 1, 0, I2C_MEMADD_SIZE_8BIT, &data, 1, 0) == HAL_OK){
//             // 找到了设备，打印设备地址
//             rt_kprintf("\nFound I2C device at address: 0x%02X\n", address);
//         }else {
//             // 没有找到设备，打印错误信
//             if(address%10 == 0)
//                 rt_kprintf(".");
//         }
//     }
//     rt_thread_mdelay(1);
//     rt_kprintf("\n");
// }

INIT_APP_EXPORT(BaseThreadInit);
