#include "SenserThread.h"
#include "MainThread.h"
#include "rtthread.h"
#include "DTek_TLE5012B.h"
#include "tim.h"
#include "adc.h"
#include "Algorithm.h"
#include "SysConfig.h"
#include "arm_math.h"

#pragma clang diagnostic ignored "-Wincompatible-function-pointer-types"


//Encoder Values
float angle_prev 	= 0.0f; // 上一次的角度
float angle_prev_ts = 0.0f; // 上一次的时间戳
float angle_curr 	= 0.0f; // 当前角度
float angle_curr_ts = 0.0f; // 当前时间戳
float velocity 		= 0.0f; // 当前速度
int32_t rotation_prev = 0; // 上一次的圈数
int32_t rotation 		= 0; // 当前转动圈数

first_order_filter_type_t filter[4] = {0};
first_order_filter_type_t filter_speed = {0};
volatile uint16_t adc_value[5]={0};
static rt_thread_t Senser; 
static SenserData_t data = {0};
rt_mq_t senser_mq; // 消息队列
extern uint16_t RX_Value;
extern uint32_t micros(void);

void Senser_entry(void *parameter){
	HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED);
	rt_thread_mdelay(10);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_value, 5);
	TEL5012B_Init();
	rt_thread_mdelay(10);
	angle_prev = ReadFromSensor(READ_ANGLE_VAL_CMD) * DEG_TO_RAD; // 初始化角度
	angle_prev_ts = micros(); // 初始化时间戳
	rt_thread_mdelay(1);
	angle_curr = ReadFromSensor(READ_ANGLE_VAL_CMD) * DEG_TO_RAD; // 设置当前角度为初始角度
	angle_curr_ts = micros();
	// 初始化滤波器
	for(uint8_t i=0;i<4;i++){
	    first_order_filter_init(&filter[i], 0.002f, 0.012f);
	}
	first_order_filter_init(&filter_speed, 0.002f, 0.15f);
	while(RT_TRUE){
		// data.angle = ReadFromSensor(READ_ANGLE_VAL_CMD);	
		// data.speed = first_order_filter_calc(&filter_speed, getSpeed(data.angle));
		// data.angle = data.angle * DEG_TO_RAD; // 转换为弧度
		// data.speed = data.speed * DEG_TO_RAD; // 转换为弧度每秒
		updateEncoder(); // 更新编码器
		data.angle = angle_curr; // 更新角度
		data.speed = velocity; // 更新速度
		data.rotations = rotation; // 更新圈数

		data.temp = ReadFromSensor(READ_TEMP_CMD);
		data.speed 	   = first_order_filter_calc(&filter_speed, data.speed); // 速度滤波
		data.Current_A = (4038.737538f - adc_value[0]) * Current_Gain;
		data.Current_B = (4063.544833f - adc_value[1]) * Current_Gain;
		data.Current_C = (4052.319202f - adc_value[2]) * Current_Gain; 
		data.voltage   = first_order_filter_calc(&filter[3],33.8f*adc_value[4]/4095); // 电压值;//

		rt_mq_send(senser_mq, &data, sizeof(SenserData_t));
		rt_thread_mdelay(1);
		
	}
	rt_mq_delete(senser_mq); // 删除消息队列
	rt_thread_delete(Senser); // 删除线程
}

//更新编码器
void updateEncoder(void){
	angle_curr = ReadFromSensor(READ_ANGLE_VAL_CMD) * DEG_TO_RAD; // 读取当前角度并转换为弧度
	if(angle_curr < 0)	return; // 如果角度小于0，直接返回
	angle_curr_ts = micros(); // 获取当前时间戳
	float delta_angle = angle_curr - angle_prev; // 计算角度差
	if(ABS(delta_angle) > (0.8f * 2 * PI)){ // 如果角度差大于0.8 * 2 * PI,说明已完成一圈
		rotation += (delta_angle > 0) ? 1 : -1; // 根据角度差的正负来判断转动方向
	}
	//get velocity
	float Ts = (angle_curr_ts - angle_prev_ts) * 1e-6f; // 计算时间间隔
	if(Ts > 0 && Ts < 0.005f){// 确保时间间隔在合理范围内
		velocity = ((float)(rotation - rotation_prev) * 2 * PI + (angle_prev - angle_curr)) / Ts; // 计算速度
	}
	angle_prev = angle_curr; // 更新上一次的角度
	angle_prev_ts = angle_curr_ts; // 更新上一次的时间戳
	rotation_prev = rotation; // 更新上一次的圈数
}

float getAngle(void){
	return angle_curr; // 返回当前角度
}

// 初始化基础线程
int SenserThreadInit(){
	senser_mq = rt_mq_create("SenserMQ", sizeof(SenserData_t), 10, RT_IPC_FLAG_FIFO);
	if(senser_mq == RT_NULL){
		rt_kprintf("Create SenserMQ Failed!\n");
		return -1;
	}
	// rt_kprintf("Create SenserMQ Success!\n");
	Senser = rt_thread_create("Senser", Senser_entry, RT_NULL, 2048, 5, 10);
	if(Senser == RT_NULL){
		rt_kprintf("Create Senser Thread Failed!\n");
		return -1;
	}
	rt_thread_startup(Senser);
	// rt_kprintf("Create Senser Thread Success!\n");
	return 1;
}
INIT_COMPONENT_EXPORT(SenserThreadInit);
