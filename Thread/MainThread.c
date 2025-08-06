#include "MainThread.h"
#include "SenserThread.h"
#include "Algorithm.h"
#include "Algorithm_FOC.h"
#include "rtthread.h"
#include "tim.h"
#include "adc.h"
#include "i2c.h"
#include "EEPROM.h"
#include "usart.h"
#include "BaseThread.h"
#include "EEPROM.h"
#include "DTek_TLE5012B.h"
#include "arm_math.h"
#include "DebugThread.h"
#include "Conmunicate.h"
#include "pid.h"

// #define MOTOR_NEED_CALIBRATION 1
#define MOTOR 	1

uint8_t rx_buffer[5] = {0}; // 接收缓冲区
int16_t RX_Value= 0; // 接收值

rt_thread_t motorThread; // 电机控制线程
rt_mq_t CAN_mq; // 定义CAN消息队列

SenserData_t data;
Cmd_mq_t	cmd; // 控制命令

volatile Motor_Param_t motor = {
	.is_init = RT_TRUE, // 是否初始化
	.pole_pairs = 11, // 极对数
	.Kv = 400.0f, // 速度常数
	// .Kt = 0.178f, // 转矩常数
	.Kt = 8.4f, // 转矩常数
	.Psai = 0.00217f, // 磁链常数,单位 Wb
	.dir = CW, // 电机方向
	.zero_electric_angle = 5.950301f // 零电角度偏移
}; // 电机参数
volatile Motor_Param_t motor_svpwm = {
	.is_init = RT_TRUE, // 是否初始化
	.pole_pairs = 11, // 极对数
	.Kv = 400.0f, // 速度常数
	// .Kt = 0.178f, // 转矩常数
	.Kt = 8.4f, // 转矩常数
	.Psai = 0.00217f, // 磁链常数,单位 Wb
	.dir = CW, // 电机方向
#if (MOTOR == 2)
	.zero_electric_angle = 1.287433f // 零电角度偏移
#elif (MOTOR == 1)
	.zero_electric_angle = 4.491631f // 零电角度偏移
#endif
}; // 电机参数


const float Param_Angle_PID[5] = {5.0f, 0.00f, 0.0f, 12.0f, 12.0f}; // PID参数
const float Param_Speed_PID[5] = {0.4f, 0.0f, 0.0f, 12.0f, 12.0f}; // PID参数

const float Param_Torque_PID[5] = {2.0f,0.0f, 0.0f, 12.0f, 12.0f}; // PID参数
const float Param_Id_PID[5] = {10.0f, 0.0f, 1.0f, 12.0f, 12.0f}; // PID参数

// const float Param_Torque_PID[5] = {8.0f,0.0f, 0.0f, 12.0f, 12.0f}; // PID参数
// const float Param_Speed_PID[5] = {0.6f, 0.2f, 0.0f, 12.0f, 12.0f}; // PID参数

pid_type_t pid_angle = {0};
pid_type_t pid_speed = {0};
pid_type_t pid_torque = {0};
pid_type_t pid_Id = {0};
static first_order_filter_type_t filter_Iq;
static first_order_filter_type_t filter_Id;
float Id = 0.0f; // d轴电流
float Iq = 0.0f; // q轴电流
void Motor_calibration(void);
 
typedef union{
	uint8_t byte[8];
	float f[2];
}float_union_t;

float target_angle = 0.0f; // 目标角度
float target_speed = 0.0f; // 目标速度
/**
 * @brief 	: 主线程入口函数
 * @author JCML
 * @return NULL
 */
void MainThread_entry(void *parameter){
	HAL_UART_Receive_IT(&huart2, rx_buffer, 5); // 启动UART接收中断
	CAN_mq = rt_mq_create("CAN_mq", sizeof(Cmd_mq_t), 3, RT_IPC_FLAG_FIFO);
	if (CAN_mq == RT_NULL) {
		rt_kprintf("Failed to create CAN message queue\n");
	}
	// rt_kprintf("EEPROM Test: %d\n", AT24C02_Test()); // 测试AT24C02 EEPROM
	while(RT_TRUE){

#if (MOTOR == 1)
		// CAN_SendData(0x123, cmd.Data); // 发送CAN数据 
		rt_mq_recv(CAN_mq, &cmd, sizeof(Cmd_mq_t), RT_WAITING_FOREVER); // 等待接收传感器数据
		float_union_t fu;
		rt_memcpy(&fu.byte, &cmd.Data, sizeof(fu.byte));
		target_angle = fu.f[0]; // 角度
		target_speed = fu.f[1]; // 速度.
		SendFloat("[Rev]:",2, target_angle, target_speed);
		// rt_kprintf("%4X,%2X,%2X,%2X,%2X,%2X,%2X,%2X,%2X\n",cmd.Identifier, cmd.Data[0], cmd.Data[1], 
		// 				cmd.Data[2], cmd.Data[3], cmd.Data[4], cmd.Data[5], cmd.Data[6], cmd.Data[7]);

#elif (MOTOR == 2)
		// rt_mq_recv(senser_mq, &data, sizeof(SenserData_t), RT_WAITING_FOREVER);
		float_union_t fu;
		fu.f[0] = data.angle; // 角度
		fu.f[1] = data.speed; // 速度
		rt_memcpy(&cmd.Data, &fu.byte, sizeof(fu.byte));
		CAN_SendData(0x124, cmd.Data); // 发送CAN数据 
		// SendFloat("Target Angle: %f, Target Speed: %f\n", fu.f[0], fu.f[1]);
		// rt_mq_recv(CAN_mq, &cmd, sizeof(Cmd_mq_t), RT_WAITING_FOREVER); // 等待接收传感器数据
#endif

		rt_thread_mdelay(50);  
	}
}


/**
 * @brief : 电机控制线程入口函数
 * @author JCML
 * @return NULL
 */
void Motor_Control_Thread_entry(void *parameter){
	pid_init(&pid_angle, PID_POSITION, Param_Angle_PID); // 初始化角度PID
	pid_init(&pid_speed, PID_POSITION, Param_Speed_PID); // 初始化速度PID
	pid_init(&pid_Id, PID_POSITION, Param_Id_PID); // 
	pid_init(&pid_torque, PID_POSITION, Param_Torque_PID); // 初始化d轴电流PID
	first_order_filter_init(&filter_Iq, 0.002f, 0.2f); // 初始化Iq滤波器
	first_order_filter_init(&filter_Id, 0.002f, 0.05f); // 初始化Id滤波器
	FOC_init(motor_svpwm); // 初始化电机	
	while(RT_TRUE){
#if defined(MOTOR_NEED_CALIBRATION) && MOTOR_NEED_CALIBRATION == 1
		Motor_calibration(); // 电机标定
		rt_thread_mdelay(1000); // 延时1秒
#else

		rt_mq_recv(senser_mq, &data, sizeof(SenserData_t), RT_WAITING_FOREVER);
		Iq_Id_Calculate(data.Current_A, data.Current_B, data.Current_C, 
							electricalAngle(data.angle), &Iq, &Id); // 计算Iq和Id
		Iq = first_order_filter_calc(&filter_Iq, Iq)-0.0062f; // 滤波Iq+偏移补偿
		Id = first_order_filter_calc(&filter_Id, Id); // 滤波Id
		
		float target = 0.0f;
		//角度的边界处理
		
#if (MOTOR == 1)
	BOUNDARY_PROCESS(target,data.angle-target_angle,0, 2*PI);
		pid_calc(&pid_angle, -target, 0.0f); // 计算角度PID输出
		pid_calc(&pid_speed, data.speed,pid_angle.out); // 计算速度PID输出50*RX_Value/100.0f
		pid_calc(&pid_torque, Torque_Culc(Iq,Id), -pid_angle.out); // 计算q轴电流PID输出 RX_Value*0.05f MAX = 1.3
		// pid_calc(&pid_Id, Id, 0.0f);
		setPhaseVoltage(pid_torque.out, 0.0f, electricalAngle(data.angle), data.voltage, SVPWM_MODE); // 设置电压	
// #elif (MOTOR == 2)
#endif


		// setPhaseVoltage(pid_torque.out,0.0f, electricalAngle(data.angle), data.voltage, SPWM_MODE); // 设置电压

		// SendFloat("[Speed]:", 4, data.speed, pid_speed.set, Iq, Id);
		// SendFloat("[PID]:",6,data.angle,data.speed,(PI + (RX_Value*PI/100.0f)), pid_speed.set,pid_torque.set,Iq);
		// SendFloat("[senser]:",6,data.angle,data.speed, pid_torque.set,pid_torque.fdb,Iq,pid_torque.out);
		// SendToVofa("[kv]",2,data.speed,data.voltage);
		// SendFloat("[Speed]:", 4, (float)TIM1->CCR1, (float)TIM1->CCR2, (float)TIM1->CCR3, Iq);
		pid_clear(&pid_speed); // 清除PID状态
		pid_clear(&pid_torque); // 清除PID状态
		pid_clear(&pid_Id); // 清除PID状态
		rt_thread_mdelay(1);  
#endif // DEBUG
	}
}

/**
 * @brief 电机线程初始化
 * @author JCML
 * @return NULL
 */
int MotorThreadInit(){
	motorThread = rt_thread_create("Motor", Motor_Control_Thread_entry, RT_NULL, 2048, 6, 10);
	if(motorThread == RT_NULL){
		rt_kprintf("Create Motor Thread Failed!\n");
		return -1;
	}
	rt_thread_startup(motorThread);
	// rt_kprintf("Create Motor Thread Success!\n");
	return 1;
}
INIT_APP_EXPORT(MotorThreadInit);


/**
 * @brief 	: 电机标定函数
 * @author JCML
 * @return NULL
 */
void Motor_calibration(void){
	int16_t i = 0;
	rt_kprintf("[Motor Calibration] calibration start...\n");
	//take and angle in the middle
	for(i=0; i<=500; i++){
		float angle = _3PI_2 + 2 * PI * i / 500.0f; // 计算电角度 
		setPhaseVoltage(3.0f,0.0f,angle, 12.0f, SVPWM_MODE); // 设置电压
		updateEncoder(); // 更新编码器
		rt_thread_mdelay(2); // 延时1ms
	}
	updateEncoder(); // 更新编码器

	float mid_angle = getAngle(); // 获取当前角度
	// move one electrical revolution backwards
	for(i=500; i>=0; i--){
		float angle = _3PI_2 + 2 * PI * i / 500.0f; // 计算电角度 
		setPhaseVoltage(3.0f,0.0f,angle, 12.0f, SVPWM_MODE); // 设置电压
		updateEncoder(); // 更新编码器
		rt_thread_mdelay(2); // 延时1ms
	}
	updateEncoder(); // 更新编码器
	float end_angle = getAngle(); // 获取结束角度
	setPhaseVoltage(0.0f,0.0f,0.0f, 0.0f, SVPWM_MODE); // 停止电压输出
	rt_thread_mdelay(200); // 等待1秒
	float moved = ABS(end_angle - mid_angle); // 计算移动的角度
	if(moved < 2*PI/1010.0f){//判断传感器的方向
		rt_kprintf("[Motor Calibration] Failed to notice movement\n");
		motor.dir = UNKNOWN; // 未知方向
	}else if(end_angle > mid_angle){
		rt_kprintf("[Motor Calibration] calibration success! sensor_direction==CCW\n");
		motor.dir = CCW; // 逆时针方向
	}else if(end_angle < mid_angle){
		rt_kprintf("[Motor Calibration] calibration success! sensor_direction==CW\n");
		motor.dir = CW; // 顺时针方向
	}
	//判断极对数是否正确
	rt_bool_t PP_check = !(ABS(moved*motor.pole_pairs - 2*PI) > 0.5f); // 判断极对数是否正确
	if(PP_check){
		rt_kprintf("[Motor Calibration] PP check success! PP=%d\n", motor.pole_pairs);
	}else{
		rt_kprintf("[Motor Calibration] PP check failed! PP=%d, moved=%.3f\n", motor.pole_pairs, moved);
	}


	setPhaseVoltage(6.0f,0.0f,_3PI_2, 12.6f, SVPWM_MODE); // 设置电压
	rt_thread_mdelay(1000);
	updateEncoder(); // 更新编码器

	motor.zero_electric_angle =  _normalizeAngle(_electricalAngle(getAngle(), motor.pole_pairs));; // 获取电角度
	rt_kprintf("[Motor Calibration] Zero electric angle: %f\n", motor.zero_electric_angle);
	setPhaseVoltage(0.0f,0.0f,0.0f, 0.0f, SPWM_MODE); // 停止电压输出
}

/**
 * @brief 	: UART接收完成回调函数
 * 
 * @param huart 
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	rt_interrupt_enter();
	if(huart->Instance == USART2){
		if(rx_buffer[4] == 'A'){
			if(rx_buffer[0] == '-'){
				RX_Value = -((rx_buffer[1]- '0') *100+(rx_buffer[2] - '0')*10+ (rx_buffer[3] - '0')); // 负数处理
			}else{
				RX_Value = (rx_buffer[0] - '0') * 1000 + (rx_buffer[1] - '0') * 100 
						+ (rx_buffer[2] - '0')*10 + (rx_buffer[3] - '0');				
			}
		}else if(rx_buffer[0] == 'A'){
			if(rx_buffer[1] == '-'){
				RX_Value = -((rx_buffer[2]- '0') *100+(rx_buffer[3] - '0')*10+ (rx_buffer[4] - '0')); // 负数处理
			}else{
				RX_Value = (rx_buffer[1] - '0') * 1000 + (rx_buffer[2] - '0') * 100 
						+ (rx_buffer[3] - '0')*10 + (rx_buffer[4] - '0');			    
			}

		}
		// rt_kprintf("Received: %s %d\n", rx_buffer, RX_Value);
	}
	HAL_UART_Receive_IT(&huart2, rx_buffer, 5);
	rt_interrupt_leave();
}

int PWM_Init(void){
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
	HAL_GPIO_WritePin(EN1_PWM1N_GPIO_Port, EN1_PWM1N_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(EN2_PWM2N_GPIO_Port, EN2_PWM2N_Pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(EN3_PWM3N_GPIO_Port, EN3_PWM3N_Pin, GPIO_PIN_SET);
	return 1;	
}
INIT_BOARD_EXPORT(PWM_Init);




