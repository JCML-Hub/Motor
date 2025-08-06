#include "Algorithm_FOC.h"
#include "main.h"
#include "tim.h"

#define voltage_power_supply 12.6
#define Pi PI

Motor_Param_t motor_param = {0};

 
/**********************系统运行时间***************************/
__STATIC_INLINE uint32_t GXT_SYSTICK_IsActiveCounterFlag(void)
{
  return ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == (SysTick_CTRL_COUNTFLAG_Msk));
}
static uint32_t getCurrentMicros(void)
{
  /* Ensure COUNTFLAG is reset by reading SysTick control and status register */
  GXT_SYSTICK_IsActiveCounterFlag();
  uint32_t m = HAL_GetTick();
  const uint32_t tms =SysTick->LOAD + 1;
  __IO uint32_t u = tms - SysTick->VAL;
  if (GXT_SYSTICK_IsActiveCounterFlag()) {
    m = HAL_GetTick();
    u = tms - SysTick->VAL;
  }
  return (m * 1000 + (u * 1000) / tms);
}
//获取系统时间，单位us
uint32_t micros(void)
{
  return getCurrentMicros();
}

// 归一化角度到 [0,2PI]
float _normalizeAngle(float angle){
  float a = fmod(angle, 2*PI);   //取余运算可以用于归一化，列出特殊值例子算便知
  return a >= 0 ? a : (a + 2*PI);  
}

/**
 * @brief   : 计算电角度
 * 
 * @param magneticAngle   : 磁角度，单位为度
 * @param polePairs       : 极对数
 * @return float          : 电角度，单位为弧度
 */
float electricalAngle(float magneticAngle){
  if(motor_param.is_init == RT_FALSE){
    rt_kprintf("Error: Invalid pole pairs or direction.\n");
    return 0.0f; // 返回0表示错误
  }
  // 磁角度转换为弧度
  // magneticAngle = magneticAngle * DEG_TO_RAD;
  // 计算电角度并归一化到 [0,2PI]
  return _normalizeAngle((float)(motor_param.dir * motor_param.pole_pairs)*magneticAngle
                               - motor_param.zero_electric_angle);
}
void FOC_init(Motor_Param_t param){
  motor_param.is_init = param.is_init; // 设置初始化标志
  motor_param.pole_pairs = param.pole_pairs; // 设置极对数
  motor_param.dir = param.dir; // 设置电机方向
  motor_param.zero_electric_angle = param.zero_electric_angle; // 设置零电角度偏ffset
  motor_param.R = param.R; // 设置线电阻
  motor_param.L = param.L; // 设置线电感
  motor_param.Kv = param.Kv; // 设置速度常数
  motor_param.Kt = param.Kt; // 设置转矩常数
  motor_param.Psai = param.Psai; // 设置磁链常数
}


float Torque_Culc(float Iq, float Id){
  return -Iq * motor_param.Kt; // 计算转矩
}

void Iq_Id_Calculate(float cur_A, float cur_B, float cur_C, float angle_el, float *Iq, float *Id){
  // 使用克拉克变换将三相电流转换为两相电流
  float Ialpha, Ibeta;
  if(!cur_A){
    arm_clarke_f32(cur_B, cur_C, &Ialpha, &Ibeta);
  }else if(!cur_B){
    arm_clarke_f32(cur_A, cur_C, &Ialpha, &Ibeta);
  }else if(!cur_C){
    arm_clarke_f32(cur_A, cur_B, &Ialpha, &Ibeta);
  }else{
    float mid = (cur_A + cur_B + cur_C) / 3.0f; // 计算三相电流的平均值
    cur_A -= mid; // 偏移三相电流
    cur_B -= mid;
    arm_clarke_f32(cur_A, cur_B, &Ialpha, &Ibeta); // 使用克拉克变换
  }
  // 使用帕克变换将两相电流转换为d轴和q轴电流
  arm_park_f32(Ialpha, Ibeta, Id, Iq, arm_sin_f32(angle_el), arm_cos_f32(angle_el));
}

/**
  * @brief: 将电压 Uq 和 Ud 转换为三相电压 Ua, Ub, Uc
  * @param Ud: d轴电压
  * @param Uq: q轴电压
  * @param angle_el: 电角度
  * @param Ua, Ub, Uc: 输出的三相电压
  * @note: 使用帕克逆变换和克拉克逆变换来计算三相电压
  * @公式:帕克逆变换
 *                      | U_alpha |   =   |  cos(theta) -sin(theta)  |   x   | U_d | 
 *                      | U_beta  |       |  sin(theta)  cos(theta)  |       | U_q |
 * *      克拉克逆变换
 * *                    | U_a |   =   |  1      -1/2    |   x   | U_alpha |
 *                      | U_b |       |  0    sqrt(3)/2 |   x   | U_beta  |
 * *                    | U_c |       |  0   -sqrt(3)/2 |
  * *
*/
void SPWM_Ctrl( float Uq, float Ud, float angle_el, float power_vol){
  // 帕克逆变换
  float Ualpha=0, Ubeta=0;
  arm_inv_park_f32(Ud, Uq, &Ualpha, &Ubeta, arm_sin_f32(angle_el), arm_cos_f32(angle_el));
  float Ua=0, Ub=0, Uc=0;
  // 克拉克逆变换
  arm_inv_clarke_f32(Ualpha, Ubeta, &Ua, &Ub);
  Uc = -Ua - Ub; // 计算第三相
  // rt_kprintf("%f,%f,%f,%f,%f\n",Ualpha,Ubeta,angle_el, *Ua, *Ub); // 调试输出
  SPWM_SetPWM(power_vol, Ua, Ub, Uc); // 设置PWM输出
}
/**
 * @brief     : 将三相电压 Ua, Ub, Uc 转换为电压 Uq 和 Ud
 * @param vol : 电源电压
 * @param Ua  : A相电压
 * @param Ub  : B相电压
 * @param Uc  : C相电压
 */
void SPWM_SetPWM(float vol, float Ua, float Ub, float Uc){
  Ua += vol/2;//将其偏移到输入电压的一半
  Ub += vol/2;
  Uc += vol/2;
  Ua = Constrain(Ua / vol, 0.0f , 1.0f );
  Ub = Constrain(Ub / vol, 0.0f , 1.0f );
  Uc = Constrain(Uc / vol, 0.0f , 1.0f );
  
  //写入PWM到PWM 0 1 2 通道
  htim1.Instance->CCR1=Ua*CCR_MAX;//调节占空比
  htim1.Instance->CCR2=Ub*CCR_MAX;//调节占空比
  htim1.Instance->CCR3=Uc*CCR_MAX;//调节占空比
  // rt_kprintf("%d,%d,%d,%d,%d\n",HAL_GPIO_ReadPin(PWM1_GPIO_Port, PWM1_Pin),
  //             HAL_GPIO_ReadPin(PWM2_GPIO_Port, PWM2_Pin),HAL_GPIO_ReadPin(PWM3_GPIO_Port, PWM3_Pin),TIM1->CCR1,TIM1->CNT);
}

void SVPWM_SetPWM(float power_vol, float Ualpha, float Ubeta){
  //获取扇区位置
  float Ua = Ubeta; // 计算Ua
  float Ub = (SQRT_3 * Ualpha - Ubeta) / 2.0f; // 计算Ub
  float Uc = (-SQRT_3 * Ualpha - Ubeta) / 2.0f; // 计算Uc
  
  Sector_t sector = Sector_NULL; // 初始化扇区为Sector_NUL
  sector += (Ua > 0) ? 1 : 0; // 根据Uc的符号确定扇区
  sector += (Ub > 0) ? 2 : 0; // 根据Ub的符号确定扇区
  sector += (Uc > 0) ? 4 : 0;
  // rt_kprintf("%d,%.2f,%.2f,%.2f\n",sector,Ualpha*100,Ubeta*100,Uc*100); // 调试输出
  //计算duty
  float Duty_x=0.0f, Duty_y=0.0f, Duty_z=0.0f;

  float K = SQRT_3 / power_vol;
  switch(sector){
    case Sector_1:
      Duty_x =  K * Ub;
      Duty_y =  K * Ua;  break;
    case Sector_2:
      Duty_x = -K * Ub;
      Duty_y = -K * Uc;  break;
    case Sector_3:
      Duty_x =  K * Ua;
      Duty_y =  K * Uc;  break;
    case Sector_4:
      Duty_x = -K * Ua;
      Duty_y = -K * Ub;  break;
    case Sector_5:
      Duty_x =  K * Uc;
      Duty_y =  K * Ub;  break;
    case Sector_6:
      Duty_x = -K * Uc;    
      Duty_y = -K * Ua;  break;
    default:
      Duty_x = 0.0f;
      Duty_y = 0.0f;break;
  }

  float sum = Duty_x + Duty_y;
  if(sum > 1.0f){// 如果总和大于1，则进行归一化处理
    Duty_x /= sum;
    Duty_y /= sum;
  }
  // 计算第三相的占空比
  Duty_z=(1-Duty_x-Duty_y)*0.5f;

  // rt_kprintf("%d,%.3f,%.3f,%.3f\n",sector, (Duty_x+Duty_y+Duty_z)*100, (Duty_x+Duty_z)*100, Duty_z*100); // 调试输出

  float U=0.0f, V=0.0f, W=0.0f;
  // 将占空比转换为PWM值
  switch(sector){
    case Sector_1:
      U = Duty_z; // U相
      V = Duty_x + Duty_z; // V相
      W = Duty_x + Duty_y + Duty_z; // W相
      break;
    case Sector_2:
      U = Duty_x + Duty_z; // U相
      V = Duty_z; // V相
      W = Duty_x + Duty_y + Duty_z; // W相
      break;
    case Sector_3:
      U = Duty_x + Duty_y + Duty_z; // U相
      V = Duty_z; // V相
      W = Duty_x + Duty_z; // W相
      break;
    case Sector_4:
      U = Duty_x + Duty_y + Duty_z; // U相
      V = Duty_x + Duty_z; // V相
      W = Duty_z; // W相
      break;
    case Sector_5:
      U = Duty_x + Duty_z; // U相
      V = Duty_x + Duty_y + Duty_z; // V相
      W = Duty_z; // W相
      break;
    case Sector_6:
      U = Duty_z; // U相
      V = Duty_x + Duty_y + Duty_z; // V相
      W = Duty_x + Duty_z; // W相
      break; 
    default:
      U = 0.0f; // U相
      V = 0.0f; // V相
      W = 0.0f; // W相
      break;
  }
  // rt_kprintf("%d,%f,%f,%f\n",sector, U*CCR_MAX, V*CCR_MAX, W*CCR_MAX); // 调试输出
  // 将占空比转换为PWM值
  htim1.Instance->CCR1 = (uint16_t)(U * CCR_MAX);
  htim1.Instance->CCR2 = (uint16_t)(V * CCR_MAX);
  htim1.Instance->CCR3 = (uint16_t)(W * CCR_MAX);
}

void setPhaseVoltage(float Uq, float Ud, float angle_el, float power_vol, PWM_Mode_t mode){
  float Ualpha, Ubeta;
  if(mode == NONE_MODE){
    htim1.Instance->CCR1 = 0;
    htim1.Instance->CCR2 = 0;
    htim1.Instance->CCR3 = 0;
    return;
  }else if(mode == SPWM_MODE){
    SPWM_Ctrl(Uq, Ud, angle_el, power_vol); // 计算三相电压
    return;
  }else if(mode == SVPWM_MODE){
    // 帕克逆变换
    
    arm_inv_park_f32(Uq, Ud, &Ualpha, &Ubeta, arm_sin_f32(angle_el), arm_cos_f32(angle_el));
    SVPWM_SetPWM(power_vol, Ualpha, Ubeta); // 计算三相电压
    // OpenVelocity(2.0, 12.0); // 开环速度控制
  }
}

/** 
 * @brief   : 开环速度控制函数
 * 
 * @param target_velocity   : 目标速度
 * @param power_supply_voltage  : 电源电压，单位为 V
 */
void OpenVelocity(float target_velocity, float power_supply_voltage){
  uint32_t now_us = micros();
  static uint32_t last_us = 0; // 上一次的时间戳
  static float shaft_angle = 0; // 机械角度
  static float Ua, Ub, Uc;

  float Ts = (now_us - last_us) * 1e-6f; // 计算时间间隔，单位为秒
  last_us = now_us; // 更新上一次的时间戳
  shaft_angle = _normalizeAngle(shaft_angle + target_velocity * Ts); // 计算机械角度
  float angle_el = _electricalAngle(shaft_angle, 11); // 计算
  angle_el = _normalizeAngle(angle_el); // 归一化电角度

  SPWM_Ctrl(power_supply_voltage/3, 0, angle_el, power_supply_voltage); // 计算三相电压
  // SPWM_SetPWM(power_supply_voltage, Ua, Ub, Uc); // 设置PWM输出

  // rt_kprintf("%f,%f,%f,%f,%f\n",Ua,Ub,Uc,angle_el,shaft_angle);  
}

//开环速度函数,来自网络
void velocityOpenloop(float target_velocity){
  static float open_loop_timestamp = 0; // 用于记录上一次的时间戳
  static float shaft_angle = 0; // 机械角度
  static float dc_a,dc_b,dc_c;
  static float Ualpha,Ubeta;
  static float zero_electric_angle = 0; // 零电角度

  unsigned long now_us = micros();  //获取从开启芯片以来的微秒数，它的精度是 4 微秒。 micros() 返回的是一个无符号长整型（unsigned long）的值
  
  //计算当前每个Loop的运行时间间隔
  float Ts = (now_us - open_loop_timestamp) * 1e-6f;

  // 通过乘以时间间隔和目标速度来计算需要转动的机械角度，存储在 shaft_angle 变量中。在此之前，还需要对轴角度进行归一化，以确保其值在 0 到 2π 之间。
  shaft_angle = _normalizeAngle(shaft_angle + target_velocity*Ts);
  //以目标速度为 10 rad/s 为例，如果时间间隔是 1 秒，则在每个循环中需要增加 10 * 1 = 10 弧度的角度变化量，才能使电机转动到目标速度。
  //如果时间间隔是 0.1 秒，那么在每个循环中需要增加的角度变化量就是 10 * 0.1 = 1 弧度，才能实现相同的目标速度。因此，电机轴的转动角度取决于目标速度和时间间隔的乘积。

  // 使用早前设置的voltage_power_supply的1/3作为Uq值，这个值会直接影响输出力矩
  // 最大只能设置为Uq = voltage_power_supply/2，否则ua,ub,uc会超出供电电压限幅
  float Uq = voltage_power_supply/3;
  float angle_el = _electricalAngle(shaft_angle, 11); // 计算电角度，11是极对数
  // 归一化电角度到 [0,2PI]
  angle_el = _normalizeAngle(angle_el + zero_electric_angle);
  // 帕克逆变换
  // Ualpha = -Uq*arm_sin_f32(angle_el); 
  // Ubeta = Uq*arm_cos_f32(angle_el); 
  arm_inv_park_f32(Uq, 0, &Ualpha, &Ubeta,arm_sin_f32(angle_el),arm_cos_f32(angle_el));
  // 克拉克逆变换
  // dc_a = Ualpha + voltage_power_supply/2;
  // dc_b = (SQRT_3*Ubeta-Ualpha)/2 + voltage_power_supply/2;
  // dc_c = (-Ualpha-SQRT_3*Ubeta)/2 + voltage_power_supply/2;
  arm_inv_clarke_f32(Ualpha, Ubeta, &dc_a, &dc_b);
  dc_c = -dc_a - dc_b; // 计算第三相
  dc_a += voltage_power_supply/2; // 偏移到0-1范围
  dc_b += voltage_power_supply/2; // 偏移到0-1范围
  dc_c += voltage_power_supply/2; // 偏移到0-1范围
  dc_a = Constrain(dc_a / voltage_power_supply, 0.0f , 1.0f );
  dc_b = Constrain(dc_b / voltage_power_supply, 0.0f , 1.0f );
  dc_c = Constrain(dc_c / voltage_power_supply, 0.0f , 1.0f );
  // rt_kprintf("%f,%f,%f,%f\n",dc_a*1440,dc_b*1440,dc_c*1440,Ualpha);
  //写入PWM到PWM 0 1 2 通道
  htim1.Instance->CCR1=dc_a*CCR_MAX;//调节占空比
  htim1.Instance->CCR2=dc_b*CCR_MAX;//调节占空比
  htim1.Instance->CCR3=dc_c*CCR_MAX;//调节占空比
  
  
  open_loop_timestamp = now_us;  //用于计算下一个时间间隔
}

