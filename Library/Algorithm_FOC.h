#ifndef __ALGORITHM_FOC_H
#define __ALGORITHM_FOC_H

#include "rtthread.h"
#include "arm_math.h"
#include "Algorithm.h"

//3开根号
#define SQRT_3      1.7320508075688f
#define _3PI_2      4.71238898038f

#define MOTOR_TORQUE_CONSTANT 0.111756756756f // 电机转矩常数
#define PP 11 // 极对数
// 限幅函数
#define Constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
//计算电角度
// 电角度=机械角度*极对数
#define _electricalAngle(shaft_angle, pole_pairs) ((shaft_angle) * (pole_pairs))

enum Direction_t : int8_t {
    CW      = 1,  // clockwise
    CCW     = -1, // counter clockwise
    UNKNOWN = 0   // not yet known or invalid state
};

typedef enum {
    Sector_NULL = 0,    //{0, 0, 0}, // Sector 0
    Sector_1 = 3,    //{1, 0, 0}, // Sector 1
    Sector_2 = 1,    //{1, 1, 0}, // Sector 2
    Sector_3 = 5,    //{0, 1, 0}, // Sector 3
    Sector_4 = 4,    //{0, 1, 1}, // Sector 4
    Sector_5 = 6,    //{0, 0, 1}, // Sector 5
    Sector_6 = 2     //{1, 0, 1}  // Sector 6
}Sector_t;

typedef enum {
    SPWM_MODE=1,
    SVPWM_MODE,
    NONE_MODE
}PWM_Mode_t;

typedef struct{
    rt_bool_t is_init; // 是否初始化
    float R; // 线电阻
    float L; // 线电感
    float Kv; // 速度常数
    float Kt; // 转矩常数
    float Psai; // 磁链常数
    uint8_t pole_pairs; // 极对数
    enum Direction_t dir; // 电机方向
    float zero_electric_angle; // 零电角度偏移
}Motor_Param_t;


void FOC_init(Motor_Param_t param);
float _normalizeAngle(float angle);
float Torque_Culc(float Iq, float Id);
void Iq_Id_Calculate(float cur_A, float cur_B, float cur_C, float angle_el, float *Iq, float *Id);
float electricalAngle(float magneticAngle);
void setPhaseVoltage(float Uq, float Ud, float angle_el, float power_vol, PWM_Mode_t mode);
void SPWM_SetPWM(float vol, float Ua, float Ub, float Uc);
void SPWM_Ctrl( float Uq, float Ud, float angle_el, float power_vol);
void OpenVelocity(float target_velocity, float power_supply_voltage);
//控制相关函数
void velocityOpenloop(float target_velocity);
#endif
