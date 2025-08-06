/*
 * @Author: jcml mulaii@qq.com
 * @Date: 2025-07-23 21:11:32
 * @LastEditors: jcml mulaii@qq.com
 * @LastEditTime: 2025-07-31 16:52:17
 * @FilePath: \Motor\Thread\SysConfig.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef  _SYSCONFIG_H
#define  _SYSCONFIG_H

#include "main.h"
#include "rtthread.h"

#define SetBit(value, bit)      ((value) |= (1 << (bit))) // Set a specific bit in a value
#define ClearBit(value, bit)    ((value) &= ~(1 << (bit))) // Clear
#define GetBit(value, bit)      ((((value) >> (bit)) & 1)? RT_TRUE : RT_FALSE) // Get a specific bit from a value
#define ToggleBit(value, bit)   ((value) ^= (1 << (bit))) // Toggle a s pecific bit in a value
//日志输出等级，0为不输出

#define AT24CXX_Write_ADDR 0xA0 // AT24C02写地址
#define AT24CXX_Read_ADDR  0xA1 // AT24C02读地址

#define Current_Gain    0.00157742f
#define Iq_Gain         4.13025f

#define LOG_LEVEL   2

#endif // ! _MAIN_THREAD_H
