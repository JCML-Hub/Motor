/*
 * @Author: jcml mulaii@qq.com
 * @Date: 2025-07-23 16:28:06
 * @LastEditors: jcml mulaii@qq.com
 * @LastEditTime: 2025-07-31 14:44:54
 * @FilePath: \Motor\Thread\MainThread.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef __MAINTHREAD_H_
#define __MAINTHREAD_H_

#include "main.h"

void MainThread_entry(void *parameter);
float ConvertTemp(uint16_t adc_value);

#endif

