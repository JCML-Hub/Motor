/*
 * @Author: jcml mulaii@qq.com
 * @Date: 2025-07-23 21:07:03
 * @LastEditors: jcml mulaii@qq.com
 * @LastEditTime: 2025-07-31 16:52:07
 * @FilePath: \Motor\Hardware\EEPROM.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef  EEPROM_H
#define  EEPROM_H

#include "main.h"
#include "SysConfig.h"


#define AT24CXX_TEST_ADDR       0x00
#define AT24CXX_TEST_BUFF_SIZE  100
#define AT24CXX_TEST_SIZE       100

int AT24C02_write(uint8_t addr, uint8_t* dataPtr, uint16_t dataSize);
int AT24C02_read (uint8_t addr, uint8_t* dataPtr, uint16_t dataSize);
int AT24C02_Test(void);
void I2C_Scan(I2C_HandleTypeDef *hi2c);

#endif // ! _MAIN_THREAD_H
