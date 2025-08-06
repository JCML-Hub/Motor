/*
 * @Author: jcml mulaii@qq.com
 * @Date: 2025-07-31 15:41:28
 * @LastEditors: jcml mulaii@qq.com
 * @LastEditTime: 2025-07-31 15:46:55
 * @FilePath: \Motor\Hardware\i2c_bus.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "i2c_bus.h"
#include "i2c_hal.h"


#define AT24C02_ADDRESS			0xA0

uint8_t EE_Read(uint8_t addr){
	uint8_t dat;
	I2CStart();
	I2CSendByte(0xA0);
	I2CWaitAck();
	I2CSendByte(addr);
	I2CWaitAck();
	I2CStop();
	
	I2CStart();
	I2CSendByte(0xA1);
	I2CWaitAck();
	dat = I2CReceiveByte();
	I2CWaitAck();
	I2CStop();
	return dat;
}

void EE_Wrinte(uint8_t addr, uint8_t data){
	I2CStart();
	I2CSendByte(0xA0);
	I2CWaitAck();
	I2CSendByte(addr);
	I2CWaitAck();
	I2CSendByte(data);
	I2CWaitAck();
	I2CStop();
}


void EE_WriteN(uint8_t addr, uint8_t *data, uint8_t len){
	I2CStart();
	I2CSendByte(0xA0);
	I2CWaitAck();
	I2CSendByte(addr);
	I2CWaitAck();
	while(len--){
		I2CSendByte(*data++);
		I2CWaitAck();
	}
	I2CStop();
}
