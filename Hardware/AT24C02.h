#ifndef AT24C02_H
#define AT24C02_H

#include "main.h"

#define AT24C02_ADDRESS 0xA0  // Default I2C address (A2-A0 pins grounded)
#define AT24C02_PAGE_SIZE 8
#define AT24C02_MEM_SIZE 256

// Software I2C pin configuration
typedef struct {
    GPIO_TypeDef* SDA_Port;
    uint16_t SDA_Pin;
    GPIO_TypeDef* SCL_Port;
    uint16_t SCL_Pin;
} AT24C02_I2C_Config;

// Initialize with custom I2C pins
void AT24C02_Init(AT24C02_I2C_Config *config);

// Basic operations
HAL_StatusTypeDef AT24C02_WriteByte(uint16_t addr, uint8_t data);
HAL_StatusTypeDef AT24C02_ReadByte(uint16_t addr, uint8_t *data);
HAL_StatusTypeDef AT24C02_WritePage(uint16_t addr, uint8_t *data, uint8_t len);
HAL_StatusTypeDef AT24C02_ReadBuffer(uint16_t addr, uint8_t *data, uint16_t len);

#endif // AT24C02_H