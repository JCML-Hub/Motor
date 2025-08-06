#include "AT24C02.h"
#include "main.h"
#include <string.h>

static AT24C02_I2C_Config i2c_config;

// Software I2C delay (adjust based on your MCU clock)
static void i2c_delay(void) {
    for(volatile int i = 0; i < 10; i++);
}

static void i2c_start(void) {
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
    i2c_delay();
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_RESET);
    i2c_delay();
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_RESET);
    i2c_delay();
}

static void i2c_stop(void) {
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
    i2c_delay();
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_SET);
    i2c_delay();
}

static uint8_t i2c_write_byte(uint8_t data) {
    for(uint8_t i = 0; i < 8; i++) {
        HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, (data & 0x80) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        data <<= 1;
        HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
        i2c_delay();
        HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_RESET);
        i2c_delay();
    }
    
    // Read ACK
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
    i2c_delay();
    uint8_t ack = !HAL_GPIO_ReadPin(i2c_config.SDA_Port, i2c_config.SDA_Pin);
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_RESET);
    i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(uint8_t ack) {
    uint8_t data = 0;
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_SET);
    
    for(uint8_t i = 0; i < 8; i++) {
        HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
        i2c_delay();
        data <<= 1;
        data |= HAL_GPIO_ReadPin(i2c_config.SDA_Port, i2c_config.SDA_Pin);
        HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_RESET);
        i2c_delay();
    }
    
    // Send ACK/NACK
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, ack ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
    i2c_delay();
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_RESET);
    i2c_delay();
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_SET);
    return data;
}

void AT24C02_Init(AT24C02_I2C_Config *config) {
    memcpy(&i2c_config, config, sizeof(AT24C02_I2C_Config));
    
    // Initialize GPIO pins
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = i2c_config.SDA_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(i2c_config.SDA_Port, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = i2c_config.SCL_Pin;
    HAL_GPIO_Init(i2c_config.SCL_Port, &GPIO_InitStruct);
    
    // Set both lines high initially
    HAL_GPIO_WritePin(i2c_config.SDA_Port, i2c_config.SDA_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(i2c_config.SCL_Port, i2c_config.SCL_Pin, GPIO_PIN_SET);
}

HAL_StatusTypeDef AT24C02_WriteByte(uint16_t addr, uint8_t data) {
    if(addr >= AT24C02_MEM_SIZE) return HAL_ERROR;
    
    i2c_start();
    if(!i2c_write_byte(AT24C02_ADDRESS | ((addr >> 8) & 0x07))) {
        i2c_stop();
        return HAL_ERROR;
    }
    if(!i2c_write_byte(addr & 0xFF)) {
        i2c_stop();
        return HAL_ERROR;
    }
    if(!i2c_write_byte(data)) {
        i2c_stop();
        return HAL_ERROR;
    }
    i2c_stop();
    
    // Wait for write completion (tWR = 5ms max)
    HAL_Delay(5);
    return HAL_OK;
}

HAL_StatusTypeDef AT24C02_ReadByte(uint16_t addr, uint8_t *data) {
    if(addr >= AT24C02_MEM_SIZE) return HAL_ERROR;
    
    i2c_start();
    if(!i2c_write_byte(AT24C02_ADDRESS | ((addr >> 8) & 0x07))) {
        i2c_stop();
        return HAL_ERROR;
    }
    if(!i2c_write_byte(addr & 0xFF)) {
        i2c_stop();
        return HAL_ERROR;
    }
    
    i2c_start();
    if(!i2c_write_byte(AT24C02_ADDRESS | 0x01)) {
        i2c_stop();
        return HAL_ERROR;
    }
    
    *data = i2c_read_byte(0); // NACK for last byte
    i2c_stop();
    return HAL_OK;
}

HAL_StatusTypeDef AT24C02_WritePage(uint16_t addr, uint8_t *data, uint8_t len) {
    if(addr >= AT24C02_MEM_SIZE || len > AT24C02_PAGE_SIZE || 
       (addr % AT24C02_PAGE_SIZE) + len > AT24C02_PAGE_SIZE) {
        return HAL_ERROR;
    }
    
    i2c_start();
    if(!i2c_write_byte(AT24C02_ADDRESS | ((addr >> 8) & 0x07))) {
        i2c_stop();
        return HAL_ERROR;
    }
    if(!i2c_write_byte(addr & 0xFF)) {
        i2c_stop();
        return HAL_ERROR;
    }
    
    for(uint8_t i = 0; i < len; i++) {
        if(!i2c_write_byte(data[i])) {
            i2c_stop();
            return HAL_ERROR;
        }
    }
    i2c_stop();
    
    // Wait for write completion (tWR = 5ms max)
    HAL_Delay(5);
    return HAL_OK;
}

HAL_StatusTypeDef AT24C02_ReadBuffer(uint16_t addr, uint8_t *data, uint16_t len) {
    if(addr >= AT24C02_MEM_SIZE || addr + len > AT24C02_MEM_SIZE) {
        return HAL_ERROR;
    }
    
    i2c_start();
    if(!i2c_write_byte(AT24C02_ADDRESS | ((addr >> 8) & 0x07))) {
        i2c_stop();
        return HAL_ERROR;
    }
    if(!i2c_write_byte(addr & 0xFF)) {
        i2c_stop();
        return HAL_ERROR;
    }
    
    i2c_start();
    if(!i2c_write_byte(AT24C02_ADDRESS | 0x01)) {
        i2c_stop();
        return HAL_ERROR;
    }
    
    for(uint16_t i = 0; i < len; i++) {
        data[i] = i2c_read_byte(i == len - 1 ? 0 : 1); // NACK for last byte
    }
    i2c_stop();
    return HAL_OK;
}