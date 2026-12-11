#ifndef USER_IO_H
#define USER_IO_H

#include <stdint.h>
#include "stm32g4xx_hal.h"

// 启动 ADC2 电位器与母线电压的循环 DMA 采样。
HAL_StatusTypeDef UserIO_StartDma(void);

// 读取电位器原始 ADC 值。
uint16_t Pot_ReadRaw(void);

// 读取 PB2 原始 ADC 值，并按分压网络换算为母线电压。
uint16_t BusVoltage_ReadRaw(void);
float BusVoltage_RawToVolts(uint16_t raw);

// 由 1 ms 任务更新滤波值。
void BusVoltage_Update1ms(void);
float BusVoltage_GetMeasuredVolts(void);
float BusVoltage_GetControlVolts(void);
uint8_t BusVoltage_IsValid(void);

// 读取按键 1/2 原始电平。
uint8_t Button1_ReadLevel(void);
uint8_t Button2_ReadLevel(void);

// 控制 LED 灯。
void Led_Set(uint8_t on);
void Led_Toggle(void);

#endif
