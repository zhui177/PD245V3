/*
 * i2c1_bus.h - I2C1 总线初始化（PB6=SCL, PB9=SDA, AF4, 100kHz）
 * HUSB238（PD 诱骗）与 SC7A20（陀螺仪）共享本总线
 */
#ifndef _I2C1_BUS_H
#define _I2C1_BUS_H

#include "main.h"

extern I2C_HandleTypeDef hi2c1;

void I2C1_AppInit(void);

#endif /* _I2C1_BUS_H */
