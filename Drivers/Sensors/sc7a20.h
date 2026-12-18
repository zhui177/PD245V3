/*
 * sc7a20.h - SC7A20 三轴加速度计驱动（LIS2DH 寄存器兼容）
 * I2C 地址 0x19（SA0=GND）或 0x1D（SA0=VDD），自动探测
 * 用于：静止休眠检测 + 握持姿态（屏幕 180 度旋转）
 */
#ifndef _SC7A20_H
#define _SC7A20_H

#include "main.h"

extern uint8_t sc7a20_ok;              /* 探测结果：0=芯片不在线 */

void SC7A20_Init(void);                /* 双地址探测 + 50Hz HR 模式配置 */
uint8_t SC7A20_ReadXYZ(int16_t *mg_x, int16_t *mg_y, int16_t *mg_z);

#endif /* _SC7A20_H */
