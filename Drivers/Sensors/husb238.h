/*
 * husb238.h - HUSB238 USB-PD 诱骗芯片驱动（I2C 地址 0x08 固定）
 * 寄存器布局与编码已与 datasheet 参考实现（Duckle29/HUSB238 Arduino 库）
 * 交叉验证：
 *   0x00 PD_STATUS0  高4位=当前协商电压索引，低4位=电流索引
 *   0x01 PD_STATUS1  ATTACH / CC_DIR / PD_RESPONSE
 *   0x02-0x07 SRC_PDO_5V/9V/12V/15V/18V/20V
 *                   bit7=该挡位被充电头支持，低4位=电流索引
 *   0x08 SRC_PDO    挡位选择编码（不连续！）
 *   0x09 GO_COMMAND 0x01=请求选定挡位 0x04=获取充电头能力
 */
#ifndef _HUSB238_H
#define _HUSB238_H

#include "main.h"

/* 挡位索引 0-5 对应 5V/9V/12V/15V/18V/20V */
#define HUSB238_LEVELS      6

extern uint8_t husb238_ok;             /* 探测结果：0=芯片不在线 */

void    HUSB238_Init(void);            /* 探测 + 刷新能力（含 250ms 协商等待） */
void    HUSB238_RefreshCaps(void);     /* 发 Get Source Cap 并读回 6 挡位能力 */
void    HUSB238_RequestLevel(uint8_t idx);   /* 请求 idx 挡位（0-5） */
void    HUSB238_Poll(void);            /* 读状态寄存器到缓存（供 2s 轮询） */
uint8_t HUSB238_Attached(void);        /* 充电头在位 */
uint8_t HUSB238_GetVoltage(void);      /* 当前协商电压 V（0=未知） */
uint16_t HUSB238_GetCurrentMA(void);   /* 当前协商电流 mA */
uint8_t HUSB238_LevelDetected(uint8_t idx); /* idx 挡位被充电头支持 */
uint16_t HUSB238_LevelCurrentMA(uint8_t idx); /* idx 挡位最大电流 mA */

#endif /* _HUSB238_H */
