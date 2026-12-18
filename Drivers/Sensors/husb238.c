/*
 * husb238.c - HUSB238 USB-PD 诱骗芯片驱动
 * 命令序列与挡位编码均逆向自本机原厂固件
 * PD245-IronPen-V3_24-7-21_CR_FIXPD.bin 0x08007244：
 *   写 SRC_PDO=table[idx] → 写 GO_COMMAND=1 → 写 GO_COMMAND=0（1-0 脉冲）
 *   编码表 @0x08012FA0 = {0x10,0x20,0x30,0x80,0x90,0xA0}
 *   （bit4 置位，推测为断开后自动重新请求位）
 */
#include "husb238.h"
#include "i2c1_bus.h"

#define HUSB238_ADDR8       (0x08 << 1)
#define REG_PD_STATUS0      0x00
#define REG_PD_STATUS1      0x01
#define REG_SRC_PDO_5V      0x02
#define REG_SRC_PDO         0x08
#define REG_GO_COMMAND      0x09

/* GO 命令 */
#define GO_REQUEST_PDO      0x01
/* #define GO_GET_SRC_CAP  0x04  ← 禁用：原厂固件从不发 Get_SRC_Cap，发它
 *   会触发充电头重新协商、20V 合同丢失、VBUS 掉回 5V。能力改由直接读
 *   0x02~0x07（上电协商后硬件自动填充）获取。 */

/* 挡位 → SRC_PDO 寄存器编码（取自原厂固件 0x08012FA0 处编码表） */
static const uint8_t pdo_code[HUSB238_LEVELS] = {0x10, 0x20, 0x30, 0x80, 0x90, 0xA0};

/* 电流索引 → mA（16 级，datasheet 表） */
static const uint16_t cur_tab[16] = {
  500, 700, 1000, 1250, 1500, 1750, 2000, 2250,
  2500, 2750, 3000, 3250, 3500, 4000, 4500, 5000
};
/* 电压索引 → V（PD_STATUS0 高 4 位） */
static const uint8_t volt_tab[7] = {0, 5, 9, 12, 15, 18, 20};

uint8_t husb238_ok = 0;

/* 能力缓存（RefreshCaps 更新） */
static uint8_t  lvl_det[HUSB238_LEVELS];
static uint16_t lvl_ma[HUSB238_LEVELS];
/* 状态缓存（Poll 更新） */
static uint8_t  st0, st1;

static uint8_t reg_read(uint8_t reg)
{
  uint8_t v = 0;
  (void)HAL_I2C_Mem_Read(&hi2c1, HUSB238_ADDR8, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 20);
  return v;
}

static void reg_write(uint8_t reg, uint8_t val)
{
  (void)HAL_I2C_Mem_Write(&hi2c1, HUSB238_ADDR8, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
}

void HUSB238_Init(void)
{
  husb238_ok = 0;
  st0 = 0;
  st1 = 0;
  if (HAL_I2C_IsDeviceReady(&hi2c1, HUSB238_ADDR8, 2, 20) != HAL_OK)
  {
    return;                               /* 芯片不在线（未接或无电） */
  }
  husb238_ok = 1;
  /* 开机只探测在线状态，不在此处发起 Get_SRC_Cap / 挡位请求：
   * 上电初期 HUSB238 可能仍在与充电头做初始 PD 协商，过早下发命令
   * 会干扰协商。能力刷新与挡位升压推迟到主循环（充电头稳定后）。 */
  HUSB238_Poll();
}

void HUSB238_RefreshCaps(void)
{
  uint8_t i, v;

  if (!husb238_ok)
  {
    return;
  }
  /* 关键：不主动发 Get_SRC_Cap（GO=0x04）！
   * 原厂固件全程从不发 Get_SRC_Cap，升压/换挡只写 SRC_PDO+GO 脉冲。
   * 发 Get_SRC_Cap 会触发充电头重新协商，导致 20V 合同丢失、VBUS 掉回
   * 5V（进设置页刷新能力时尤其明显）。0x02~0x07 六个 PDO 寄存器的
   * bit7(支持位)与低4位(电流)在上电/协商后由硬件自动填充，直接读即可。 */
  for (i = 0; i < HUSB238_LEVELS; i++)
  {
    v = reg_read(REG_SRC_PDO_5V + i);
    lvl_det[i] = (v & 0x80) ? 1 : 0;
    lvl_ma[i] = cur_tab[v & 0x0F];
  }
}

void HUSB238_RequestLevel(uint8_t idx)
{
  if (!husb238_ok)
  {
    return;
  }
  if (idx >= HUSB238_LEVELS)
  {
    idx = HUSB238_LEVELS - 1;
  }
  reg_write(REG_SRC_PDO, pdo_code[idx]);
  reg_write(REG_GO_COMMAND, GO_REQUEST_PDO);   /* GO=1 触发请求 */
  reg_write(REG_GO_COMMAND, 0x00);              /* GO=0 复位（原厂 1-0 脉冲） */
}

void HUSB238_Poll(void)
{
  if (!husb238_ok)
  {
    return;
  }
  st0 = reg_read(REG_PD_STATUS0);
  st1 = reg_read(REG_PD_STATUS1);
}

uint8_t HUSB238_Attached(void)
{
  /* 官方 REV1.0：PD_STATUS1 bit6 = ATTACH（1=已连接），bit7 = CC_DIR（CC 线方向） */
  return (uint8_t)((st1 & 0x40) != 0);
}

uint8_t HUSB238_GetVoltage(void)
{
  return volt_tab[(st0 >> 4) & 0x07];
}

uint16_t HUSB238_GetCurrentMA(void)
{
  return cur_tab[st0 & 0x0F];
}

uint8_t HUSB238_LevelDetected(uint8_t idx)
{
  return (idx < HUSB238_LEVELS) ? lvl_det[idx] : 0;
}

uint16_t HUSB238_LevelCurrentMA(uint8_t idx)
{
  return (idx < HUSB238_LEVELS) ? lvl_ma[idx] : 0;
}
