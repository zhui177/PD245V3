/*
 * sc7a20.c - SC7A20 三轴加速度计驱动（LIS2DH 寄存器兼容）
 * I2C 7 位地址 0x18（写 0x30 / 读 0x31）——逆向自本机原厂固件
 * PD245-IronPen-V3_24-7-21_CR_FIXPD.bin 0x08009C04（写 r1=0x30）
 * 与 0x08009B80（读 r1=0x31）。注意：与 LIS2DH 的 0x19/0x1D 不同！
 * 初始化寄存器序列照抄原厂 0x08009B24：
 *   CTRL1(0x20)=0x37  50Hz 正常模式 XYZ
 *   CTRL2(0x21)=0x00  CTRL3(0x22)=0x10(DRDY->INT1)  CTRL4(0x23)=0x08(HR±2g)
 *   CTRL5(0x24)=0x00  CTRL6(0x25)=0x02
 *   WHO_AM_I(0x0F) 期望 0x11（原厂同样检查此值）
 * 数据：12bit 左对齐，合并后右移 4 位，HR±2g 下 1mg/LSB（原厂同款处理）
 */
#include "sc7a20.h"
#include "i2c1_bus.h"

#define SC7A20_WHO_AM_I     0x0F        /* 期望 0x11 */
#define SC7A20_CTRL1        0x20        /* ODR/模式/轴使能 */
#define SC7A20_CTRL2        0x21
#define SC7A20_CTRL3        0x22
#define SC7A20_CTRL4        0x23
#define SC7A20_CTRL5        0x24
#define SC7A20_CTRL6        0x25
#define SC7A20_OUTX_L       0x28        /* 起始，bit7 自动增量 */

/* 原厂初始化值 */
#define CFG_CTRL1           0x37        /* 50Hz 正常模式 XYZ */
#define CFG_CTRL2           0x00
#define CFG_CTRL3           0x10        /* DRDY 路由到 INT1 */
#define CFG_CTRL4           0x08        /* 高分辨率 ±2g */
#define CFG_CTRL5           0x00
#define CFG_CTRL6           0x02

uint8_t sc7a20_ok = 0;
static uint8_t dev_addr8 = 0;

static uint8_t reg_read(uint8_t reg)
{
  uint8_t v = 0;
  (void)HAL_I2C_Mem_Read(&hi2c1, dev_addr8, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 20);
  return v;
}

static uint8_t reg_write(uint8_t reg, uint8_t val)
{
  return (uint8_t)(HAL_I2C_Mem_Write(&hi2c1, dev_addr8, reg,
                                     I2C_MEMADD_SIZE_8BIT, &val, 1, 20) == HAL_OK);
}

void SC7A20_Init(void)
{
  /* 候选地址：0x18 优先（原厂实测），0x19 备用（部分批次 SA0=1） */
  static const uint8_t cand[2] = {0x18, 0x19};
  uint8_t i, id;

  sc7a20_ok = 0;
  dev_addr8 = 0;
  for (i = 0; i < 2; i++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(cand[i] << 1), 2, 20) == HAL_OK)
    {
      dev_addr8 = (uint8_t)(cand[i] << 1);
      break;
    }
  }
  if (dev_addr8 == 0)
  {
    return;
  }
  /* WHO_AM_I：原厂期望 0x11；兼容 0x0B（部分批次实测值） */
  id = reg_read(SC7A20_WHO_AM_I);
  if ((id != 0x11) && (id != 0x0B))
  {
    dev_addr8 = 0;
    return;
  }
  /* 寄存器序列照抄原厂 */
  if (!reg_write(SC7A20_CTRL1, CFG_CTRL1))
  {
    dev_addr8 = 0;
    return;
  }
  /* CTRL1 回读验证（确认写通道真正工作） */
  if (reg_read(SC7A20_CTRL1) != CFG_CTRL1)
  {
    dev_addr8 = 0;
    return;
  }
  (void)reg_write(SC7A20_CTRL2, CFG_CTRL2);
  (void)reg_write(SC7A20_CTRL3, CFG_CTRL3);
  (void)reg_write(SC7A20_CTRL4, CFG_CTRL4);
  (void)reg_write(SC7A20_CTRL5, CFG_CTRL5);
  (void)reg_write(SC7A20_CTRL6, CFG_CTRL6);
  sc7a20_ok = 1;
}

/* 读三轴，单位 mg。返回 1=成功 */
uint8_t SC7A20_ReadXYZ(int16_t *mg_x, int16_t *mg_y, int16_t *mg_z)
{
  uint8_t buf[6];
  int16_t v;

  if (!sc7a20_ok)
  {
    return 0;
  }
  if (HAL_I2C_Mem_Read(&hi2c1, dev_addr8, (uint16_t)(SC7A20_OUTX_L | 0x80),
                       I2C_MEMADD_SIZE_8BIT, buf, 6, 20) != HAL_OK)
  {
    return 0;
  }
  /* 12bit 左对齐 → 右移 4 位，HR ±2g 时 1 mg/LSB */
  v = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
  *mg_x = v >> 4;
  v = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
  *mg_y = v >> 4;
  v = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
  *mg_z = v >> 4;
  return 1;
}
