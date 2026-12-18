/*
 * param_store.c - 参数掉电保存
 * 主 Flash 最后一页（0x0807F800，2KB）做环形槽：
 *   - 槽 40 字节 = 5 个 64 位双字（L4 主 Flash 仅支持双字编程）
 *   - 追加写第一个全 0xFF 槽，页满则整页擦除后重写槽 0
 *   - 载入取最后一个 magic+CRC 有效的槽
 * 注意：Load/Save 必须在主循环上下文调用（含 Flash 编程等待，勿在中断里用）
 */
#include "param_store.h"

#define PS_FLASH_BASE    0x08000000UL
#define PS_PAGE_SIZE     0x800UL          /* L431 页 2KB */
#define PS_PAGE_ADDR     (PS_FLASH_BASE + 127UL * PS_PAGE_SIZE)   /* 0x0807F800 */
#define PS_SLOT_SZ       40U
#define PS_SLOTS         (PS_PAGE_SIZE / PS_SLOT_SZ)              /* 51 */
#define PARAM_MAGIC      0xAAU              /* 加自动限流开关+基准电阻，旧记录失效 */

/* ---------- Flash 底层 ---------- */
static void ps_flash_unlock(void)
{
  FLASH->KEYR = 0x45670123U;
  FLASH->KEYR = 0xCDEF89ABU;
}

static void ps_flash_lock(void)
{
  FLASH->CR |= FLASH_CR_LOCK;
}

static void ps_wait_bsy(void)
{
  while ((FLASH->SR & FLASH_SR_BSY) != 0)
  {
  }
  if ((FLASH->SR & FLASH_SR_EOP) != 0)
  {
    FLASH->SR = FLASH_SR_EOP;             /* 写 1 清除 */
  }
}

static uint8_t ps_write_dword(uint32_t addr, uint64_t data)
{
  FLASH->CR |= FLASH_CR_PG;
  *(volatile uint64_t *)addr = data;
  ps_wait_bsy();
  FLASH->CR &= ~FLASH_CR_PG;
  return (uint8_t)((FLASH->SR & (FLASH_SR_EOP | FLASH_SR_PROGERR | FLASH_SR_WRPERR)) != 0
                   ? (((FLASH->SR & FLASH_SR_EOP) != 0) ? 1U : 0U) : 1U);
}

static void ps_erase_page(void)
{
  uint32_t pnb = (PS_PAGE_ADDR - PS_FLASH_BASE) / PS_PAGE_SIZE;

  ps_wait_bsy();
  FLASH->CR &= ~(FLASH_CR_PG | FLASH_CR_PER | FLASH_CR_MER1);
  FLASH->CR |= FLASH_CR_PER;
  FLASH->CR = (FLASH->CR & ~FLASH_CR_PNB) | ((pnb << FLASH_CR_PNB_Pos) & FLASH_CR_PNB);
  FLASH->CR |= FLASH_CR_STRT;
  ps_wait_bsy();
  FLASH->CR &= ~FLASH_CR_PER;
}

/* ---------- 业务 ---------- */
static uint16_t ps_crc(const params_t *p)
{
  const uint8_t *b = (const uint8_t *)p;
  uint16_t sum = 0;
  uint8_t i;

  for (i = 0; i < 38U; i++)               /* magic..reserved 共 38 字节 */
  {
    sum = (uint16_t)(sum + b[i]);
  }
  return sum;
}

void Param_Defaults(params_t *p)
{
  p->magic = PARAM_MAGIC;
  p->pwm_limit = 10;                      /* 默认 10%，新手低功率起步 */
  p->volt_idx = 5;                        /* 默认请求 20V */
  p->sleep_sec = 5;                       /* 默认 5 秒运动休眠 */
  p->rot_mode = 0;                        /* 自动 */
  p->sleep_mode = 2;                      /* 默认运动休眠 */
  p->auto_pwm = 1;                        /* 默认开启自动限流 */
  p->target = 50;                         /* 默认 50°C，新手低温起步 */
  p->kp_x100 = 1000;                      /* P = 10.0 %/°C */
  p->ki_x1000 = 10;                       /* I = 0.010 %/(周期·°C) */
  p->kd_x10 = 400;                        /* D = 40.0 %/(°C/周期) */
  p->preset[0] = 50;                      /* 常用温度默认 50/300/350/400 */
  p->preset[1] = 300;
  p->preset[2] = 350;
  p->preset[3] = 400;
  p->calib[0] = 0;                        /* 温度校准偏差默认全 0（未校准） */
  p->calib[1] = 0;
  p->calib[2] = 0;
  p->calib_hi[0] = 0;
  p->calib_hi[1] = 0;
  p->calib_hi[2] = 0;
  p->iron_r_x10 = 25;                     /* 默认基准电阻 2.5Ω */
  p->reserved = 0;
  p->crc = 0;
  p->crc = ps_crc(p);
}

void Param_Load(params_t *p)
{
  params_t t;
  uint32_t addr;
  int32_t i;
  const uint32_t *w;
  uint32_t *dst;

  Param_Defaults(p);
  /* 从尾向前找最后一个有效槽 */
  for (i = PS_SLOTS - 1; i >= 0; i--)
  {
    addr = PS_PAGE_ADDR + (uint32_t)i * PS_SLOT_SZ;
    w = (const uint32_t *)addr;
    if (w[0] == 0xFFFFFFFFUL && w[1] == 0xFFFFFFFFUL)
    {
      continue;                           /* 空槽 */
    }
    dst = (uint32_t *)&t;
    dst[0] = w[0];
    dst[1] = w[1];
    dst[2] = w[2];
    dst[3] = w[3];
    dst[4] = w[4];
    dst[5] = w[5];
    dst[6] = w[6];
    dst[7] = w[7];
    dst[8] = w[8];
    dst[9] = w[9];
    if ((t.magic == PARAM_MAGIC) && (t.crc == ps_crc(&t)))
    {
      *p = t;
    }
    break;                                /* 最后写入的槽无论有效与否都停 */
  }
}

void Param_Save(const params_t *p)
{
  params_t t = *p;
  uint32_t addr;
  const uint32_t *w;
  uint32_t i;
  int32_t slot = -1;

  t.magic = PARAM_MAGIC;
  t.crc = ps_crc(&t);
  w = (const uint32_t *)&t;

  /* 找第一个空槽（双字粒度） */
  for (i = 0; i < PS_SLOTS; i++)
  {
    addr = PS_PAGE_ADDR + i * PS_SLOT_SZ;
    if (*(const uint32_t *)addr == 0xFFFFFFFFUL &&
        *(const uint32_t *)(addr + 4) == 0xFFFFFFFFUL &&
        *(const uint32_t *)(addr + 8) == 0xFFFFFFFFUL)
    {
      slot = (int32_t)i;
      break;
    }
  }
  if (slot < 0)
  {
    ps_erase_page();                      /* 页满：擦除后回到槽 0 */
    slot = 0;
  }

  ps_flash_unlock();
  ps_wait_bsy();
  addr = PS_PAGE_ADDR + (uint32_t)slot * PS_SLOT_SZ;
  (void)ps_write_dword(addr,      ((uint64_t)w[1] << 32) | w[0]);
  (void)ps_write_dword(addr + 8,  ((uint64_t)w[3] << 32) | w[2]);
  (void)ps_write_dword(addr + 16, ((uint64_t)w[5] << 32) | w[4]);
  (void)ps_write_dword(addr + 24, ((uint64_t)w[7] << 32) | w[6]);
  (void)ps_write_dword(addr + 32, ((uint64_t)w[9] << 32) | w[8]);
  ps_flash_lock();
}
