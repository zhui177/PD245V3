/*
 * param_store.h - 用户参数掉电保存（主 Flash 最后一页 2KB 环形槽）
 * L431 无独立 EEPROM，用 0x0807F800 页（页号 127）。
 * 每槽 40 字节（5 个 64 位双字），页共 51 槽，追加写、满页擦除。
 */
#ifndef _PARAM_STORE_H
#define _PARAM_STORE_H

#include "main.h"

/* 槽结构（40 字节，勿改字段顺序；改结构需 bump PARAM_MAGIC） */
typedef struct {
  /* 双字 0 */
  uint8_t  magic;        /* 0xAA */
  uint8_t  pwm_limit;    /* PWM 上限 1-100 */
  uint8_t  volt_idx;     /* 诱骗挡位 0-5 */
  uint8_t  rot_mode;     /* 0=自动 1=右手(正向) 2=左手(180°) */
  uint8_t  sleep_mode;   /* 休眠模式 0=OFF 1=HALL(磁感应) 2=MOTION(运动) */
  uint8_t  auto_pwm;     /* 自动限流开关 1=开 0=关 */
  uint16_t sleep_sec;    /* 运动休眠 0=关 1-300s */
  /* 双字 1 */
  uint16_t target;       /* 目标温度 50-450 */
  uint16_t kp_x100;      /* P = kp_x100/100 %/°C，50-3000*/
  uint16_t ki_x1000;     /* I = ki_x1000/1000 %/(周期·°C)，1-100*/
  uint16_t kd_x10;       /* D = kd_x10/10 %/(°C/周期)，0-1000*/
  /* 双字 2 */
  uint16_t preset[4];    /* 常用温度 ×4（默认 50/300/350/400） */
  /* 双字 3 */
  int16_t  calib[3];     /* 温度校准偏差[0..2]（0.1°C，0=未校准） */
  /* 双字 4 */
  int16_t  calib_hi[3];  /* 温度校准偏差[3..5]（0.1°C，0=未校准） */
  /* 双字 5 */
  uint8_t  iron_r_x10;   /* 烙铁头基准电阻 0.1Ω（1.0~7.0 → 10~70，默认 25=2.5Ω） */
  uint8_t  reserved;     /* 保留 */
  uint16_t crc;          /* 前 38 字节累加和 */
} params_t;              /* 必须为 40 字节：双字×5 */

void Param_Defaults(params_t *p);
void Param_Load(params_t *p);            /* 无有效记录时返回默认值 */
void Param_Save(const params_t *p);      /* 追加写，满页则擦除重写 */

#endif /* _PARAM_STORE_H */
