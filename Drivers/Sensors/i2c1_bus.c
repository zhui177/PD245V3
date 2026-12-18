/*
 * i2c1_bus.c - I2C1 总线初始化
 * PB6 = I2C1_SCL, PB9 = I2C1_SDA（AF4 开漏，板上外部 3.3V 上拉）
 * 100kHz 标准模式：PCLK1 80MHz，TIMINGR = 0x76582F00
 *   PRESC=7(100ns tick) SCLDEL=6 SDADEL=3 SCLH=40 SCLL=47
 *   t_low=4.8us t_high=4.1us（满足 100kHz 规格，SCL 实际约 112kHz）
 */
#include "i2c1_bus.h"

I2C_HandleTypeDef hi2c1;

void I2C1_AppInit(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();

  g.Pin = GPIO_PIN_6 | GPIO_PIN_9;
  g.Mode = GPIO_MODE_AF_OD;
  g.Pull = GPIO_NOPULL;                    /* 外部已有 3.3V 上拉 */
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &g);

  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x76582F00;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}
