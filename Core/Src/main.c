/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : PD245V3 电烙铁主程序（STM32L431CCT6 真机版）
  *                   功能：温控 / PD 诱骗 / 静止休眠 / 姿态旋转 / 参数掉电保存
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "spi.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "GC9D01.h"
#include "i2c1_bus.h"
#include "husb238.h"
#include "sc7a20.h"
#include "param_store.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ============================== 参数配置区 ============================== */
/* 传感换算（均与原厂固件标定对齐） */
/* 电压：PB1 前端为 200k/10k 电阻分压（比 21:1），无缓冲直连 MCU。
 * 常数取自原厂固件 PD245-IronPen-V3_24-7-21_CR_FIXPD.bin 0x0800CF04
 * 处换算函数（raw×1.72/100 = 0.0172 V/count，即 21:1 分压 + 实物校准
 * 余量 1.6%）。加热时读到的是带载电压（含线损压降），会比串在电源
 * 入口的功率表读数略高。如需对齐个人仪表，按比例修改 VB_V_x10000。
 */
#define VB_V_x10000            172u    /* 每 count 电压 ×10000                 */
/* 电流：I = raw×3.3/4095/(GAIN×Rs)。BOM 为 INA199A1DCKR(50V/V)+5mΩ，
 * 与原厂固件 0x0800CED4 处换算函数常数（raw×0.322344/100）完全一致。
 */
#define INA199_GAIN_VV     50u     /* INA199 增益 V/V（A1 档）              */
#define SHUNT_MOHM         5u      /* 采样电阻 mΩ，GAIN×SHUNT 乘积 = 0.25   */

/* 温度：C245 热电偶 + AD8605 同相放大（反馈 200k/1k，G=201）。
 * 换算采用原厂固件同款分段线性表（逆向自 0x0800CE38）：
 *   断点 raw=[0,474,1115,1785,2450,2775]，对应温度 [0,100,200,300,400,450]°C
 *   （断点值取自原厂代码；表值由斜率校验反推，中高温段斜率 0.15 °C/count
 *   与旧多项式 0.1572 一致，低温段比旧多项式更准）。
 *   raw>3100 原厂返回 0（无铁判定的一部分，我们仍用 3800 饱和阈值）。 */
#define OVERTEMP_X10       4700    /* 过温保护阈值 470.0°C                  */

/* 发热芯检测：热电偶断路时 + 端经 1M 电阻上拉到 3.3V，
 * AD8605(G=201) 输出饱和接近满量程，raw > 3800 即判无铁 */
#define IRON_DETECT_ADC    3800
#define IRON_DEBOUNCE_N    3       /* 连续 3 次采样确认（约 150ms）          */

/* 控制器：照抄原厂固件 0x08009464 的 PID 结构（输出值域 0-100%，0.1% 内部精度）：
 *   err>100°C → 满开（快速升温）
 *   I += Ki×err，I 限幅 [0, PWM上限]（上限即防 windup）
 *   out = I + Kp×err - Kd×ΔT（ΔT 对测量值微分，抑制过冲）
 *   out 限幅 [0, PWM上限]
 * 原厂默认：P=10.0 %/°C，I=0.010 %/(周期·°C)，D=40.0 %/(°C/周期) */

/* 按键 */
#define KEY_DEBOUNCE_N     2u      /* 扫描 2 次(20ms) 稳定                  */
#define KEY_LONG_MS        600     /* 长按阈值                              */
#define KEY_REPEAT_DLY_MS  500     /* 按住后进入连续调节的延迟              */
#define KEY_REPEAT_MS      120     /* 连续调节间隔                          */

/* 温度/PWM 限幅 */
#define TEMP_MIN           50
#define TEMP_MAX           450
#define PWM_LIMIT_MIN      1
#define PWM_LIMIT_MAX      100

/* 加热 PWM：TIM2_CH4(PA3, AF1)，80MHz/1/3333 ≈ 24kHz。
 * 24kHz 在人耳听阈边缘之上，避免 10kHz 时电感/瓷片电容的音频啸叫。
 * 周期 3333 步，占空比分辨率 0.03%。 */
#define HEAT_PWM_PSC       0u
#define HEAT_PWM_ARR       3332u

/* 主循环节律 */
#define MAIN_PERIOD_MS     50u     /* 控制与刷屏周期                        */
#define SETTLE_OFF_MS      2u      /* 断电窗口（热电偶信号建立）            */
#define SETTLE_ON_MS       4u      /* 通电窗口（INA199 电流建立）           */

/* 参数防抖保存：修改后 10s 无再改写 Flash */
#define PARAM_SAVE_TICKS   200u    /* 50ms × 200 = 10s                      */

/* 开机软启动升压延迟：5V 稳定约 0.5s 后再升到保存挡位（10 个周期） */
#define BOOT_VOLT_DELAY    10u     /* 50ms × 10 = 0.5s                      */

/* 陀螺仪检测阈值 */
#define GYRO_MOVE_TH       80      /* 三轴差分和超过此值(mg)判定为运动      */
#define GYRO_TILT_TH       350     /* X 轴倾角超过此值(mg)判定 180° 翻转    */
#define GYRO_TILT_N        4       /* 连续 N 次同向才切换                   */

/* 界面 */
#define UI_MAIN            0u
#define UI_SETUP           1u
#define SETUP_ITEMS        12      /* PWM/VOLT/SLEEP/SLPT/ROT/KP/KI/KD/PR1-4 */
#define SETUP_ROWS         5       /* 屏幕可显示行数                        */

/* 休眠模式 */
#define SLEEP_MODE_OFF     0u
#define SLEEP_MODE_HALL    1u
#define SLEEP_MODE_MOTION  2u

/* 常用温度 */
#define PRESET_NUM         4
#define PRESET_MIN         50
#define PRESET_MAX         450

/* 运动休眠时间范围（仅 MOTION 模式生效） */
#define SLEEP_SEC_MIN      1
#define SLEEP_SEC_MAX      300

/* IWDG：LSI 约 32kHz/32/2500 ≈ 2.5s */
#define IWDG_TIMEOUT_RLR   2500u

/* ADC 通道映射：L431 上 PA5=CH10(温度) PA6=CH11(电流) PB1=CH16(电压) */
#define ADC_CH_TEMP        ADC_CHANNEL_10
#define ADC_CH_IOUT        ADC_CHANNEL_11
#define ADC_CH_VBUS        ADC_CHANNEL_16

/* 磁感应休眠：CC6201TO 全极霍尔开关 VOUT 接 PA15。
 * 推挽输出：磁铁靠近(>40Gs) VOUT=低电平 → 休眠；移开=高电平 → 唤醒。
 * PA15 复用为普通输入（上拉，防未接霍尔时悬空误判）。 */
#define HALL_GPIO_PORT     GPIOA
#define HALL_PIN           GPIO_PIN_15
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 界面与设定（按键中断改写，uint8/int16 访问原子） */
volatile uint8_t  ui_mode     = UI_MAIN;   /* 0=主界面 1=设置               */
volatile uint8_t  heater_on   = 0;         /* 加热使能（设置状态）           */
volatile int16_t  target_temp = 350;       /* 目标温度 °C                    */
volatile uint8_t  pwm_limit   = 100;       /* 最高 PWM 占空比 %              */
volatile uint8_t  volt_idx    = 5;         /* PD 诱骗挡位 0-5（5/9/12/15/18/20V）*/
volatile uint16_t sleep_sec   = 5;         /* 运动休眠 0=关                  */
volatile uint8_t  rot_mode    = 0;         /* 0=自动 1=右手(正向) 2=左手(180°)*/
volatile uint8_t  sleep_mode  = 2;         /* 休眠模式 0=OFF 1=HALL 2=MOTION */
volatile uint16_t kp_x100     = 1000;      /* P×100（10.0 %/°C，原厂默认）    */
volatile uint16_t ki_x1000    = 10;        /* I×1000（0.010 %/(周期·°C)）    */
volatile uint16_t kd_x10      = 400;       /* D×10（40.0 %/(°C/周期)）       */
volatile uint16_t preset_temp[4] = {50, 300, 350, 400}; /* 常用温度 ×4        */
volatile uint8_t  gyro_sleeping = 0;       /* 休眠标志（运动/磁感应共用）      */
volatile uint8_t  params_dirty   = 0;      /* 参数已修改待保存               */
volatile uint16_t param_save_timer = 0;    /* 防抖保存计时（周期数）         */
volatile uint8_t  setup_item  = 0;         /* 设置菜单当前项                 */
volatile uint8_t  setup_edit  = 0;         /* 设置页模式：0=浏览 1=编辑当前项  */

/* 中断置位、主循环执行的慢速动作标志 */
volatile uint8_t  volt_req_pending   = 0;  /* 请求 HUSB238 换挡              */
volatile uint8_t  setup_enter_pending = 0; /* 刚进设置：刷新 PD 能力         */
volatile uint8_t  setup_exit_pending  = 0; /* 退出设置：保存参数             */

/* 开机软启动：先稳在 5V，延迟后再升到保存挡位，避免个别充电头 5V→20V
 * 升压瞬间的浪涌触发 OCP 导致掉电重启循环 */
static uint8_t   boot_volt_armed  = 0;     /* 已请求 5V、等待升压             */
static uint16_t  boot_volt_timer  = 0;     /* 升压延迟计数（主循环周期）      */

/* 升压自愈状态机：阶梯升到目标挡位，每级校验实际协商电压，失败自动降档，
 * 避免个别充电头 20V 协商不稳导致 HUSB238 反复失联→MCU 掉电重启死循环。
 * 状态：0=空闲  1=等待升压结果  2=已稳定 */
static uint8_t   volt_boot_state = 0;      /* 0=空闲 1=校验中 2=稳定          */
static uint8_t   volt_boot_idx   = 0;      /* 正在校验的挡位                   */
static uint16_t  volt_boot_wait  = 0;      /* 升压后已等待的周期数             */
static uint8_t   volt_boot_tries = 0;      /* 本挡位重试次数（防同挡反复跳变）*/

/* 测量结果（定点数） */
static int16_t  temp_filt_x10 = 250;       /* 滤波后温度 0.1°C（25°C 初值）   */
static int32_t  pid_i_x100 = 0;            /* I 状态（%×100，原厂同款）      */
static uint16_t vbus_x10   = 0;            /* 输入电压 0.1V                 */
static uint16_t iout_x100  = 0;            /* 加热电流 0.01A                */
static uint16_t pwr_x10    = 0;            /* 功率 0.1W                     */
static uint8_t  iron_present = 0;          /* 发热芯在位                     */
static uint8_t  duty_cur     = 0;          /* 控制器当前输出占空比           */

/* 旋转状态 */
static uint8_t  rot_flip = 0;                /* 0=正向 1=180°翻转            */
static uint8_t  rot_mode_applied = 0xFF;

/* 按键扫描状态（[0]=左 [1]=右 [2]=中） */
typedef struct {
  uint8_t  stable;        /* 去抖后电平：1=按下                          */
  uint8_t  last_raw;      /* 上一次原始电平（1=按下）                    */
  uint8_t  db_cnt;        /* 去抖计数                                    */
  uint16_t hold_ms;       /* 本次按住持续时长 ms                         */
  uint8_t  long_fired;    /* 长按事件已触发                              */
  uint16_t repeat_ms;     /* 下次连续调节的相对时刻（相对按下沿）        */
} key_state_t;
static key_state_t ks[3];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void KEY_ScanTick(void);
static void Setup_Adjust(int8_t dir);
static void Save_Params(void);
static void Heater_TIM2_Init(void);
static void Heater_PWM(uint8_t duty);
static uint16_t ADC_ReadChannel(uint32_t channel);
static void Iron_Detect(uint16_t raw_t);
static int16_t Temp_RawToX10(uint16_t raw);
static uint8_t PID_Step(int16_t temp_x10, int16_t target_c, uint8_t limit,
                        int16_t dtemp_x10);
static void Control_Cycle(void);
static void Display_Main(void);
static void Display_Setup(void);
static void Display_Update(void);
static void UI_SetRotation(uint8_t flip);
static void Gyro_Task(void);
static void Hall_Task(void);
static void Hall_GPIO_Init(void);
static void HUSB238_SlowPoll(void);
static uint8_t PD_RequestLevelSafe(uint8_t idx);
static void Volt_Boot_Handle(void);
static char *u16_to_str(char *s, uint16_t v);
static int16_t Preset_Neighbour(int16_t cur, int8_t dir);
static void fmt_x10(char *s, uint16_t v);
static void fmt_x100(char *s, uint16_t v);
static void IWDG_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  {
    params_t p;

    /* 加热 PWM：TIM2_CH4 (PA3, AF1) 80M/1/3333 ≈ 24kHz */
    Heater_TIM2_Init();
    Heater_PWM(0);

    /* ADC 自校准（L4 需带 SingleEnded 参数） */
    (void)HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

    /* 背光与屏幕 */
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
    GC9D01_Init();

    /* 参数载入 */
    Param_Load(&p);
    target_temp = p.target;
    if ((target_temp < TEMP_MIN) || (target_temp > TEMP_MAX))
    {
      target_temp = 350;
    }
    pwm_limit = p.pwm_limit;
    volt_idx = p.volt_idx;
    sleep_sec = p.sleep_sec;
    rot_mode = p.rot_mode;
    sleep_mode = p.sleep_mode;
    if (sleep_mode > SLEEP_MODE_MOTION) { sleep_mode = SLEEP_MODE_MOTION; }
    if ((sleep_sec < SLEEP_SEC_MIN) || (sleep_sec > SLEEP_SEC_MAX))
    {
      sleep_sec = 5;
    }
    {
      uint8_t pi;
      for (pi = 0; pi < PRESET_NUM; pi++)
      {
        preset_temp[pi] = p.preset[pi];
        if ((preset_temp[pi] < PRESET_MIN) || (preset_temp[pi] > PRESET_MAX))
        {
          preset_temp[pi] = 350;
        }
      }
    }
    kp_x100 = p.kp_x100;
    ki_x1000 = p.ki_x1000;
    kd_x10 = p.kd_x10;
    if ((kp_x100 < 50U) || (kp_x100 > 3000U))   { kp_x100 = 1000U; }
    if ((ki_x1000 < 1U) || (ki_x1000 > 100U))   { ki_x1000 = 10U; }
    if (kd_x10 > 1000U)                         { kd_x10 = 400U; }
    params_dirty = 0;
    param_save_timer = 0;

    /* 磁感应霍尔引脚 PA15 输入（上拉，防悬空） */
    Hall_GPIO_Init();

    /* I2C 总线与外设 */
    I2C1_AppInit();
    HUSB238_Init();
    /* 开机软启动：先请求 5V 让系统在安全档完成初始化，进入主循环后
     * 延迟升到保存挡位。上电初期 HUSB238 仍在与充电头做初始 PD 协商，
     * 过早下发 20V 请求/能力查询会干扰协商，个别充电头会因此反复掉到
     * 5V 再重新协商，导致 MCU 掉电重启循环（原厂同样先 5V 后升压）。 */
    if (husb238_ok && HUSB238_Attached())
    {
      HUSB238_RequestLevel(0);             /* 先稳在 5V */
      boot_volt_armed = 1;                 /* 主循环延迟后升到目标挡位 */
      boot_volt_timer = 0;
    }
    SC7A20_Init();

    /* 看门狗：主循环卡死时复位，复位后 PWM 引脚回输入态即关断加热 */
    IWDG_Init();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t t0 = HAL_GetTick();

    IWDG->KR = 0xAAAA;                 /* 喂狗 */

    /* ---- 开机软启动升压：5V 稳定约 0.5s 后直接升到保存挡位 ---- */
    if (boot_volt_armed)
    {
      if (++boot_volt_timer >= BOOT_VOLT_DELAY)
      {
        boot_volt_armed = 0;
        boot_volt_timer = 0;
        /* 升压瞬间确保加热 PWM 关断，避免高电压建立瞬间的电流冲击 */
        Heater_PWM(0);
        /* 直接请求保存挡位。请求后进入校验状态机，电压不符则自动降档兜底。 */
        HUSB238_RefreshCaps();           /* 刷新各挡位能力缓存 */
        volt_boot_idx   = volt_idx;      /* 直接目标挡位（非阶梯） */
        volt_boot_tries = 0;
        volt_boot_state = 1;
        volt_boot_wait  = 0;
        PD_RequestLevelSafe(volt_boot_idx);
      }
    }
    else
    {
      Volt_Boot_Handle();                /* 电压校验 + 自动降档自愈 */
    }

    /* ---- 中断请求的慢速动作（I2C/Flash 不在中断里做） ---- */
    if (setup_exit_pending)
    {
      setup_exit_pending = 0;
      ui_mode = UI_MAIN;
      if (params_dirty)
      {
        Save_Params();
      }
    }
    if (setup_enter_pending)
    {
      setup_enter_pending = 0;
      HUSB238_RefreshCaps();           /* 刷新充电头各挡位能力 */
    }
    if (volt_req_pending)
    {
      volt_req_pending = 0;
      PD_RequestLevelSafe(volt_idx);   /* 带能力校验的换挡请求 */
    }

    /* 旋转模式变化：固定方向模式立即应用 */
    if (rot_mode_applied != rot_mode)
    {
      rot_mode_applied = rot_mode;
      if (rot_mode == 1U)      { UI_SetRotation(0); }
      else if (rot_mode == 2U) { UI_SetRotation(1); }
      /* AUTO 交给 Gyro_Task 按姿态决定 */
    }

    /* 参数防抖保存 */
    if (param_save_timer != 0U)
    {
      param_save_timer--;
      if (param_save_timer == 0U)
      {
        Save_Params();
      }
    }

    /* ---- 周期任务 ---- */
    Gyro_Task();                       /* 运动休眠（MOTION 模式）+ 姿态旋转 */
    Hall_Task();                       /* 磁感应休眠（HALL 模式）           */
    HUSB238_SlowPoll();                /* 充电头插拔监测（2s）              */
    Control_Cycle();                   /* 采样 + 温控（内含 PWM 窗口切换） */
    Display_Update();                  /* 界面刷新 */

    while ((HAL_GetTick() - t0) < MAIN_PERIOD_MS)
    {
      /* 空转等待剩余周期 */
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* ============================== 加热输出 ============================== */
/* TIM2_CH4 PWM 初始化：PA3 复用 AF1，24kHz，直接寄存器（不依赖 HAL TIM 模块） */
static void Heater_TIM2_Init(void)
{
  /* PA3 -> AF1 (TIM2_CH4)：MODER=AF、OTYPER=推挽、AFR=1 */
  GPIOA->MODER   = (GPIOA->MODER & ~(0x3UL << (3U * 2U))) | (0x2UL << (3U * 2U));
  GPIOA->OTYPER &= ~(0x1UL << 3U);
  GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(0x3UL << (3U * 2U))) | (0x2UL << (3U * 2U));
  GPIOA->AFR[0]  = (GPIOA->AFR[0] & ~(0xFUL << (3U * 4U))) | (0x1UL << (3U * 4U));

  /* TIM2：PSC=0 ARR=3332 -> 24kHz；CH4 PWM 模式 1，预装载使能 */
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1   = 0;
  TIM2->PSC   = HEAT_PWM_PSC;
  TIM2->ARR   = HEAT_PWM_ARR;
  TIM2->CCR4  = 0;
  TIM2->CCMR2 = (0x6UL << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
  TIM2->CCER  = TIM_CCER_CC4E;          /* 使能 CH4，高电平有效 */
  TIM2->EGR   = TIM_EGR_UG;             /* 装载 PSC/ARR */
  TIM2->CR1   = TIM_CR1_CEN;
}

/* 设置 TIM2_CH4 (PA3) 占空比 0..100%；周期 3333 步，duty=100 时 CCR>ARR 恒高 */
static void Heater_PWM(uint8_t duty)
{
  uint32_t ccr;

  if (duty > 100u)
  {
    duty = 100u;
  }
  ccr = ((uint32_t)duty * 3333U + 50U) / 100U;
  TIM2->CCR4 = ccr;
}

/* ============================== ADC ============================== */
/* 逐通道单次转换：每次只配 1 个通道、转 1 次、读 1 次，顺序不可能错位。
 * hadc1 为 ScanConvMode DISABLE / EOC 单次转换 / 软件触发，与该读法匹配。
 */
static uint16_t ADC_ReadChannel(uint32_t channel)
{
  ADC_ChannelConfTypeDef cfg = {0};
  uint16_t val = 0;

  cfg.Channel = channel;
  cfg.Rank = ADC_REGULAR_RANK_1;
  cfg.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  cfg.Offset = 0;

  (void)HAL_ADC_Stop(&hadc1);                 /* 确保停止后才能重配通道 */
  (void)HAL_ADC_ConfigChannel(&hadc1, &cfg);
  if (HAL_ADC_Start(&hadc1) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
      val = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    (void)HAL_ADC_Stop(&hadc1);
  }
  return val;
}

/* ============================== 发热芯检测 ============================== */
/* 断路时 AD8605 输出饱和到高电平，连续 IRON_DEBOUNCE_N 次采样确认切换 */
static void Iron_Detect(uint16_t raw_t)
{
  static uint8_t cnt_no = 0, cnt_yes = 0;

  if (raw_t > IRON_DETECT_ADC)
  {
    cnt_yes = 0;
    if (cnt_no < IRON_DEBOUNCE_N)
    {
      cnt_no++;
    }
    if (cnt_no >= IRON_DEBOUNCE_N)
    {
      iron_present = 0;
    }
  }
  else
  {
    cnt_no = 0;
    if (cnt_yes < IRON_DEBOUNCE_N)
    {
      cnt_yes++;
    }
    if (cnt_yes >= IRON_DEBOUNCE_N)
    {
      iron_present = 1;
    }
  }
}

/* ============================== 温度换算 ============================== */
/* ─── 方案 A（当前启用）：原厂同款分段线性表插值（逆向自 0x0800CE38）───
 *   断点 raw = [0, 474, 1115, 1785, 2450, 2775]
 *   表值 T   = [25, 100, 200, 300, 400, 450] °C（首段含 25°C 室内基准偏移；
 *   其余段值由原厂断点斜率反推，中高温段斜率 0.15 °C/count）
 *   结果 0.1°C；raw>2775 线性外推（斜率 0.154）至 500°C 截止。
 *
 * ── 切换到方案 B（二次多项式）时改两处 ──
 *   1) Temp_RawToX10() 函数体内：改为调用 Temp_RawToX10_Poly(raw)
 *   2) 无需其他改动（两函数签名/量纲一致，直接替换调用即可）
 *   方案 B 全文见下方注释块。
 */
static int16_t Temp_RawToX10(uint16_t raw)
{
  static const uint16_t tbl_x[6] = {0, 474, 1115, 1785, 2450, 2775};
  static const int16_t  tbl_t[6] = {250, 1000, 2000, 3000, 4000, 4500}; /* 0.1°C */
  int32_t x = (int32_t)raw;
  int32_t t;
  uint8_t i;

  if (raw >= 2775U)                       /* 末段：线性外推至 450°C 后截止 */
  {
    t = 4500 + (x - 2775L) * 154L / 1000L;
    if (t > 5000) { t = 5000; }
    return (int16_t)t;
  }
  for (i = 0; i < 5U; i++)
  {
    if (x < (int32_t)tbl_x[i + 1U])
    {
      t = (int32_t)tbl_t[i]
        + ((int32_t)tbl_t[i + 1U] - (int32_t)tbl_t[i]) * (x - (int32_t)tbl_x[i])
          / (int32_t)(tbl_x[i + 1U] - tbl_x[i]);
      return (int16_t)t;
    }
  }
  return 4500;
}

#if 0
/* ─── 方案 B（保留备用）：C245+AD8605(G=201) 二次多项式标定 ───
 * T = -6e-7*x^2 + 0.1572*x + 25 (°C)，定点实现结果 0.1°C。
 * 与方案 A 差异：中高温段(>450 counts)两者一致(±3°C)；低温段(<474)
 * 方案 B 读数比方案 A 高约 10~15°C（首段斜率 0.21 vs 多项式平均 0.16）。
 * 启用方法：去掉本 #if 0，并把上方 Temp_RawToX10() 函数体替换为
 *   return Temp_RawToX10_Poly(raw);
 */
static int16_t Temp_RawToX10_Poly(uint16_t raw)
{
  int32_t x = (int32_t)raw;
  int32_t t;

  t = 250 + (1572L * x) / 1000L - (6L * x * x) / 1000000L;
  if (t < 0)   { t = 0; }
  if (t > 5000) { t = 5000; }
  return (int16_t)t;
}
#endif

/* ============================== PID 控制器 ============================== */
/* ─────────────────────────────────────────────────────────────────────────
 * PID 控制器（照抄原厂 0x08009464）
 * ─────────────────────────────────────────────────────────────────────────
 * 原厂结构（输出值域 0-100%，内部 0.01% 精度）：
 *   err>100°C → 直接满开（大误差快速升温，跳过 PID 计算与 I 更新）
 *   I += Ki×err，I 限幅 [0, PWM上限]（上限即抗 windup）
 *   out = I + Kp×err - Kd×ΔT（ΔT 对测量值微分，温度升得快就扣输出）
 *   out 限幅 [0, PWM上限]，档位校验失败时输出 0
 *
 * ■ 原厂缺陷分析（反汇编逐行核对，对应用户反馈"大过冲、上去下不来"）：
 *  1) 反汇编确认原厂 PID 没有按温度分段——"分段感"来自 err>100 早退
 *     分支：满开期间 I 被冻结，err 跌破 100 的瞬间 I 恢复积分，且此后
 *     升温剩余段（err=99→0）每周期积累 Ki×err ≈ 1%，几十个周期即把
 *     I 顶到 100% 饱和。到温时刻 I 几乎必然饱和在满功率。
 *  2) I 饱和后失去调节能力，输出全靠 P/D 压制：P=10 时需要 err 低达
 *     -10°C 才能把输出压到 0 → 过冲量级 ≈ 10~15°C，正是用户观察值。
 *  3) 过冲后 I 泄放速度仅 Ki×|err| ≈ 0.3%/周期（本机 50ms 周期下
 *     1.5%/s），泄掉 100% 需 60s+，期间输出维持高位 → "上去下不来"。
 *  4) D 项用查表温度的一阶差分，斩波采样噪声与插值阶梯都被 D 放大。
 *
 * ■ 修改意见（按优先级，暂未实施）：
 *  A. 积分分离（最有效、改动最小）：|err|<10°C 才允许 I 积累。升温大
 *     误差阶段不积累 → 到温时 I 从 0 附近开始，无饱和、无 windup。
 *  B. 超温加速泄放：err<0 时 I 按 4 倍 Ki 泄放，解决"下来慢"。
 *  C. 满开期间清 I（替代原厂的 I 冻结），衔接更连续。
 *  D. D 项改用滤波后温度差分（本机 temp_filt 已低通，直接可用）。
 *  下方 #if 0 块是 A+B+C+D 的完整实现，真机确认原厂版行为后，去掉
 *  #if 0 并把调用处 PID_Step 改为 PID_Step_V2 即可启用。
 * ───────────────────────────────────────────────────────────────────────── */
static uint8_t PID_Step(int16_t temp_x10, int16_t target_c, uint8_t limit,
                        int16_t dtemp_x10)
{
  int16_t err = target_c * 10 - temp_x10;
  int32_t p, out;

  if (err > 1000)                          /* err>100°C：满开（原厂同款） */
  {
    return limit;
  }

  /* I 项（%×100）：ki_x1000 × err_x10 / 100 */
  pid_i_x100 += (int32_t)ki_x1000 * err / 100L;
  if (pid_i_x100 > (int32_t)limit * 100L)
  {
    pid_i_x100 = (int32_t)limit * 100L;
  }
  if (pid_i_x100 < 0)
  {
    pid_i_x100 = 0;
  }

  /* P 项（%×100）：kp_x100 × err_x10 / 10 */
  p = (int32_t)kp_x100 * err / 10L;

  /* out = P + I - D×ΔT（%×100） */
  out = p + pid_i_x100 - (int32_t)kd_x10 * dtemp_x10;

  out = (out + 50) / 100;
  if (out < 0)
  {
    out = 0;
  }
  if (out > (int32_t)limit)
  {
    out = limit;
  }
  return (uint8_t)out;
}

#if 0
/* ─── 改进版 PID（A+B+C+D 全套，待真机验证原厂版后启用）───
 * 启用步骤：
 *   1) 去掉本 #if 0
 *   2) Control_Cycle() 中调用处 PID_Step(...) 改为 PID_Step_V2(...)
 */
static uint8_t PID_Step_V2(int16_t temp_x10, int16_t target_c, uint8_t limit,
                           int16_t dtemp_x10)
{
  int16_t err = target_c * 10 - temp_x10;
  int32_t p, out;

  if (err > 1000)                          /* err>100°C：满开，同时清 I（C） */
  {
    pid_i_x100 = 0;
    return limit;
  }

  /* I 项：积分分离（A）+ 超温 4 倍速泄放（B） */
  if (err > -100)                          /* |err|<10°C 才积累 */
  {
    pid_i_x100 += (int32_t)ki_x1000 * err / 100L;
  }
  else if (err < 0)                        /* 超温：4 倍速泄放 */
  {
    pid_i_x100 += (int32_t)ki_x1000 * err * 4L / 100L;
  }
  if (pid_i_x100 > (int32_t)limit * 100L)
  {
    pid_i_x100 = (int32_t)limit * 100L;
  }
  if (pid_i_x100 < 0)
  {
    pid_i_x100 = 0;
  }

  /* P 项（%×100） */
  p = (int32_t)kp_x100 * err / 10L;

  /* out = P + I - D×ΔT（%×100），ΔT 已是滤波后温度差分（D） */
  out = p + pid_i_x100 - (int32_t)kd_x10 * dtemp_x10;

  out = (out + 50) / 100;
  if (out < 0)
  {
    out = 0;
  }
  if (out > (int32_t)limit)
  {
    out = limit;
  }
  return (uint8_t)out;
}
#endif

/* ============================== 周期控制 ============================== */
/* 斩波测温：温度必须在 MOS 关断窗口采，电流必须在导通窗口采。
 * 休眠（陀螺仪静止）或无铁或过温时不输出。 */
static void Control_Cycle(void)
{
  uint16_t raw_t = 0, raw_i = 0, raw_v = 0;
  int16_t temp_x10;
  int16_t dtemp_x10;
  static int16_t temp_prev_x10 = 250;
  uint32_t calc;

  /* 1. 断电窗口：读热电偶 */
  Heater_PWM(0);
  HAL_Delay(SETTLE_OFF_MS);
  raw_t = ADC_ReadChannel(ADC_CH_TEMP);

  /* 2. 发热芯在位检测 + 温度换算滤波 */
  Iron_Detect(raw_t);
  if (iron_present)
  {
    temp_x10 = Temp_RawToX10(raw_t);
    temp_filt_x10 += (temp_x10 - temp_filt_x10) / 4;   /* 一阶低通 */
  }

  /* 2.5 D 项输入：本周期滤波温度变化量（对测量值微分） */
  dtemp_x10 = temp_filt_x10 - temp_prev_x10;
  temp_prev_x10 = temp_filt_x10;

  /* 3. 控制器决策（原厂公式：P 主导、I 慢补、D 抑冲） */
  duty_cur = 0;
  if (iron_present && heater_on && !gyro_sleeping &&
      (temp_filt_x10 < OVERTEMP_X10))
  {
    duty_cur = PID_Step(temp_filt_x10, target_temp, pwm_limit, dtemp_x10);
  }
  else
  {
    pid_i_x100 = 0;                       /* 停止加热即清积分 */
  }
  Heater_PWM(duty_cur);

  /* 4. 通电窗口：读 INA199 电流（8 次平均，覆盖约 6~7 个 PWM 周期）与
   *    带载电压。未加热时电流为 0，只读空载电压 —— 两条路径都读电压。 */
  if (duty_cur > 0)
  {
    uint8_t n;
    uint32_t acc = 0;
    HAL_Delay(SETTLE_ON_MS);
    for (n = 0; n < 8; n++)
    {
      acc += ADC_ReadChannel(ADC_CH_IOUT);
    }
    raw_i = (uint16_t)(acc >> 3);
    raw_v = ADC_ReadChannel(ADC_CH_VBUS);
  }
  else
  {
    raw_i = 0;
    raw_v = ADC_ReadChannel(ADC_CH_VBUS);
  }

  /* 5. 定点换算：V = raw×0.0172（原厂标定），I = Vout/(GAIN×Rs) */
  calc = ((uint32_t)raw_v * VB_V_x10000 + 500U) / 1000U;
  vbus_x10 = (calc > 999U) ? 999U : (uint16_t)calc;

  calc = ((uint32_t)raw_i * 330000UL)
         / (4095UL * (uint32_t)INA199_GAIN_VV * (uint32_t)SHUNT_MOHM);
  iout_x100 = (calc > 999U) ? 999U : (uint16_t)calc;

  calc = ((uint32_t)vbus_x10 * (uint32_t)iout_x100) / 100UL;
  pwr_x10 = (calc > 999U) ? 999U : (uint16_t)calc;
}

/* ============================== 陀螺仪任务 ============================== */
/* 每 50ms：读 SC7A20 → 运动休眠检测 + 姿态旋转（仅 AUTO 模式）
 * 运动休眠仅在 sleep_mode==MOTION 且加热开启(HEAT)时生效；COOL/无铁不睡。
 * 姿态轴向映射当前假设屏幕长轴沿陀螺仪 X 轴；真机若左右手判定相反，
 * 交换 UI_SetRotation 参数中的 1/0 即可。
 */
static void Gyro_Task(void)
{
  static int16_t px = 0, py = 0, pz = 0;
  static uint8_t  inited = 0;
  static uint16_t still_cnt = 0;
  static uint8_t  tilt_last = 0, tilt_cnt = 0;
  int16_t x, y, z;
  int32_t d;
  uint8_t tilt;

  if (!sc7a20_ok)
  {
    gyro_sleeping = 0;
    return;
  }
  if (!SC7A20_ReadXYZ(&x, &y, &z))
  {
    return;
  }

  /* ---- 运动休眠（仅 MOTION 模式 + 加热中） ---- */
  if (!inited)
  {
    px = x;
    py = y;
    pz = z;
    inited = 1;
  }
  else
  {
    d = (int32_t)(x - px);
    if (d < 0) { d = -d; }
    {
      int32_t t = (int32_t)(y - py);
      if (t < 0) { t = -t; }
      d += t;
      t = (int32_t)(z - pz);
      if (t < 0) { t = -t; }
      d += t;
    }
    px = x;
    py = y;
    pz = z;

    /* 仅在运动休眠模式且加热开启时做静止判定，否则清静止计数并唤醒 */
    if ((sleep_mode == SLEEP_MODE_MOTION) && heater_on)
    {
      if (d > GYRO_MOVE_TH)
      {
        still_cnt = 0;
        gyro_sleeping = 0;                 /* 检测到运动立即唤醒 */
      }
      else
      {
        if (still_cnt < 0xFFFFU)
        {
          still_cnt++;
        }
        if ((sleep_sec != 0U) && (still_cnt >= (uint16_t)sleep_sec * 20U))
        {
          gyro_sleeping = 1;
        }
      }
    }
    else
    {
      still_cnt = 0;
      gyro_sleeping = 0;
    }
  }

  /* ---- 姿态旋转（仅 AUTO） ---- */
  if (rot_mode == 0U)
  {
    tilt = tilt_last;
    if (x > GYRO_TILT_TH)        { tilt = 1; }
    else if (x < -GYRO_TILT_TH)  { tilt = 2; }
    if (tilt == tilt_last)
    {
      if (tilt_cnt < GYRO_TILT_N)
      {
        tilt_cnt++;
      }
      if ((tilt_cnt >= GYRO_TILT_N) && (tilt != 0U))
      {
        UI_SetRotation((tilt == 2U) ? 1U : 0U);
        tilt_cnt = 0;
      }
    }
    else
    {
      tilt_cnt = 0;
    }
    tilt_last = tilt;
  }
}

/* ============================== 磁感应休眠任务 ============================== */
/* 每 50ms：读 CC6201TO 输出（PA15）。
 * 仅 sleep_mode==HALL 时生效：磁铁靠近 → VOUT 低电平 → 休眠；移开 → 唤醒。
 * 非 HALL 模式时清除休眠标志，不影响其它逻辑。 */
static void Hall_Task(void)
{
  if (sleep_mode == SLEEP_MODE_HALL)
  {
    /* 低电平 = 磁铁靠近（烙铁放回带磁铁底座）→ 休眠 */
    gyro_sleeping = (HAL_GPIO_ReadPin(HALL_GPIO_PORT, HALL_PIN) == GPIO_PIN_RESET) ? 1 : 0;
  }
  else if (sleep_mode == SLEEP_MODE_OFF)
  {
    gyro_sleeping = 0;
  }
  /* MOTION 模式由 Gyro_Task 负责，此处不动 gyro_sleeping */
}

/* 初始化 PA15 为普通输入（上拉，防悬空误判） */
static void Hall_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  gpio.Pin  = HALL_PIN;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(HALL_GPIO_PORT, &gpio);
}

/* ============================== HUSB238 慢速轮询 ============================== */
/* 2s 一次：芯片由 VBUS 供电，插拔充电头会离线/上线，需周期探测 */

/* 挡位请求：直接下发（与原厂一致，不预先校验能力）。
 * 请求是否成功由 Volt_Boot_Handle 读实际协商电压兜底：失配则降档。
 * 返回请求的挡位索引。 */
static uint8_t PD_RequestLevelSafe(uint8_t idx)
{
  if (idx >= HUSB238_LEVELS)
  {
    idx = HUSB238_LEVELS - 1;
  }
  HUSB238_RequestLevel(idx);
  return idx;
}

/* ============================== 升压校验自愈 ============================== */
/* 直接请求目标挡位后校验实际协商电压：达标则稳定；失联/电压不符则降档重试。
 * 降到 5V 仍失败则停在 5V 放弃。目的：个别充电头 20V 协商不稳时避免死循环。
 * 注意：正常充电头下，写 SRC_PDO 前的 245ms 就绪延时（HUSB238_RequestLevel
 * 内已实现）已能保证 20V 请求被正确响应，本校验仅为兜底。 */
static void Volt_Boot_Handle(void)
{
  static const uint8_t target_v[6] = {5, 9, 12, 15, 18, 20};
  uint8_t  actual;
  uint8_t  goal;
  uint16_t wait_ticks;

  if (volt_boot_state != 1)
  {
    return;                                /* 非校验中，不处理 */
  }

  /* 升压后给充电头留出协商/建立时间（约 600ms = 12 个 50ms 周期） */
  wait_ticks = 12u;
  if (++volt_boot_wait < wait_ticks)
  {
    return;                                /* 还在等待，暂不判据 */
  }
  volt_boot_wait = 0;

  /* 判据：芯片是否仍在线 + 是否已 attach */
  HUSB238_Poll();
  if (!husb238_ok || !HUSB238_Attached())
  {
    goto fail;                             /* 失联：升压把芯片/充电头打掉了 */
  }

  actual = HUSB238_GetVoltage();           /* 当前实际协商电压 V */
  goal   = target_v[volt_boot_idx];

  if (actual == goal)
  {
    /* 达标：稳定，同步全局挡位并立即保存，退出自愈 */
    volt_idx = volt_boot_idx;
    params_dirty = 1;
    Save_Params();
    volt_boot_state = 2;
    return;
  }

fail:
  /* 未达标或失联：尝试降一档（20V→18V→…→5V） */
  if (volt_boot_idx > 0)
  {
    volt_boot_idx--;
    volt_boot_tries = 0;
    volt_boot_wait  = 0;
    PD_RequestLevelSafe(volt_boot_idx);    /* 降档重试 */
    return;
  }

  /* 已降到 5V 仍失败：彻底放弃升压，停在 5V，避免无限重启 */
  volt_boot_tries++;
  if (volt_boot_tries <= 3u)
  {
    /* 5V 也偶发抖动时重试几次 5V */
    HUSB238_RequestLevel(0);
    return;
  }
  /* 连续失败：停止自愈，保持 5V，并立即保存降档结果 */
  volt_idx = 0;
  params_dirty = 1;
  Save_Params();
  volt_boot_state = 2;
}

static void HUSB238_SlowPoll(void)
{
  static uint8_t div = 0;
  static uint8_t prev_attach = 0;
  static uint8_t prev_synced  = 0;         /* 首次 poll 是否已同步 attach 状态 */
  uint8_t att;

  if (!husb238_ok)
  {
    if (++div < 40U)
    {
      return;
    }
    div = 0;
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x08U << 1), 1, 10) == HAL_OK)
    {
      husb238_ok = 1;
      HAL_Delay(300);                      /* 等芯片完成上电/初始协商 */
      HUSB238_Poll();
      if (HUSB238_Attached())
      {
        HUSB238_RefreshCaps();             /* 刷新能力 */
        HUSB238_RequestLevel(0);           /* 重新插拔也先稳 5V，再软启动升压 */
        boot_volt_armed = 1;
        boot_volt_timer = 0;
      }
    }
    return;
  }

  if (++div < 40U)
  {
    return;
  }
  div = 0;
  HUSB238_Poll();
  att = HUSB238_Attached();
  if (!prev_synced)
  {
    /* 首次 poll：只同步基线，不触发"重新插上"逻辑。
     * 否则上电时 prev_attach=0 而 att=1，会误判为插拔，把已升到 20V 的
     * 挡位拉回 5V 再重新升压，形成"20V↔5V"周期性振荡。 */
    prev_attach = att;
    prev_synced = 1;
  }
  else if (att && !prev_attach)
  {
    /* 重新插上：若正在升压自愈中，交回自愈状态机处理，不打断；
     * 否则刷新能力并重新软启动升压 */
    if (volt_boot_state == 1)
    {
      /* 自愈会在下次校验时发现失联/电压不符并降档，无需此处介入 */
    }
    else
    {
      HUSB238_RefreshCaps();               /* 重新插上：刷新能力 */
      HUSB238_RequestLevel(0);             /* 先稳 5V，再软启动升压 */
      boot_volt_armed = 1;
      boot_volt_timer = 0;
    }
  }
  prev_attach = att;
}

/* ============================== 屏幕旋转 ============================== */
/* flip: 0=正向(rotation 1) 1=180°(rotation 3)。驱动的帧缓冲坐标不变 */
static void UI_SetRotation(uint8_t flip)
{
  if (flip != rot_flip)
  {
    rot_flip = flip;
    GC9D01_rotation((flip != 0U) ? 3U : 1U);
  }
}

/* ============================== 数字格式化 ============================== */
/* 常用温度相邻查找：返回与 cur 相邻的常用温度。
 * dir<0 → 小于 cur 的最大常用温度（无则环绕到最大值）；
 * dir>0 → 大于 cur 的最小常用温度（无则环绕到最小值）。 */
static int16_t Preset_Neighbour(int16_t cur, int8_t dir)
{
  int16_t pick = (dir < 0) ? -1 : 0x7FFF;      /* 候选：上一个取最大/下一个取最小 */
  int16_t edge = pick;                          /* 环绕兜底：全局最大/最小 */
  uint8_t i;

  for (i = 0; i < PRESET_NUM; i++)
  {
    int16_t v = (int16_t)preset_temp[i];
    if (dir < 0)
    {
      if ((v < cur) && (v > pick)) { pick = v; }
      if (v > edge)                { edge = v; }
    }
    else
    {
      if ((v > cur) && (v < pick)) { pick = v; }
      if (v < edge)                { edge = v; }
    }
  }
  return (dir < 0) ? ((pick >= 0) ? pick : edge)
                   : ((pick != 0x7FFF) ? pick : edge);
}

static char *u16_to_str(char *s, uint16_t v)
{
  char t[6];
  uint8_t i = 0, j;

  if (v == 0U)
  {
    *s++ = '0';
    *s = 0;
    return s;
  }
  while ((v != 0U) && (i < 5U))
  {
    t[i++] = (char)('0' + (v % 10U));
    v /= 10U;
  }
  for (j = i; j > 0U; j--)
  {
    *s++ = t[j - 1U];
  }
  *s = 0;
  return s;
}

static void fmt_x10(char *s, uint16_t v)      /* 123 -> "12.3" */
{
  s = u16_to_str(s, v / 10U);
  *s++ = '.';
  *s++ = (char)('0' + (v % 10U));
  *s = 0;
}

static void fmt_x100(char *s, uint16_t v)     /* 124 -> "1.24" */
{
  uint16_t frac = v % 100U;
  s = u16_to_str(s, v / 100U);
  *s++ = '.';
  if (frac < 10U)
  {
    *s++ = '0';
  }
  (void)u16_to_str(s, frac);
}

/* ============================== 显示 ============================== */
/* 主界面（160x40 横屏三列）：
 *   左列 x=0      中间大字 x=54     右列 x=116
 *   ST:350         3 5 0  C          U 20.3V
 *   LM:100%       (16x26)           I 1.24A
 *   HEAT            ●               P 60.0W
 * 状态行显示"设置的加热状态"（HEAT/COOL/NoIron/SLP）；
 * 状态点颜色显示实际加热输出（红=正在加热 黄=开启但未输出 灰=关闭）
 */
static void Display_Main(void)
{
  char buf[16];
  uint16_t t;

  GC9D01_ClearFrameBuffer();

  /* 左列 */
  strcpy(buf, "ST:");
  u16_to_str(buf + 3, (uint16_t)target_temp);
  GC9D01_print(0, 2, RGB565(255, 255, 255), 0, 0, &Font_6x8, 1, buf);

  strcpy(buf, "LM:");
  u16_to_str(buf + 3, pwm_limit);
  strcat(buf, "%");
  GC9D01_print(0, 12, RGB565(0, 255, 255), 0, 0, &Font_6x8, 1, buf);

  /* 状态行：用户设置的加热状态 */
  if (!iron_present)
  {
    GC9D01_print(0, 22, RGB565(255, 60, 60), 0, 0, &Font_6x8, 1, "NoIron");
  }
  else if (temp_filt_x10 >= OVERTEMP_X10)
  {
    GC9D01_print(0, 22, RGB565(255, 60, 60), 0, 0, &Font_6x8, 1, "OVT!");
  }
  else if (gyro_sleeping)
  {
    GC9D01_print(0, 22, RGB565(255, 200, 0), 0, 0, &Font_6x8, 1, "SLP");
  }
  else if (heater_on)
  {
    GC9D01_print(0, 22, RGB565(255, 80, 80), 0, 0, &Font_6x8, 1, "HEAT");
  }
  else
  {
    GC9D01_print(0, 22, RGB565(80, 255, 80), 0, 0, &Font_6x8, 1, "COOL");
  }

  /* 中间：当前温度 / 错误 */
  if (iron_present)
  {
    t = (uint16_t)((temp_filt_x10 + 5) / 10);
    if (t > 999U)
    {
      t = 999U;
    }
    buf[0] = (t >= 100U) ? (char)('0' + t / 100U) : ' ';
    buf[1] = (t >= 10U)  ? (char)('0' + (t / 10U) % 10U) : ' ';
    buf[2] = (char)('0' + t % 10U);
    buf[3] = 0;
    GC9D01_print(54, 6, RGB565(255, 255, 0), 0, 0, &Font_16x26, 1, buf);
    GC9D01_print(104, 25, RGB565(255, 255, 255), 0, 0, &Font_6x8, 1, "C");

    /* 状态点（大字下方居中）：红=正在加热 黄=开启未输出 灰=关闭 */
    if (heater_on && (duty_cur > 1))
    {
      GC9D01_DrawCircleFilled(77, 36, 3, RGB565(255, 40, 40));
    }
    else if (heater_on)
    {
      GC9D01_DrawCircleFilled(77, 36, 3, RGB565(255, 200, 0));
    }
    else
    {
      GC9D01_DrawCircleFilled(77, 36, 3, RGB565(110, 110, 110));
    }
  }
  else
  {
    GC9D01_print(72, 6, RGB565(255, 40, 40), 0, 0, &Font_16x26, 1, "E");
    GC9D01_print(59, 32, RGB565(255, 40, 40), 0, 0, &Font_6x8, 1, "No Iron");
  }

  /* 右列 */
  strcpy(buf, "U ");
  if (vbus_x10 > 999U) { strcat(buf, "--"); }
  else                  { fmt_x10(buf + 2, vbus_x10); }
  strcat(buf, "V");
  GC9D01_print(116, 2, RGB565(255, 255, 255), 0, 0, &Font_6x8, 1, buf);

  strcpy(buf, "I ");
  if (iout_x100 > 999U) { strcat(buf, "--"); }
  else                   { fmt_x100(buf + 2, iout_x100); }
  strcat(buf, "A");
  GC9D01_print(116, 12, RGB565(255, 255, 255), 0, 0, &Font_6x8, 1, buf);

  strcpy(buf, "P ");
  if (pwr_x10 > 999U)  { strcat(buf, "--"); }
  else                  { fmt_x10(buf + 2, pwr_x10); }
  strcat(buf, "W");
  GC9D01_print(116, 22, RGB565(255, 255, 255), 0, 0, &Font_6x8, 1, buf);

  /* 底部元件状态栏：左=PD 诱骗芯片(HUSB238)，右=陀螺仪(SC7A20)。
   * 缺失时红色警示，一眼定位是哪颗元件没焊好/没上拉。 */
  if (husb238_ok)
  {
    GC9D01_print(0, 33, RGB565(80, 255, 80), 0, 0, &Font_6x8, 1, "PD+");
  }
  else
  {
    GC9D01_print(0, 33, RGB565(255, 60, 60), 0, 0, &Font_6x8, 1, "PD!");
  }
  if (sc7a20_ok)
  {
    GC9D01_print(134, 33, RGB565(80, 255, 80), 0, 0, &Font_6x8, 1, "GY+");
  }
  else
  {
    GC9D01_print(134, 33, RGB565(255, 60, 60), 0, 0, &Font_6x8, 1, "GY!");
  }

  GC9D01_Update();
}

/* 设置菜单值文本 */
static void Setup_ValueStr(uint8_t item, char *buf)
{
  static const uint8_t volt_v[6] = {5, 9, 12, 15, 18, 20};
  char *s;
  uint16_t ma;

  buf[0] = 0;
  switch (item)
  {
    case 0:                                /* PWM 上限 */
      u16_to_str(buf, pwm_limit);
      strcat(buf, "%");
      break;
    case 1:                                /* 诱骗挡位：电压+挡位电流 */
      if (!husb238_ok)
      {
        strcpy(buf, "NA");
        break;
      }
      s = u16_to_str(buf, volt_v[volt_idx]);
      *s++ = 'V';
      if (!HUSB238_LevelDetected(volt_idx))
      {
        *s++ = '-';
        *s++ = '-';
      }
      else
      {
        ma = HUSB238_LevelCurrentMA(volt_idx);
        /* >=1A 显示两位小数（如 3.25A），否则显示一位小数（如 0.70A） */
        if (ma >= 1000U)
        {
          uint16_t a = ma / 1000U;         /* 整数安培 */
          uint16_t frac = (ma % 1000U) / 10U;  /* 0.01A 精度 */
          *s++ = (char)('0' + a);
          *s++ = '.';
          *s++ = (char)('0' + frac / 10U);
          *s++ = (char)('0' + frac % 10U);
          *s++ = 'A';
        }
        else
        {
          *s++ = '0';
          *s++ = '.';
          *s++ = (char)('0' + ma / 100U);
          *s++ = (char)('0' + (ma / 10U) % 10U);
          *s++ = 'A';
        }
      }
      *s = 0;
      break;
    case 2:                                /* 休眠模式：OFF/HALL/MOTION */
      if (sleep_mode == SLEEP_MODE_OFF)     { strcpy(buf, "OFF"); }
      else if (sleep_mode == SLEEP_MODE_HALL) { strcpy(buf, "HALL"); }
      else                                   { strcpy(buf, "MOTION"); }
      break;
    case 3:                                /* 休眠时间（仅运动休眠）1-300s */
      s = u16_to_str(buf, sleep_sec);
      *s++ = 's';
      *s = 0;
      break;
    case 4:                                /* 屏幕方向 */
      if (rot_mode == 0U)      { strcpy(buf, "AUTO"); }
      else if (rot_mode == 1U) { strcpy(buf, "RIGHT"); }
      else                     { strcpy(buf, "LEFT"); }
      break;
    case 5:                                /* P = kp_x100/100 %/°C（0.5-30.0） */
      buf[0] = (char)('0' + (kp_x100 / 1000U) % 10U);
      buf[1] = (char)('0' + (kp_x100 / 100U) % 10U);
      buf[2] = '.';
      buf[3] = (char)('0' + (kp_x100 / 10U) % 10U);
      buf[4] = (char)('0' + kp_x100 % 10U);
      buf[5] = 0;
      break;
    case 6:                                /* I = ki_x1000/1000（0.001-0.100） */
      buf[0] = '0';
      buf[1] = '.';
      buf[2] = (char)('0' + (ki_x1000 / 100U) % 10U);
      buf[3] = (char)('0' + (ki_x1000 / 10U) % 10U);
      buf[4] = (char)('0' + ki_x1000 % 10U);
      buf[5] = 0;
      break;
    case 7:                                /* D = kd_x10/10（0-100.0） */
      buf[0] = (char)('0' + kd_x10 / 100U);
      buf[1] = (char)('0' + (kd_x10 / 10U) % 10U);
      buf[2] = '.';
      buf[3] = (char)('0' + kd_x10 % 10U);
      buf[4] = 0;
      break;
    case 8:                                /* 常用温度 1 */
    case 9:                                /* 常用温度 2 */
    case 10:                               /* 常用温度 3 */
    case 11:                               /* 常用温度 4 */
      u16_to_str(buf, preset_temp[item - 8]);
      strcat(buf, "C");
      break;
    default:
      break;
  }
}

/* 设置界面：7 项列表，5 行滚动显示。
 * 渲染：浏览选中行=白底黑字，编辑中行=黄底黑字，其余黑底白字
 * 交互：左右移光标/调值，中键长按进编辑/退出，中键短按退出编辑/退出设置
 */
static void Display_Setup(void)
{
  static const char *const names[SETUP_ITEMS] =
    {"PWM", "VOLT", "SLEEP", "SLPT", "ROT", "KP", "KI", "KD",
     "PR1", "PR2", "PR3", "PR4"};
  char buf[12];
  uint8_t first, item, r, len;
  uint16_t row_bg;

  GC9D01_ClearFrameBuffer();

  first = (setup_item <= (SETUP_ROWS - 1)) ? 0U
        : (uint8_t)(setup_item - (SETUP_ROWS - 1));

  for (r = 0; r < SETUP_ROWS; r++)
  {
    item = (uint8_t)(first + r);
    if (item >= SETUP_ITEMS)
    {
      break;
    }
    Setup_ValueStr(item, buf);
    len = (uint8_t)strlen(buf);

    if (item == setup_item)
    {
      /* 选中行：浏览=白底，编辑中=黄底；字符透明叠加（第 5 参 0） */
      row_bg = (setup_edit != 0) ? RGB565(255, 200, 0) : GC9D01_WHITE;
      GC9D01_FillRect(0, (int16_t)(r * 8), 160, 8, row_bg);
      GC9D01_print(3, (uint16_t)(r * 8), RGB565(0, 0, 0), 0, 0, &Font_6x8, 1,
                   (char *)names[item]);
      GC9D01_print((uint16_t)(154 - 6 * len), (uint16_t)(r * 8),
                   RGB565(0, 0, 0), 0, 0, &Font_6x8, 1, buf);
    }
    else
    {
      GC9D01_print(3, (uint16_t)(r * 8), RGB565(255, 255, 255), 0, 0,
                   &Font_6x8, 1, (char *)names[item]);
      GC9D01_print((uint16_t)(154 - 6 * len), (uint16_t)(r * 8),
                   RGB565(255, 255, 255), 0, 0, &Font_6x8, 1, buf);
    }
  }

  GC9D01_Update();
}

static void Display_Update(void)
{
  if (ui_mode == UI_SETUP)
  {
    Display_Setup();
  }
  else
  {
    Display_Main();
  }
}

/* ============================== 参数保存 ============================== */
/* 打包当前 volatile 参数写入 Flash（主循环上下文调用） */
static void Save_Params(void)
{
  params_t p;

  p.magic = 0xA8U;   /* 会被 Param_Save 内 PARAM_MAGIC 覆盖，此处占位一致 */
  p.target = (uint16_t)target_temp;
  p.pwm_limit = pwm_limit;
  p.volt_idx = volt_idx;
  p.sleep_sec = sleep_sec;
  p.rot_mode = rot_mode;
  p.sleep_mode = sleep_mode;
  p.spare0 = 0;
  p.kp_x100 = kp_x100;
  p.ki_x1000 = ki_x1000;
  p.kd_x10 = kd_x10;
  p.preset[0] = preset_temp[0];
  p.preset[1] = preset_temp[1];
  p.preset[2] = preset_temp[2];
  p.preset[3] = preset_temp[3];
  p.crc = 0;
  Param_Save(&p);
  params_dirty = 0;
}

/* ============================== 按键 ============================== */
/* 在 SysTick(1ms) 中调用；10ms 分频扫描
 * 主界面：左/右 ±5 目标温度（按住连续）；中短=开关加热；中长=进设置
 *         （进设置自动停止加热）
 * 设置页：浏览态 左/右=移光标（按住连续），中长=进入编辑当前项，
 *         中短=退出设置返回主界面（保存）；
 *         编辑态 左/右=调当前项值（按住连续），中短=保存该项退出编辑，
 *         中长=退出设置（保存）。
 * 事件处理只改内存变量（uint8/int16 原子），I2C/Flash 动作由主循环执行
 */
void KEY_ScanTick(void)
{
  static const uint16_t key_pins[3] = {SW_LEFT_Pin, SW_RIGHT_Pin, SW_CENTRE_Pin};
  static GPIO_TypeDef *const key_ports[3] = {SW_LEFT_GPIO_Port, SW_RIGHT_GPIO_Port, SW_CENTRE_GPIO_Port};
  uint8_t i;
  uint8_t raw;
  uint8_t pressed[3];
  uint8_t released[3];
  uint8_t long_evt[3];
  uint8_t repeat_evt[3];

  /* 10ms 分频 */
  {
    static uint8_t div = 0;
    div++;
    if (div < 10u)
    {
      return;
    }
    div = 0;
  }

  for (i = 0; i < 3; i++)
  {
    pressed[i] = 0;
    released[i] = 0;
    long_evt[i] = 0;
    repeat_evt[i] = 0;

    raw = (HAL_GPIO_ReadPin(key_ports[i], key_pins[i]) == GPIO_PIN_RESET) ? 1 : 0;

    /* 去抖 */
    if (raw != ks[i].last_raw)
    {
      ks[i].last_raw = raw;
      ks[i].db_cnt = 0;
    }
    else if (ks[i].db_cnt < KEY_DEBOUNCE_N)
    {
      ks[i].db_cnt++;
    }

    if (ks[i].db_cnt >= KEY_DEBOUNCE_N)
    {
      if ((raw != 0) && (ks[i].stable == 0))
      {
        ks[i].stable = 1;                 /* 按下沿 */
        ks[i].hold_ms = 0;
        ks[i].long_fired = 0;
        ks[i].repeat_ms = KEY_REPEAT_DLY_MS;
        pressed[i] = 1;
      }
      else if ((raw == 0) && (ks[i].stable != 0))
      {
        ks[i].stable = 0;                 /* 松开沿 */
        released[i] = 1;
      }
    }

    if (ks[i].stable != 0)
    {
      if (ks[i].hold_ms < 0xFFFF)
      {
        ks[i].hold_ms += 10u;
      }
      if ((ks[i].long_fired == 0) && (ks[i].hold_ms >= KEY_LONG_MS))
      {
        ks[i].long_fired = 1;
        long_evt[i] = 1;
      }
      if ((ks[i].long_fired != 0) && (ks[i].hold_ms >= ks[i].repeat_ms))
      {
        ks[i].repeat_ms += KEY_REPEAT_MS;
        repeat_evt[i] = 1;
      }
    }
  }

  /* ---- 事件分发 ---- */
  if (ui_mode == UI_MAIN)
  {
    /* 常用温度组合键：中键按住期间，左/右键按下 → 切上一个/下一个常用温度。
     * 触发后用 combo_used 抑制中键松开的"开关加热"动作，并进入 combo_cool
     * 冷却期，覆盖中键短暂松开（手抖）后重新按下的场景，避免误触开关加热。 */
    static uint8_t combo_used = 0;
    static uint8_t combo_cool = 0;        /* 组合键结束后的冷却计数（10ms 单位） */
    uint8_t centre_held = ks[2].stable;   /* 中键当前是否按住（未长按） */

    /* 组合键冷却期递减；期间中键的单击不触发开关加热 */
    if (combo_cool)
    {
      combo_cool--;
    }

    if (centre_held && (pressed[0] || repeat_evt[0]))
    {
      target_temp = Preset_Neighbour(target_temp, -1);  /* 上一个常用温度 */
      combo_used = 1;
      params_dirty = 1;
      param_save_timer = 2;              /* 切预设是离散动作，立即保存（约100ms），
                                          * 避免切完即断电丢失目标温度、下次误加热 */
    }
    else if (centre_held && (pressed[1] || repeat_evt[1]))
    {
      target_temp = Preset_Neighbour(target_temp, +1);  /* 下一个常用温度 */
      combo_used = 1;
      params_dirty = 1;
      param_save_timer = 2;              /* 同上：立即保存 */
    }
    else
    {
      /* 左右键：调目标温度（无组合时） */
      if (pressed[0] || repeat_evt[0])
      {
        int16_t v = target_temp - 5;
        if (v < TEMP_MIN) { v = TEMP_MIN; }
        target_temp = v;
        params_dirty = 1;
        param_save_timer = PARAM_SAVE_TICKS;
      }
      if (pressed[1] || repeat_evt[1])
      {
        int16_t v = target_temp + 5;
        if (v > TEMP_MAX) { v = TEMP_MAX; }
        target_temp = v;
        params_dirty = 1;
        param_save_timer = PARAM_SAVE_TICKS;
      }
    }

    /* 中键长按：进设置（自动停止加热） */
    if (long_evt[2])
    {
      ui_mode = UI_SETUP;
      setup_item = 0;
      setup_edit = 0;
      heater_on = 0;
      TIM2->CCR4 = 0;                    /* 立即关断 */
      pid_i_x100 = 0;
      setup_enter_pending = 1;
      combo_used = 0;
      combo_cool = 0;
    }
    /* 中键短按：开关加热（组合键触发时跳过） */
    if (released[2] && (ks[2].long_fired == 0))
    {
      if (combo_used)
      {
        combo_used = 0;                   /* 组合键结束，吞掉本次开关动作 */
        combo_cool = 20;                  /* 进入 200ms 冷却，防中键抖动误触 */
      }
      else if (combo_cool == 0)
      {
        heater_on = (heater_on != 0) ? 0 : 1;
        if (heater_on == 0)
        {
          TIM2->CCR4 = 0;                /* 立即关断，不等下一控制周期 */
        }
      }
    }
  }
  else if (setup_edit == 0)
  {
    /* ---- 设置·浏览态 ---- */
    if (pressed[0] || repeat_evt[0])
    {
      setup_item = (uint8_t)((setup_item + SETUP_ITEMS - 1) % SETUP_ITEMS);
    }
    if (pressed[1] || repeat_evt[1])
    {
      setup_item = (uint8_t)((setup_item + 1) % SETUP_ITEMS);
    }
    /* 中键长按：进入编辑当前项 */
    if (long_evt[2])
    {
      setup_edit = 1;
    }
    /* 中键短按：退出设置返回主界面 */
    else if (released[2] && (ks[2].long_fired == 0))
    {
      setup_exit_pending = 1;
    }
  }
  else
  {
    /* ---- 设置·编辑态 ---- */
    if (pressed[0] || repeat_evt[0]) { Setup_Adjust(-1); }
    if (pressed[1] || repeat_evt[1]) { Setup_Adjust(+1); }
    /* 中键长按：退出设置（保存） */
    if (long_evt[2])
    {
      setup_edit = 0;
      setup_exit_pending = 1;
    }
    /* 中键短按：保存当前项，退出编辑 */
    else if (released[2] && (ks[2].long_fired == 0))
    {
      setup_edit = 0;
    }
  }
}

/* 设置项调值（中断上下文：只改内存变量，I2C 请求交主循环） */
static void Setup_Adjust(int8_t dir)
{
  int16_t v;

  switch (setup_item)
  {
    case 0:                                /* PWM 上限 10-100，步进 1 */
      v = (int16_t)pwm_limit + (int16_t)dir;
      if (v < PWM_LIMIT_MIN) { v = PWM_LIMIT_MIN; }
      if (v > PWM_LIMIT_MAX) { v = PWM_LIMIT_MAX; }
      pwm_limit = (uint8_t)v;
      break;
    case 1:                                /* 诱骗挡位 0-5，步进 1 */
      v = (int16_t)volt_idx + (int16_t)dir;
      if (v < 0) { v = 5; }
      if (v > 5) { v = 0; }
      volt_idx = (uint8_t)v;
      volt_req_pending = 1;                /* 主循环下发请求 */
      break;
    case 2:                                /* 休眠模式 OFF→HALL→MOTION 循环 */
      v = (int16_t)sleep_mode + (int16_t)dir;
      if (v < (int16_t)SLEEP_MODE_OFF)     { v = (int16_t)SLEEP_MODE_MOTION; }
      if (v > (int16_t)SLEEP_MODE_MOTION)  { v = (int16_t)SLEEP_MODE_OFF; }
      sleep_mode = (uint8_t)v;
      break;
    case 3:                                /* 运动休眠时间 1-300s，步进 1 */
      v = (int16_t)sleep_sec + (int16_t)dir;
      if (v < SLEEP_SEC_MIN) { v = SLEEP_SEC_MAX; }
      if (v > SLEEP_SEC_MAX) { v = SLEEP_SEC_MIN; }
      sleep_sec = (uint16_t)v;
      break;
    case 4:                                /* 方向：AUTO→RIGHT→LEFT 循环 */
      v = (int16_t)rot_mode + (int16_t)dir;
      if (v < 0) { v = 2; }
      if (v > 2) { v = 0; }
      rot_mode = (uint8_t)v;
      break;
    case 5:                                /* P×100：50-3000，步进 50（0.50） */
      v = (int16_t)kp_x100 + (int16_t)dir * 50;
      if (v < 50)   { v = 50; }
      if (v > 3000) { v = 3000; }
      kp_x100 = (uint16_t)v;
      break;
    case 6:                                /* I×1000：1-100，步进 1（0.001） */
      v = (int16_t)ki_x1000 + (int16_t)dir;
      if (v < 1)   { v = 1; }
      if (v > 100) { v = 100; }
      ki_x1000 = (uint16_t)v;
      break;
    case 7:                                /* D×10：0-1000，步进 50（5.0） */
      v = (int16_t)kd_x10 + (int16_t)dir * 50;
      if (v < 0)    { v = 0; }
      if (v > 1000) { v = 1000; }
      kd_x10 = (uint16_t)v;
      break;
    case 8:                                /* 常用温度 1：50-450，步进 5 */
    case 9:                                /* 常用温度 2 */
    case 10:                               /* 常用温度 3 */
    case 11:                               /* 常用温度 4 */
      v = (int16_t)preset_temp[setup_item - 8] + (int16_t)dir * 5;
      if (v < PRESET_MIN) { v = PRESET_MIN; }
      if (v > PRESET_MAX) { v = PRESET_MAX; }
      preset_temp[setup_item - 8] = (uint16_t)v;
      break;
    default:
      return;
  }
  params_dirty = 1;
  param_save_timer = PARAM_SAVE_TICKS;   /* 修改后 10s 无再改自动保存 */
}

/* ============================== 看门狗 ============================== */
/* 直接寄存器方式，不依赖 HAL IWDG 模块；调试暂停时冻结计数 */
static void IWDG_Init(void)
{
  DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;   /* L4 的冻结位 */

  IWDG->KR = 0xCCCC;                        /* 启动 */
  IWDG->KR = 0x5555;                        /* 允许写入 PR/RLR */
  IWDG->PR = 3;                             /* LSI/32 */
  IWDG->RLR = IWDG_TIMEOUT_RLR;
  while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0)
  {
    /* 等待 PR/RLR 装载完成 */
  }
  IWDG->KR = 0xAAAA;                        /* 立即重载并开始计时 */
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  TIM2->CCR4 = 0;                           /* 关断加热输出 */
  while (1)
  {
    uint32_t i;
    HAL_GPIO_TogglePin(LCD_BL_GPIO_Port, LCD_BL_Pin);
    for (i = 0; i < 3000000UL; i++)
    {
      __NOP();
    }
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error occurred line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
