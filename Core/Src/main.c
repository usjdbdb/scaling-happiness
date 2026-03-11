/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "comp.h"
#include "dac.h"
#include "dma.h"
#include "fdcan.h"
#include "opamp.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "VF.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 三相电流采样链路参数：运放增益与采样电阻(5mΩ)用于 ADC 码到电流(A) 的换算
#define OPAMP_FB_GAIN 7.333333f
#define ADC_CURRENT_LSB_A (3.3f / 4096.0f / OPAMP_FB_GAIN / 0.005f) // ADC 码到电流的换算系数，值: 0.02197
// 三相电流初始零偏(上电后会在回调中再做动态平均校准)
#define ADC_PHASE_A_OFFSET 0x07EFu
#define ADC_PHASE_B_OFFSET 0x07F5u
#define ADC_PHASE_C_OFFSET 0x07E8u
// DAC 比较器阈值(12bit 右对齐)，作为过流比较基准
#define DAC3_THRESHOLD_12B 3000
// ADC 电压换算参数
#define ADC_VREF_V 3.3f
#define ADC_FULL_SCALE 4096.0f
#define VDC_DIVIDER_GAIN 26.0f // VDC分压比：78k/3k = 26
// 上电后用于零偏标定的注入采样点数
#define CURRENT_OFFSET_CALIB_SAMPLES 2000u
#define DAC1_SINE_TABLE_SIZE 64u
#define VOFA_CHANNEL_COUNT 7u
#define VF_INIT_UD_V 0.0f
#define VF_INIT_UQ_V 3.0f
#define VF_INIT_FREQ_HZ 5.0f
#define VF_INIT_VBUS_V 24.0f
#define VF_VBUS_MIN_V 1.0f
#define PWM_HALF_PERIOD_COUNT 8000.0f
#define PWM_MAX_COMPARE_COUNT 7999u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define HAL_CHECK_OK(x) \
  do                    \
  {                     \
    if ((x) != HAL_OK)  \
    {                   \
      Error_Handler();  \
    }                   \
  } while (0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// USART3 DMA 发送句柄，由 usart.c 提供，这里用于判断 VOFA 串口 DMA 是否空闲。
extern DMA_HandleTypeDef hdma_usart3_tx;
// 预留的按键1调试字符串，保留原工程变量以兼容后续串口打印调试。
uint8_t DataB1[32] = "LED1 Toggle\r\n";
// 预留的按键2调试字符串，当前主流程未直接使用。
uint8_t DataB2[32] = "LED2 Toggle\r\n";
// 预留的按键3调试字符串，当前主流程未直接使用。
uint8_t DataB3[32] = "LED1 and LED2 Open\r\n";

#define RXBUFFERSIZE 256
// USART3 接收缓存区，按字节累积接收到的命令或调试数据。
char RxBuffer[RXBUFFERSIZE];
// USART3 中断单字节接收暂存变量，每次接收完成后写入 RxBuffer。
uint8_t aRxBuffer;
// 当前已经写入 RxBuffer 的字节数，用于接收缓存管理。
uint8_t Uart1_Rx_Cnt = 0;

// VOFA 浮点数据发送缓冲区，依次存放要上传的实时监测量。
float temp[VOFA_CHANNEL_COUNT];
// VOFA FireWater 原始字节帧缓冲区，前半段是 float 数据，尾部是协议帧尾。
uint8_t tempData[VOFA_CHANNEL_COUNT * sizeof(float) + 4u] = {0};
// A 相电流采样的注入 ADC 原始码值，来自 ADC1 的注入 rank1。
volatile uint16_t raw_phase_a = 0;
// B 相电流采样的注入 ADC 原始码值，来自 ADC2 的注入 rank1。
volatile uint16_t raw_phase_b = 0;
// C 相电流采样的注入 ADC 原始码值，来自 ADC1 的注入 rank2。
volatile uint16_t raw_phase_c = 0;
// A 相电流采样零偏，启动初期通过平均值动态校准。
volatile float phase_offset_a = (float)ADC_PHASE_A_OFFSET;
// B 相电流采样零偏，启动初期通过平均值动态校准。
volatile float phase_offset_b = (float)ADC_PHASE_B_OFFSET;
// C 相电流采样零偏，启动初期通过平均值动态校准。
volatile float phase_offset_c = (float)ADC_PHASE_C_OFFSET;
// A 相实时电流值，单位为安培。
volatile float phase_current_a = 0.0f;
// B 相实时电流值，单位为安培。
volatile float phase_current_b = 0.0f;
// C 相实时电流值，单位为安培。
volatile float phase_current_c = 0.0f;
// 母线电压实时值，主循环周期性刷新，并作为 VF 算法输入之一。
volatile float vbus_voltage = VF_INIT_VBUS_V;
// TIM1 CCR1 的当前比较值，对应 A 相 PWM 占空比计数。
volatile uint16_t pwm_compare_a = (uint16_t)(PWM_HALF_PERIOD_COUNT / 2.0f);
// TIM1 CCR2 的当前比较值，对应 B 相 PWM 占空比计数。
volatile uint16_t pwm_compare_b = (uint16_t)(PWM_HALF_PERIOD_COUNT / 2.0f);
// TIM1 CCR3 的当前比较值，对应 C 相 PWM 占空比计数。
volatile uint16_t pwm_compare_c = (uint16_t)(PWM_HALF_PERIOD_COUNT / 2.0f);
// PWM 总开关状态标志，0 表示停止，1 表示正在输出。
volatile uint8_t pwm_output_enabled = 0u;
// 已参与零偏平均的采样点数量，用于限制校准窗口长度。
volatile uint32_t phase_offset_count = 0;
// A 相零偏校准累加和，用于计算平均零偏。
volatile uint32_t phase_offset_acc_a = 0;
// B 相零偏校准累加和，用于计算平均零偏。
volatile uint32_t phase_offset_acc_b = 0;
// C 相零偏校准累加和，用于计算平均零偏。
volatile uint32_t phase_offset_acc_c = 0;
// 标记 ADC1 的 A/C 两相注入采样结果是否已经就绪，用于和 ADC2 的 B 相结果配对。
volatile uint8_t injected_ac_ready = 0;

// DAC1 输出用的 12bit 正弦查找表，主要用于示波或调试观察模拟波形。
static const uint16_t dac1_sine_table[DAC1_SINE_TABLE_SIZE] = {
    2048, 2248, 2447, 2642, 2831, 3013, 3185, 3346,
    3495, 3630, 3750, 3853, 3939, 4007, 4056, 4085,
    4095, 4085, 4056, 4007, 3939, 3853, 3750, 3630,
    3495, 3346, 3185, 3013, 2831, 2642, 2447, 2248,
    2048, 1847, 1648, 1453, 1264, 1082, 910, 749,
    600, 465, 345, 242, 156, 88, 39, 10,
    0, 10, 39, 88, 156, 242, 345, 465,
    600, 749, 910, 1082, 1264, 1453, 1648, 1847};

// 当前 DAC1 正弦表索引，每输出一个点后递增并循环。
volatile uint16_t dac1_sine_index = 0;
// FDCAN 接收数据快照缓存，用于在主循环或调试时查看最近一帧数据。
volatile uint8_t fdcan_rx_snapshot[FDCAN1_RX_DATA_BYTES] = {0};
// 最近一次 FDCAN 接收帧的标识符。
volatile uint32_t fdcan_rx_snapshot_id = 0U;
// 最近一次 FDCAN 接收帧的数据长度。
volatile uint8_t fdcan_rx_snapshot_length = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float SampleVbusVoltage(void);                        // 通过 ADC2 的规则通道采样母线电压，并换算成实际电压值返回
static uint16_t ClampPwmCompare(float compare_value);        // 根据输入的比较值计算 CCR 寄存器的写入值，并做硬限幅保护
static void UpdatePwmCompareRegisters(void);                 // 把全局变量中的比较值写入 TIM1 的 CCR 寄存器，更新 PWM 输出
static HAL_StatusTypeDef SetMotorPwmOutputs(uint8_t enable); // 启动或停止三相桥的 PWM 输出，enable=0 关闭输出，enable!=0 启动输出

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void DAC1_OutputNextSineSample(void)
{
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac1_sine_table[dac1_sine_index]);
  dac1_sine_index++;
  if (dac1_sine_index >= DAC1_SINE_TABLE_SIZE)
  {
    dac1_sine_index = 0;
  }
}

static float SampleVbusVoltage(void)
{
  // 默认保留上一次有效母线电压，避免本次规则采样失败时把控制输入写成异常值。
  float sampled_vbus = vbus_voltage;

  // ADC2 规则通道当前配置为母线电压采样通道，这里在主循环中轮询刷新。
  if (HAL_ADC_Start(&hadc2) == HAL_OK)
  {
    if (HAL_ADC_PollForConversion(&hadc2, 2) == HAL_OK)
    {
      // ADC 结果先换算到引脚电压，再乘以分压比恢复实际母线电压。
      sampled_vbus = (float)HAL_ADC_GetValue(&hadc2) * ADC_VREF_V / ADC_FULL_SCALE * VDC_DIVIDER_GAIN;
    }
    // 规则通道是单次转换模式，读取结束后主动停止，便于下次重新触发。
    (void)HAL_ADC_Stop(&hadc2);
  }

  return sampled_vbus;
}

static uint16_t ClampPwmCompare(float compare_value)
{
  // VF 输出理论上应落在 PWM 计数范围内，这里再做一次硬限幅，避免越界写 CCR。
  if (compare_value <= 0.0f)
  {
    return 0u;
  }

  if (compare_value >= (float)PWM_MAX_COMPARE_COUNT)
  {
    return PWM_MAX_COMPARE_COUNT;
  }

  return (uint16_t)compare_value;
}

static void UpdatePwmCompareRegisters(void)
{
  // Simulink 生成的 tABC 为三相比较值，先缓存到全局变量，便于 VOFA 同步上传显示。
  pwm_compare_a = ClampPwmCompare(rtY.tABC[0]);
  pwm_compare_b = ClampPwmCompare(rtY.tABC[1]);
  pwm_compare_c = ClampPwmCompare(rtY.tABC[2]);

  // 直接把三相比较值写入 TIM1 的 CCR1~CCR3，更新三相桥的占空比。
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_compare_a);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pwm_compare_b);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pwm_compare_c);
}

static HAL_StatusTypeDef SetMotorPwmOutputs(uint8_t enable)
{
  HAL_StatusTypeDef status = HAL_OK;

  if (enable != 0u)
  {
    // 启动顺序为三路主输出、三路互补输出、最后启动 CH4 触发 ADC 注入采样。
    // 这样可以确保功率级开始工作时，采样触发链路也同步进入运行状态。
    status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    if (status != HAL_OK)
    {
      return status;
    }
  }
  else
  {
    // 停止时先关掉 CH4 触发，避免 PWM 已关断而 ADC 仍继续按定时器事件采样。
    // 随后依次关闭互补输出和主输出，保证停机顺序清晰可控。
    status = HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_4);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    if (status != HAL_OK)
    {
      return status;
    }
    status = HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    if (status != HAL_OK)
    {
      return status;
    }
  }

  pwm_output_enabled = enable;
  return HAL_OK;
}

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
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_TIM1_Init();
  MX_COMP1_Init();
  MX_DAC3_Init();
  MX_DAC1_Init();
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
  // 启动三路电流采样运放
  HAL_OPAMP_Start(&hopamp1);
  HAL_OPAMP_Start(&hopamp2);
  HAL_OPAMP_Start(&hopamp3);
  // 配置并启动 DAC3_CH1，提供比较器负端阈值电压
  HAL_CHECK_OK(HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_1, DAC_ALIGN_12B_R, DAC3_THRESHOLD_12B));
  HAL_CHECK_OK(HAL_DAC_Start(&hdac3, DAC_CHANNEL_1));
  // Start DAC1 CH1 output with the first sine sample.
  HAL_CHECK_OK(HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac1_sine_table[0]));
  HAL_CHECK_OK(HAL_DAC_Start(&hdac1, DAC_CHANNEL_1));
  // 启动比较器: 正端为采样信号，负端为 DAC 阈值，用于硬件保护链路
  HAL_CHECK_OK(HAL_COMP_Start(&hcomp1));
  // 配置 FDCAN 收发参数并开启接收中断
  FDCAN1_UserConfig();
  HAL_CHECK_OK(HAL_FDCAN_Start(&hfdcan1));
  HAL_CHECK_OK(HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0));
  // 开启串口接收中断(保留原工程串口接收能力)
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&aRxBuffer, 1);
  // ADC 校准，提高采样一致性
  HAL_CHECK_OK(HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED));
  HAL_CHECK_OK(HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED));
  // 配置 VF 算法初始输入，并先计算一次中心对齐占空比。
  // 这样在真正启动 PWM 前，CCR 中已经有一组有效的初值，不会以上电随机值输出。
  VF_initialize();
  rtU.ud = VF_INIT_UD_V;
  rtU.uq = VF_INIT_UQ_V;
  rtU.Freq = VF_INIT_FREQ_HZ;
  rtU.v_bus = VF_INIT_VBUS_V;
  VF_step();
  UpdatePwmCompareRegisters();
  // 先打开注入采样中断，PWM 输出由按键3统一控制启停。
  // ADC 注入组由 TIM1_CH4 触发，只有在按键启动 PWM 后才会进入实时控制闭环。
  HAL_CHECK_OK(HAL_ADCEx_InjectedStart_IT(&hadc1));
  HAL_CHECK_OK(HAL_ADCEx_InjectedStart_IT(&hadc2));
  // VOFA FireWater 帧尾
  tempData[sizeof(temp) + 0] = 0x00;
  tempData[sizeof(temp) + 1] = 0x00;
  tempData[sizeof(temp) + 2] = 0x80;
  tempData[sizeof(temp) + 3] = 0x7F;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 主循环只负责慢速量更新：实时刷新母线电压，供中断中的 VF 算法使用。
    // 真正的电流采样、VF 运算、CCR 更新都在 ADC 注入回调里完成。
    vbus_voltage = SampleVbusVoltage();
    // 对母线电压设置最小保护值，避免极低电压时 SVPWM 除以 v_bus 导致异常放大。
    rtU.v_bus = (vbus_voltage > VF_VBUS_MIN_V) ? vbus_voltage : VF_VBUS_MIN_V;
  }
  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage
   */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);
  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV3;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the peripherals clocks
   */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART3 | RCC_PERIPHCLK_ADC12 | RCC_PERIPHCLK_FDCAN;
  PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_SYSCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
//{
//   /* Prevent unused argument(s) compilation warning */
//   UNUSED(GPIO_Pin);
//	if(Button1_Pin == GPIO_Pin)
//	{
//		HAL_GPIO_TogglePin(LED1_GPIO_Port,LED1_Pin);
//		printf("LED1 Toggle\r\n");
//	}
//	if(Button2_Pin == GPIO_Pin)
//	{
//		HAL_GPIO_TogglePin(LED2_GPIO_Port,LED2_Pin);
//		printf("LED2 Toggle\r\n");
//	}
//	if(Button3_Pin == GPIO_Pin)
//	{
//		HAL_GPIO_WritePin(LED1_GPIO_Port,LED1_Pin,GPIO_PIN_RESET);
//		HAL_GPIO_WritePin(LED2_GPIO_Port,LED2_Pin,GPIO_PIN_RESET);
//		printf("LED1 and LED2 Open\r\n");
//	}
//   /* NOTE: This function should not be modified, when the callback is needed,
//            the HAL_GPIO_EXTI_Callback could be implemented in the user file
//    */
// }

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == Button3_Pin)
  {
    // 按键3作为电机运行/暂停切换键，每次按下都翻转当前 PWM 输出状态。
    if (SetMotorPwmOutputs((uint8_t)(pwm_output_enabled == 0u)) != HAL_OK)
    {
      Error_Handler();
    }
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  UNUSED(huart);
  if (Uart1_Rx_Cnt >= 255)
  {
    Uart1_Rx_Cnt = 0;
    memset(RxBuffer, 0x00, sizeof(RxBuffer));
    HAL_UART_Transmit(&huart3, (uint8_t *)"????", 10, 0xFFFF);
  }
  else
  {
    RxBuffer[Uart1_Rx_Cnt++] = aRxBuffer;
  }
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&aRxBuffer, 1);
}

int fputc(int ch, FILE *f)
{
  while ((USART3->ISR & 0X40) == 0)
  {
  }
  USART3->TDR = (uint8_t)ch;
  return ch;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    // ADC1 注入组依次采两路，对应 A 相和 C 相电流采样原始值。
    raw_phase_a = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    raw_phase_c = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
    // 标记 AC 两相数据已就绪，等待 ADC2 的 B 相结果后统一计算，避免跨周期错配。
    injected_ac_ready = 1;
  }
  else if (hadc->Instance == ADC2)
  {
    // ADC2 注入组只采一路 B 相电流。
    raw_phase_b = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);

    if (injected_ac_ready == 0u)
    {
      // 如果 ADC1 本周期结果还没到，直接退出，防止拿到不完整的三相数据做控制。
      return;
    }
    injected_ac_ready = 0;

    if (phase_offset_count < CURRENT_OFFSET_CALIB_SAMPLES)
    {
      // 上电初期先累积一段时间的零电流偏置，用运行中的平均值修正三相采样零漂。
      phase_offset_acc_a += raw_phase_a;
      phase_offset_acc_b += raw_phase_b;
      phase_offset_acc_c += raw_phase_c;
      phase_offset_count++;
      phase_offset_a = (float)phase_offset_acc_a / (float)phase_offset_count;
      phase_offset_b = (float)phase_offset_acc_b / (float)phase_offset_count;
      phase_offset_c = (float)phase_offset_acc_c / (float)phase_offset_count;
    }

    // 扣除零偏后按采样链路参数换算成实际相电流，单位为安培。
    phase_current_a = ((float)raw_phase_a - phase_offset_a) * ADC_CURRENT_LSB_A;
    phase_current_b = ((float)raw_phase_b - phase_offset_b) * ADC_CURRENT_LSB_A;
    phase_current_c = ((float)raw_phase_c - phase_offset_c) * ADC_CURRENT_LSB_A;

    // 在注入采样中断中执行 VF 算法，保证控制运算和 PWM 更新与采样时刻对齐。
    VF_step();
    UpdatePwmCompareRegisters();

    // 打包上传到 VOFA 的数据顺序为：母线电压、三相电流、三相 PWM 计数值。
    temp[0] = vbus_voltage;
    temp[1] = phase_current_a;
    temp[2] = phase_current_b;
    temp[3] = phase_current_c;
    temp[4] = (float)pwm_compare_a;
    temp[5] = (float)pwm_compare_b;
    temp[6] = (float)pwm_compare_c;
    DAC1_OutputNextSineSample();

    // FireWater 协议前半段是连续 float 数据区，帧尾已在初始化阶段预先写好。
    memcpy(tempData, (uint8_t *)&temp, sizeof(temp));

    if (HAL_DMA_GetState(&hdma_usart3_tx) == HAL_DMA_STATE_READY)
    {
      // DMA 空闲时才发新一帧，避免上一次串口发送尚未完成时覆盖缓存内容。
      HAL_UART_Transmit_DMA(&huart3, (uint8_t *)tempData, sizeof(tempData));
    }
  }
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
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
