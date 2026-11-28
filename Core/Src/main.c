/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>

#include "key.h"
#include "led.h"

#include "msg.h"
#include "str_format.h"

#include "tb6612.h"
#include "speed_measurer.h"

#include "pid.h"
#include "hc_sr04.h"
#include "pw_measurer.h"

#include "mpu6050.h"
#include "mpu6050_dmp.h"

#include "i2c_soft.h"

#include "oled.h"

#include "mpu6050_dmp.h"
#include "mpu6050.h"

#include "tcs3472.h"

#include "car_control.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

#include "user_defines.h"

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

//各硬件操作句柄

extern unsigned char std_ascii[];//字模

char msgt[MSGT_SIZE] = { 0 };

LedSetting user_led,left_led,right_led;
KeySetting key;

HC_SR04Setting hc;//超声波发生模�????????
PWMeasurer pw;//脉宽测量句柄

//电机与转�??
TB6612Setting left_motor,right_motor;
SpeedMeasurer speed_left,speed_right;

MsgTransmitter mt;

PIDHandler motor_pid,motor_pid_s,rotate_pid;

I2CSoftSetting i2c_soft;

OLEDSetting oled;
OLED_FontSetting std_ascii_font = {
  .n_char = 95,
  .first_char = ' ',
  .col_per_char = 8,
  .page_per_char = 2,
  .table = std_ascii,
};

MPU6050Setting mpu;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

// 基础数学与物理量换算
// float TickToDistance(uint32_t tick);
static inline float UToVoltage(uint16_t ui);
static inline float Inf_Angle(float a,float b);
static inline float Angle_Add(float a,float d);
static inline float VAngle_Add(float a,float d);
static inline float YawToVirtual(float yaw);

// 字符串格式化与打印辅助函数
static char* ADCStateCats(char* dst,ADCState stat);
static char* RGBCCats(char* dst,const COLOR_RGBC* obj);
static char* MPUDataCats(char* dst,float y,float r,float p);
static char* ColorTypeCats(char* dst,ColorType color_type);
static char* LoopStageCats(char* dst,LoopStage loop_stage);
static inline LoopStage LoopStage_NextStage(LoopStage loop_stage)
{
  return (LoopStage)((loop_stage + 1) % 4);
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

int fputc(int ch,FILE* p)
{
  char c=ch;
  HAL_UART_Transmit(&huart3,(unsigned char*)&c,1,10);
  return ch; 
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  car_data.is_mpu_data_ready = 1;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim)
{
  PWMeasurer_PeriodElapsedCallback_Embedded(&pw,htim);
  SpeedMeasurer_PeriodElapsedCallback_Embedded(htim,&speed_left);
  SpeedMeasurer_PeriodElapsedCallback_Embedded(htim,&speed_right);
  
  if(htim == &htim1)
  {
    PID_PeriodElapsedCallback_Embedded(&motor_pid);
    PID_PeriodElapsedCallback_Embedded(&rotate_pid);
    PID_PeriodElapsedCallback_Embedded(&motor_pid_s);

    //implementation
    if(PID_IsOn(&motor_pid))
    {
      float fac = PID_GetValue(&motor_pid);
      TB6612_SetCCR_Percentage(&left_motor,car_data.pid_motor_p0 - (fac / 2.0f));
      TB6612_SetCCR_Percentage(&right_motor,car_data.pid_motor_p0 + (fac / 2.0f));
      TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
      TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    }

    if(PID_IsOn(&motor_pid_s))
    {
      float fac = PID_GetValue(&motor_pid_s);
      TB6612_SetCCR_Percentage(&left_motor,car_data.pid_motor_p0 - (fac / 2.0f));
      TB6612_SetCCR_Percentage(&right_motor,car_data.pid_motor_p0 + (fac / 2.0f));
      TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
      TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    }
    
    if(PID_IsOn(&rotate_pid))
    {
      float fac = PID_GetValue(&rotate_pid);
      float pl = car_data.pid_rotate_motor_p0 - (fac / 2.0f);
      float pr = car_data.pid_rotate_motor_p0 + (fac / 2.0f);

      // TB6612_SetCCR_Percentage(&left_motor,0.0f);
      // TB6612_SetCCR_Percentage(&right_motor,0.0f);

      if(pl < 0.0f) TB6612_SetStat(&left_motor,TB6612_BACKWARD);
      else TB6612_SetStat(&left_motor,TB6612_FORWARD);

      if(pr < 0.0f) TB6612_SetStat(&right_motor,TB6612_BACKWARD);
      else TB6612_SetStat(&right_motor,TB6612_FORWARD);
      
      float l_abs = pl < 0.0f ? -pl : pl;
      float r_abs = pr < 0.0f ? -pr : pr;
      // TB6612_SetCCR_Percentage(&left_motor,l_abs < 0.5f ? 0.5f : l_abs);
      // TB6612_SetCCR_Percentage(&right_motor,r_abs < 0.5f ? 0.5f : r_abs);
      TB6612_SetCCR_Percentage(&left_motor,l_abs);
      TB6612_SetCCR_Percentage(&right_motor,r_abs);

    }
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  PWMeasurer_IC_CaptureCallback_Embedded(&pw,htim);
  SpeedMeasurer_IC_CaptureCallback_Embedded(htim,&speed_left);
  SpeedMeasurer_IC_CaptureCallback_Embedded(htim,&speed_right);
}

static inline float UToVoltage(uint16_t ui)
{
  return ui *3.3f / 4095.0f;
}

static inline float Inf_Angle(float a,float b)
{
    float d = a > b ? a - b : b - a;
    return d > 180 ? 360 - d : d;
}

static inline float Angle_Add(float a,float d)
{
  float tmp = a + d;
  while(tmp <= -180.0f) tmp += 360.0f;
  while(tmp > 180.0f) tmp -= 360.0f;
  return tmp;
}

static inline float VAngle_Add(float a,float d)
{
  float tmp = a + d;
  while(tmp < 0.0f) tmp += 360.0f;
  while(tmp >= 360.0f) tmp -= 360.0f;
  return tmp;
}

static char* ADCStateCats(char* dst,ADCState stat)
{
    switch (stat)
    {
    case ADC_STRAIGHT:
      strcat(dst,"adc_s");
      break;
    case ADC_MINOR_LEFT:
      strcat(dst,"adc_ml");
      break;
    case ADC_MINOR_RIGHT:
      strcat(dst,"adc_mr");
      break;
    case ADC_GREATER_LEFT:
      strcat(dst,"adc_gl");
      break;
    case ADC_GREATER_RIGHT:
      strcat(dst,"adc_gr");
      break;
    case ADC_LOST:
      strcat(dst,"adc_lost");
      break;
    default:
      break;
    }
    return dst;
}

static char* RGBCCats(char* dst,const COLOR_RGBC* obj)
{
  if(!dst) return NULL;
  if(!obj) return dst;
  strcat(dst,"r=");
  uicats(dst,obj->r);
  strcat(dst,"\ng=");
  uicats(dst,obj->g);
  strcat(dst,"\nb=");
  uicats(dst,obj->b);
  return dst;
}

static char* MPUDataCats(char* dst,float y,float r,float p)
{
  if(!dst) return NULL;
  strcat(dst,"y=");fcats(dst,y,1);
  strcat(dst,"\nr=");fcats(dst,r,1);
  strcat(dst,"\np=");fcats(dst,p,1);
  strcat(dst,"\n");
  return dst;
}

static char* ColorTypeCats(char* dst,ColorType color_type)
{
  if(!dst) return NULL;
  switch (color_type)
  {
  case COLOR_RED:
    /* code */
    strcat(dst,"red\n");
    break;
  case COLOR_GREEN:
    /* code */
    strcat(dst,"green\n");
    break;
  case COLOR_BLUE:
    /* code */
    strcat(dst,"blue\n");
    break;
  default:
    strcat(dst,"other\n");
    break;
  }
  return dst;
}

static char* LoopStageCats(char* dst,LoopStage loop_stage)
{
  if(!dst) return NULL;
  switch (loop_stage)
  {
  case LOOP_STRAIGHT_1:
    strcat(dst,"s1");
    break;
  case LOOP_CURVE_1:
    strcat(dst,"c1");
    break;
  case LOOP_STRAIGHT_2:
    strcat(dst,"s2");
    break;
  case LOOP_CURVE_2:
    strcat(dst,"c2");
    break;
  case LOOP_SLOPE_1:
    strcat(dst,"l1");
    break;
  case LOOP_SLOPE_2:
    strcat(dst,"l2");
    break;
  default:
    break;
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.Begin main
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  //car_data config
  CarData_Config();
  // car_data.is_clockwise = 1;
  Car_Init();

  while(!Key_ProcDown(&key));
  // Car_LedBlink_Blocked(LED_BLINK_BOTH,500,5);
  OLED_ShowASCIIString_AutoClear(&oled,"Session Started!",0,0,&std_ascii_font);
  // HAL_Delay(500);

  //PID部分

  PID_Init(&motor_pid,
  &car_data.yaw,car_data.yaw,
  0.08f,0.01f,1.50f,
  0.0f,-1.0f,1.0f);//TIM1 period elapsed freq = 100Hz

  PID_Init(&motor_pid_s,&car_data.yaw,car_data.yaw,
  0.08f,0.01f,1.00f,
  0.0f,-1.0f,1.0f);

  PID_Init(&rotate_pid,
  &car_data.yaw,car_data.yaw,
  // 0.1f,0.01f,1.00f,
  0.4f,0.01f,3.375f,
  0.0f,-1.0f,1.0f);//TIM1 period elapsed freq = 100Hz

  PID_VerifyConfig(&rotate_pid,1.0f,5);

  TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0);
  TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0);
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  //hc模块
  HC_SR04_Trigger(&hc);

  uint32_t t_last_while = HAL_GetTick();

  // Car_PIDStart_AutoSwitch(&motor_pid,THETA);

  // Car_PIDStart_AutoSwitch(&motor_pid_s,0.0f);
  uint8_t is_finished = 0;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if(is_finished) continue;

    //mpu数据读取
    CarData_GetMPUData();
    //距离判断
    CarData_GetDistance();
    //ADC轨道识别
    CarData_GetADCStat_Filtered(car_data.t_adc_filter);
    // 读取圈数
    CarData_GetLoopStage();

    //控频率

    if(HAL_GetTick() - t_last_while < T_MAIN_LOOP_INTERVAL) continue;

    if(car_data.loop_mode == LOOP_MODE_INCPLT) Car_LoopIncplt_MotorHandler();
    else if(car_data.loop_mode == LOOP_MODE_INCPLT_SENIOR) Car_LoopIncpltSenior_MotorHandler();
    else Car_ScanLine_MotorHandler();

    if(IS_HYPERMODE_ON)
    {
      if(car_data.loop_mode != LOOP_MODE_PLAIN 
        && car_data.loop_stage == LOOP_CURVE_2 
        && car_data.loop_mode != car_data.last_loop_mode
        && !car_data.is_loop_mode_switched)
      {
        car_data.last_loop_stage = car_data.loop_stage;
        car_data.loop_mode = 
            (car_data.loop_mode == LOOP_MODE_INCPLT ? LOOP_MODE_INCPLT_SENIOR : LOOP_MODE_INCPLT);
        car_data.is_loop_mode_switched = 1;
      }
    }

    if(TEST_MODE == 1)
    {
      if(car_data.loop_cnt >= 4)
      {
        TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
        TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);
        PID_End(&motor_pid);
        PID_End(&motor_pid_s);
        PID_End(&rotate_pid);
        Car_EndLedBlink();
        is_finished = 1;
        continue;
      }
      if(car_data.loop_mode != LOOP_MODE_PLAIN 
        && car_data.loop_stage == LOOP_CURVE_2 
        && car_data.loop_mode != car_data.last_loop_mode
        && !car_data.is_loop_mode_switched)
      {
        car_data.last_loop_stage = car_data.loop_stage;
        if(car_data.loop_cnt >= 0)
        {
          car_data.loop_mode = LOOP_MODE_INCPLT_SENIOR;
        }
        if(car_data.loop_cnt >= 4)
        {
          TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
          TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);
          PID_End(&motor_pid);
          PID_End(&motor_pid_s);
          PID_End(&rotate_pid);
          Car_EndLedBlink();
          is_finished = 1;
          continue;
        }
        car_data.is_loop_mode_switched = 1;
      }
    }
    else if(TEST_MODE == 2 || TEST_MODE == 3)
    {
      if(car_data.loop_cnt >= 1)
      {
        TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
        TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);
        PID_End(&motor_pid);
        PID_End(&motor_pid_s);
        PID_End(&rotate_pid);
        Car_EndLedBlink();
        is_finished = 1;
        continue;
      }
    }
    /*----------- 显示模块 -------------*/

    Car_LedBlinkUpdate();

    if(car_data.blink_cnt >= 2) Car_EndLedBlink();
    // msgt[0] = '\0';
    // for(int i = 0;i < 4;i++)
    // {
    //   strcat(msgt,"v");
    //   icats(msgt,i);
    //   strcat(msgt,"=");
    //   fcats(msgt,UToVoltage(car_data.adc_data[i]),1);
    //   if(i != 0 && i != 2) strcat(msgt,"\n");
    // }
  
    msgt[0] = '\0';

    // ADCStateCats(msgt,car_data.adc_state);
    // strcat(msgt,"us=");
    // fcats(msgt,UToVoltage(car_data.adc_data[4]),2);
    strcat(msgt,"yaw=");
    fcats(msgt,car_data.yaw,1);
    // strcat(msgt,car_data.is_clockwise ? "\nclockwise" : "\nanti_clock");
    strcat(msgt,"\nlp=");
    // LoopStageCats(msgt,car_data.loop_stage);
    icats(msgt,car_data.loop_cnt);
    // strcat(msgt,"\nadc=");
    // ADCStateCats(msgt,car_data.adc_state);
    // strcat(msgt,"\nl_n=");
    // icats(msgt,car_data.loop_cnt);
    // strcat(msgt,"\nvar_d=");
    // fcats(msgt,motor_pid.var_dst,1);
    Car_OledUpdate_Std();
    
    /* ----------- 数据获取与更新 -----------*/
    //速度获取
    CarData_GetRps();
    
    //主循环执行频率控制
    t_last_while = HAL_GetTick();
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 5;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 9999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 7199;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV4;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 15;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, LEFT_LED_Pin|RIGHT_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, USER_LED_Pin|HC_SR04_TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, RIN2_Pin|RIN1_Pin|LIN2_Pin|LIN1_Pin
                          |SIM_SDA_Pin|SIM_SCL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LEFT_LED_Pin RIGHT_LED_Pin */
  GPIO_InitStruct.Pin = LEFT_LED_Pin|RIGHT_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : USER_LED_Pin HC_SR04_TRIG_Pin */
  GPIO_InitStruct.Pin = USER_LED_Pin|HC_SR04_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : KEY_Pin */
  GPIO_InitStruct.Pin = KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(KEY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RIN2_Pin RIN1_Pin LIN2_Pin LIN1_Pin */
  GPIO_InitStruct.Pin = RIN2_Pin|RIN1_Pin|LIN2_Pin|LIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : MPU_EXTI_Pin */
  GPIO_InitStruct.Pin = MPU_EXTI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MPU_EXTI_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SIM_SDA_Pin SIM_SCL_Pin */
  GPIO_InitStruct.Pin = SIM_SDA_Pin|SIM_SCL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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

#ifdef  USE_FULL_ASSERT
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
