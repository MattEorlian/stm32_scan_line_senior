#include "stm32f1xx_hal.h"

#include <string.h>

#include "car_control.h"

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

#include "user_defines.h"

CarData car_data;

/* Private variables ---------------------------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

extern I2C_HandleTypeDef hi2c1;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

extern UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

extern unsigned char std_ascii[];

extern char msgt[];

extern LedSetting user_led,left_led,right_led;
extern KeySetting key;

extern HC_SR04Setting hc;//超声波发生模�????
extern PWMeasurer pw;//脉宽测量句柄

extern TB6612Setting left_motor,right_motor;
extern SpeedMeasurer speed_left,speed_right;

extern MsgTransmitter mt;

extern PIDHandler motor_pid,motor_pid_s,rotate_pid;

extern I2CSoftSetting i2c_soft;

extern OLEDSetting oled;
extern OLED_FontSetting std_ascii_font;

extern MPU6050Setting mpu;

//function dec
static inline float TickToDistance(uint32_t tick);//把tick数换算为距离，单位cm


//statics
static inline float TickToDistance(uint32_t tick)//把tick数换算为距离，单位cm
{
  return tick * 0.017f;
}

static inline uint16_t VoltageToUi(float v)
{
  return (uint16_t)((v / 3.3f) * 4095.0f);
}

static inline float Angle_Add(float a,float d)
{
  float tmp = a + d;
  while(tmp <= -180.0f) tmp += 360.0f;
  while(tmp > 180.0f) tmp -= 360.0f;
  return tmp;
}

static inline float YawToVirtual(float yaw)//virtual yaw�?180 or -180处连续，避免pid微分项爆�?
{
  return yaw > 0 ? yaw : 360.0f + yaw;
}


static float CCRToRps(uint32_t ccr)//轮子上有20个空隙
{
    if (ccr == 0) return 0.0f; // 防呆

    // 1. 动态获取 TIM4 的总线时钟（STM32F1 的 APB1 分频如果为 1，则时钟不翻倍；否则定时器时钟翻倍）
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> 8; 
    uint32_t tim_clk = (ppre1 == 0) ? pclk1 : (pclk1 * 2); // 你的配置下，这里算出来是 72MHz

    // 2. 动态读取 TIM4 当前的预分频系数 PSC
    uint32_t psc = TIM4->PSC;

    // 3. 计算计数器实际的计数频率 (Hz)
    float tick_freq = (float)tim_clk / (float)(psc + 1);

    // 4. 换算转速 (RPS)
    // 脉冲时间 = ccr / tick_freq
    // 转速 = (1 / 20圈) / 脉冲时间
    return tick_freq / (float)(ccr * 20);
}

static inline float Inf_Angle(float a,float b)
{
float d = a > b ? a - b : b - a;
while(d > 360.0f) d -= 360.0f;
return d > 180.0f ? 360.0f - d : d;
}

//计算a - b的主值，即b至少要逆时针转多少度（正值）才能转到a
static inline float Angle_Sub_ClockWise(float a,float b)
{
float d = a - b;
while(d < 0.0f) d += 360.0f;
while(d >= 360.0f) d -= 360.0f;
return d;
}

/**
 * @brief Get the Color Type by comparing r,g,b value.
 * 
 * @param rgbc 
 * @param thres a float parameter. For example this function will return COLOR_RED only rgbc.r > rgbc.g * thres and rgbc.r > rgbc.g * thres
 * @return ColorType 
 */
static ColorType GetColorType(const COLOR_RGBC* rgbc,float thres)
{
  if(!rgbc) return COLOR_OTHER;
  
  if(rgbc->r > rgbc->g * thres && rgbc->r > rgbc->b * thres)
  {
    return COLOR_RED;
  }
  else if(rgbc->g > rgbc->r * thres && rgbc->g > rgbc->b * thres)
  {
    return COLOR_GREEN;
  }
  else if(rgbc->b > rgbc->r * thres && rgbc->b > rgbc->g * thres)
  {
    return COLOR_BLUE;
  }
  else return COLOR_OTHER;

}

/**
 * @brief 初始化,无硬件操作
 * 
 */
void CarData_Config(void)
{
  //hc
  car_data.is_distance_valid = 0;
  car_data.hc_interval = 50;
  
  //control
  car_data.motor_p0 = 0.6f;
  car_data.motor_rotate_p = 0.6f;
  car_data.minor_motor_delta = 0.40f;
  car_data.greater_motor_delta = 0.10f;
  car_data.is_clockwise = 1;
  car_data.is_signaled_stop = 0;
  
  //loop control
  car_data.loop_cnt = 0;
  car_data.is_loop_mode_switched = 0;
  car_data.loop_stage = LOOP_STRAIGHT_1;
  car_data.loop_stage_thres_angle = 5.0f;
  car_data.last_loop_stage = LOOP_UNKNOWN;
  car_data.loop_mode = LOOP_MODE_INCPLT_SENIOR;
  if(TEST_MODE == 1 || TEST_MODE == 3) car_data.loop_mode = LOOP_MODE_INCPLT;
  car_data.last_loop_mode = LOOP_MODE_UNKNOWN;
  // car_data.yaw_boot = 0.0f;

  //mpu
  car_data.is_mpu_data_ready = 0;
  // car_data.yaw_offset = 0.0f;
  car_data.yaw_offset_per_loop = -2.40f;//每圈加
  // car_data.yaw_offset_per_loop = -1.0f;//每圈加
  // car_data.is_yaw_modified = 0;
  // car_data.is_last_yaw_modified_loop_valid = 0;
  // car_data.last_yaw_modified_loop = 0;
  car_data.yaw_boot = 0.0f;

  //pid
  car_data.pid_motor_p0 = 0.65f;
  car_data.pid_rotate_motor_p0 = 0.0f;
  car_data.angle_dead_zone = 15.0f;

  //tcs3472
  memset(&car_data.rgbc_data,0,sizeof(car_data.rgbc_data));
  car_data.color_type = COLOR_OTHER;

  //adc
  car_data.adc_thres = VoltageToUi(1.5f);
  car_data.t_adc_filter = 5;
  // car_data.t_adc_filter = 10;

  //blink
  car_data.blink_mode = LED_BLINK_OFF;
  car_data.t_last_blink = 0;
  car_data.is_t_last_blink_valid = 1;
  car_data.blink_interval = 0;
  car_data.blink_cnt = 0;

  //oled
  car_data.t_last_oled_update = 0;
  car_data.is_t_last_oled_update_valid = 0;
  car_data.t_oled_update_interval = 1000;
}

/**
 * @brief 于主循环内调用，获取距离数据
 * 
 */
void CarData_GetDistance(void)
{
    if(!PWMeasurer_IsBusy(&pw))
    {
      HC_SR04_Trigger(&hc);
    }
    else if(HC_SR04_IsTimeExpired(&hc))
    {
      PWMeasurer_Reset(&pw);
      HC_SR04_Trigger(&hc);
    }

    if(PWMeasurer_IsOk(&pw))
    {
      car_data.is_distance_valid = 1;
      car_data.distance = TickToDistance(PWMeasurer_GetPWTick(&pw));
    }
}

/**
 * @brief read data from mpu6050
 * 
 */
void CarData_GetMPUData(void)
{
  if(car_data.is_mpu_data_ready)
  {
    MPU6050_DMP_GetData(&mpu,&car_data.pitch,&car_data.roll,&car_data.yaw);
    car_data.yaw = Angle_Add(car_data.yaw, 
      car_data.yaw_offset_per_loop * car_data.loop_cnt);
    car_data.virtual_yaw = YawToVirtual(car_data.yaw);
    car_data.is_mpu_data_ready = 0;
  }
}

/**
 * @brief get loop stage
 * 
 */
void CarData_GetLoopStage(void)
{
  switch (car_data.loop_stage)
  {
  case LOOP_STRAIGHT_1:
    if(FABS(car_data.yaw) > car_data.loop_stage_thres_angle)
    {
      car_data.loop_stage = LOOP_CURVE_1;
      Car_StartLedBlink(LED_BLINK_BOTH,500);
    }
    break;
  case LOOP_CURVE_1:
    if(Inf_Angle(car_data.yaw,180.0f) < car_data.loop_stage_thres_angle)
    {
      car_data.loop_stage = LOOP_STRAIGHT_2; 
      Car_StartLedBlink(LED_BLINK_BOTH,500);
    }
    break;
  case LOOP_STRAIGHT_2:
    if(Inf_Angle(car_data.yaw,180.0f) > car_data.loop_stage_thres_angle)
    {
      car_data.loop_stage = LOOP_CURVE_2;
      Car_StartLedBlink(LED_BLINK_BOTH,500);
    }
    break;
  case LOOP_CURVE_2:
    if(FABS(car_data.yaw) < car_data.loop_stage_thres_angle)
    {
      car_data.loop_stage = LOOP_STRAIGHT_1;
      car_data.loop_cnt++;//加一圈
      car_data.is_loop_mode_switched = 0;
      // car_data.is_yaw_modified = 0;
      Car_StartLedBlink(LED_BLINK_BOTH,500);
    }
    break;
  default:
    break;
  }
}

/**
 * @brief Get adc state enum.
 * 
 */
void CarData_GetADCStat(void)
{
  uint16_t* adc = car_data.adc_data;
  uint16_t thres = car_data.adc_thres;
  
  if(adc[1] > thres && adc[2] > thres)
  {
    car_data.adc_state = ADC_STRAIGHT;
    return;
  }

  //最外侧判断优先级最高，后面递减
  if(adc[0] > thres)
  {
    car_data.adc_state = ADC_GREATER_RIGHT;
  }
  else if(adc[3] > thres)
  {
    car_data.adc_state = ADC_GREATER_LEFT;
  }
  else if(adc[1] > thres)
  {
    car_data.adc_state = ADC_MINOR_RIGHT;
  }
  else if(adc[2] > thres)
  {
    car_data.adc_state = ADC_MINOR_LEFT;
  }
  else//全都不在，原地打转直至检测到轨道
  {
    car_data.adc_state = ADC_LOST;
  }
}

/* 由 4 路电平算出状态, 和原版判据完全一致 */
static void CarData_ADCStateFromCh(const uint8_t* ch)
{
  if(ch[1] && ch[2]) { car_data.adc_state = ADC_STRAIGHT; return; }
  if(ch[0])      car_data.adc_state = ADC_GREATER_RIGHT;
  else if(ch[3]) car_data.adc_state = ADC_GREATER_LEFT;
  else if(ch[1]) car_data.adc_state = ADC_MINOR_RIGHT;
  else if(ch[2]) car_data.adc_state = ADC_MINOR_LEFT;
  else           car_data.adc_state = ADC_LOST;
}

void CarData_GetADCStat_Filtered(uint32_t filter_time)
{
  static uint8_t  stable_ch[4];   /* 已采纳的电平 */
  static uint8_t  prev_ch[4];     /* 上一拍的原始电平 */
  static uint32_t t_ch[4];        /* 当前原始电平的起始时刻 */
  static uint8_t  is_first = 1;

  if(filter_time == 0) { CarData_GetADCStat(); return; }

  uint16_t* adc   = car_data.adc_data;
  uint16_t  thres = car_data.adc_thres;
  uint8_t   raw_ch[4];
  uint8_t   i;
  uint32_t  now = HAL_GetTick();

  for(i = 0; i < 4; i++)
    raw_ch[i] = (adc[i] > thres) ? 1 : 0;

  if(is_first)
  {
    for(i = 0; i < 4; i++) { stable_ch[i] = prev_ch[i] = raw_ch[i]; t_ch[i] = now; }
    is_first = 0;
    CarData_ADCStateFromCh(stable_ch);
    return;
  }

  for(i = 0; i < 4; i++)
  {
    if(raw_ch[i] != prev_ch[i])          /* 该路原始电平变了: 重新计时 */
    {
      prev_ch[i] = raw_ch[i];
      t_ch[i]    = now;
    }
    else if(raw_ch[i] != stable_ch[i] &&
            (uint32_t)(now - t_ch[i]) >= filter_time)
    {
      stable_ch[i] = raw_ch[i];          /* 新电平撑够时间 → 采纳 */
    }
  }

  CarData_ADCStateFromCh(stable_ch);
}

// /**
//  * @brief 带消抖的 ADC 状态更新
//  *
//  * @note  只有 LOST <-> 非 LOST 的切换需要连续保持 filter_time 才承认;
//  *        其余(即 STRAIGHT / MINOR_* / GREATER_* 之间)直接采用
//  *        CarData_GetADCStat() 的原始结果, 避免打舵被消抖拖慢。
//  * @param filter_time 进/出 LOST 的确认时长(ms); 传 0 表示不消抖
//  */
// void CarData_GetADCStat_Filtered(uint32_t filter_time)
// {
//   static ADCState accepted    = ADC_STRAIGHT;  /* 已采纳的状态 */
//   static ADCState candidate   = ADC_STRAIGHT;  /* 正在计时的候选状态 */
//   static uint32_t t_candidate = 0;
//   static uint8_t  is_first    = 1;

//   CarData_GetADCStat();                        /* 原始结果先直接写进 adc_state */
//   if(filter_time == 0) return;

//   ADCState raw = car_data.adc_state;

//   /* 上电第一次: 直接采纳 */
//   if(is_first)
//   {
//     accepted    = raw;
//     candidate   = raw;
//     t_candidate = HAL_GetTick();
//     is_first    = 0;
//     return;
//   }

//   /* 与 LOST 无关的切换: 直接采用原始结果 */
//   if(raw != ADC_LOST && accepted != ADC_LOST)
//   {
//     accepted    = raw;
//     candidate   = raw;
//     t_candidate = HAL_GetTick();
//     return;
//   }

//   /* ---------- 以下只处理 "进入 LOST" 和 "离开 LOST" ---------- */

//   if(raw == accepted)                          /* 已经就是这个状态, 清计时 */
//   {
//     candidate   = raw;
//     t_candidate = HAL_GetTick();
//     return;
//   }

//   if(raw != candidate)                         /* 候选变了, 重新计时 */
//   {
//     candidate   = raw;
//     t_candidate = HAL_GetTick();
//   }

//   if((uint32_t)(HAL_GetTick() - t_candidate) >= filter_time)
//   {
//     accepted    = candidate;
//     t_candidate = HAL_GetTick();
//   }

//   car_data.adc_state = accepted;               /* 未确认前对外仍报旧状态 */
// }

/**
 * @brief 计算left_rps和right_rps.注意如果tim4频率相关配置改变，那么计算函数也得改
 * 
 */
void CarData_GetRps(void)
{
  car_data.left_rps = CCRToRps(SpeedMeasurer_GetCCRAverage(&speed_left));
  car_data.right_rps = CCRToRps(SpeedMeasurer_GetCCRAverage(&speed_right));
}

/**
 * @brief update rgbc data and color type
 * 
 */
void CarData_GetColor(void)
{
  TCS34725_GetRawData(&car_data.rgbc_data);
  RGB_normalize(&car_data.rgbc_data);
  car_data.color_type = GetColorType(&car_data.rgbc_data,1.2f);
}

/**
 * @brief Read Stop signal
 * 
 */
void CarData_GetStopSignal(void)
{
  if(car_data.color_type == COLOR_RED)
  {
    car_data.is_signaled_stop = 1;
  }
  else if(car_data.color_type == COLOR_GREEN)
  {
    car_data.is_signaled_stop = 0;
  }
}

/**
 * @brief init hardware
 * 
 */
void Car_Init(void)
{
  HAL_TIM_Base_Start_IT(&htim1);
  Led_Init(&user_led,USER_LED_GPIO_Port,USER_LED_Pin,1);
  Led_Init(&left_led,LEFT_LED_GPIO_Port,LEFT_LED_Pin,0);
  Led_Init(&right_led,RIGHT_LED_GPIO_Port,RIGHT_LED_Pin,0);
  
  Key_Init(&key,KEY_GPIO_Port,KEY_Pin,1,15);

  Led_TurnOff(&user_led);
  Led_TurnOff(&left_led);

  //电机和测速
  TB6612_Init(&left_motor,
    &htim2,TIM_CHANNEL_1,
    LIN1_GPIO_Port,LIN1_Pin,
    LIN2_GPIO_Port,LIN2_Pin);

  TB6612_Init(&right_motor,
    &htim2,TIM_CHANNEL_2,
    RIN1_GPIO_Port,RIN1_Pin,
    RIN2_GPIO_Port,RIN2_Pin);

  SpeedMeasurer_Init(&speed_left,&htim4,TIM_CHANNEL_3,5);
  SpeedMeasurer_Init(&speed_right,&htim4,TIM_CHANNEL_4,5);

  TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0);
  TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0);

  //测距模块

  HC_SR04_Init(&hc,HC_SR04_TRIG_GPIO_Port,HC_SR04_TRIG_Pin,100);
  PWMeasurer_Init(&pw,PWMeasurer_HIGH,&htim1,TIM_CHANNEL_4);

  MsgT_Init(&mt,&huart3);
  MsgT_Load(&mt,msgt);

  //tcs34725
  TCS34725_Init();

  //轨道传感�??
  HAL_ADC_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1,(uint32_t*)&car_data.adc_data,5);

  I2CSoft_Init(&i2c_soft,
    SIM_SCL_GPIO_Port,SIM_SCL_Pin,
    SIM_SDA_GPIO_Port,SIM_SDA_Pin,
    1,1);

  OLED_Init(&oled,0x78,&i2c_soft,8,128,500);
  OLED_Clear(&oled);
  
  HAL_Delay(500);

  MPU6050_Init(&mpu,&hi2c1,MPU6050_ADDRESS);
  int mpu_err = MPU6050_DMP_Init(&mpu);
  if(mpu_err == 0)
  {
    OLED_ShowASCIIString(&oled,"MPU Ok!",0,0,&std_ascii_font);
  }
  else
  {
    /* [FIX-4] 不再"静默继续": DMP 没起来时 yaw 恒为 0,
     * 航向 PID 与折角逻辑会全部失效, 现场表现(乱转/漂)很难和真实问题区分。
     * 这里直接停住并显示错误码。
     * 常见原因: 上电/复位瞬间小车被碰或没放平, 导致自检(MPU6050_DMP_Calibrate)失败。
     * 错误码: 8=自检未通过, 10=mpu_init 失败, 其余见 MPU6050_DMP_Init 的返回值。 */
    msgt[0] = '\0';
    strcat(msgt,"MPU Err ");
    icats(msgt,mpu_err);
    OLED_ShowASCIIString(&oled,msgt,0,0,&std_ascii_font);
  }
}

/**
 * @brief motor handler in incomplete loop mode.
 * 
 */
void Car_LoopIncplt_MotorHandler(void)
{
  if(!PID_IsOn(&motor_pid_s) 
  && (car_data.loop_stage == LOOP_STRAIGHT_1 || car_data.loop_stage == LOOP_STRAIGHT_2)
  && car_data.adc_state == ADC_LOST 
  && car_data.loop_stage != car_data.last_loop_stage)
    {
      if(!PID_IsOn(&motor_pid_s))
      {
        Car_PIDStart_AutoSwitch(&motor_pid_s,
          (car_data.loop_stage == LOOP_STRAIGHT_1 ? 0.0f : 180.0f));
        Led_TurnOn(&user_led);
      }
      car_data.last_loop_stage = car_data.loop_stage;
      return;
    }
    else car_data.last_loop_stage = car_data.loop_stage;
    

    if(PID_IsOn(&motor_pid_s) && car_data.adc_state != ADC_LOST)
    {
      PID_End(&motor_pid_s);
      Led_TurnOff(&user_led);
      return;
    }

    if(!PID_IsOn(&motor_pid_s)) Car_ScanLine_MotorHandler();
}

/**
 * @brief motor handler in senior incomplete loop mode.
 * 
 */
void Car_LoopIncpltSenior_MotorHandler(void)
{
  //转向点
  // if((car_data.loop_stage == LOOP_STRAIGHT_1 || car_data.loop_stage == LOOP_STRAIGHT_2)
  //  && car_data.adc_state == ADC_LOST && car_data.loop_stage != car_data.last_loop_stage)
     if((car_data.loop_stage == LOOP_STRAIGHT_1 || car_data.loop_stage == LOOP_STRAIGHT_2)
   && car_data.loop_stage != car_data.last_loop_stage)
    {
      float dst_angle = 0.0f;
      if(car_data.loop_stage == LOOP_STRAIGHT_1)
      {
        dst_angle = car_data.is_clockwise ? -THETA : THETA;
      }
      else dst_angle = car_data.is_clockwise ? 180.0f - THETA : -180.0f + THETA;

      Car_PIDRotate_Blocked(dst_angle,1000);
      
      Car_PIDStart_AutoSwitch(&motor_pid,dst_angle);

      car_data.last_loop_stage = car_data.loop_stage;
      car_data.loop_stage = 
        (car_data.loop_stage == LOOP_STRAIGHT_1 ? LOOP_SLOPE_1 : LOOP_SLOPE_2);
      return;
    }
    else car_data.last_loop_stage = car_data.loop_stage;
  
  //
  if((car_data.loop_stage == LOOP_SLOPE_1 || car_data.loop_stage == LOOP_SLOPE_2)
    && car_data.adc_state != ADC_LOST)
  {
    PID_End(&motor_pid);
    // car_data.is_clockwise = !car_data.is_clockwise;
    
    TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);
    
    // uint32_t t0 = HAL_GetTick();
    // while(HAL_GetTick() - t0 <= 50)
    // {
    //   CarData_GetADCStat_Filtered(car_data.t_adc_filter);
    //   CarData_GetMPUData();
    // }

    if(car_data.adc_state == ADC_LOST)
    {    
      car_data.is_clockwise = !car_data.is_clockwise;
      Car_SwitchDir_Blocked(2000);
      car_data.is_clockwise = !car_data.is_clockwise;
      Car_ScanLine_MotorHandler();
    }
    else
    {
      car_data.is_clockwise = !car_data.is_clockwise;
      Car_ScanLine_MotorHandler();
    }
    car_data.loop_stage = 
      (car_data.loop_stage == LOOP_SLOPE_1 ? LOOP_CURVE_1 : LOOP_CURVE_2);
  }
  
  if(!PID_IsOn(&motor_pid))
  {
    Car_ScanLine_MotorHandler();
  }
}

/**
 * @brief 循迹模式下电机管理函数
 * @note v3为左，v0为右
 * 
 */
void Car_ScanLine_MotorHandler(void)
{
  switch (car_data.adc_state)
  {
  // case ADC_MINOR_LEFT:
  // case ADC_MINOR_RIGHT:
  case ADC_STRAIGHT:
    TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0);
    TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0);
    TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    break;
  case ADC_MINOR_LEFT:
    TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0 - car_data.greater_motor_delta);
    TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0 + car_data.greater_motor_delta);
    TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    break;
  case ADC_MINOR_RIGHT:
    TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0 + car_data.greater_motor_delta);
    TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0 - car_data.greater_motor_delta);
    TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    break;
  case ADC_GREATER_LEFT:
    TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0 - car_data.minor_motor_delta);
    TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0 + car_data.minor_motor_delta);
    TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    break;
  case ADC_GREATER_RIGHT:
    TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0 + car_data.minor_motor_delta);
    TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0 - car_data.minor_motor_delta);
    TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    break;
  case ADC_LOST:
    if(car_data.is_clockwise)
    {
      TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0 + car_data.minor_motor_delta);
      TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0 - car_data.minor_motor_delta);
      TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
      TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
      // TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0);
      // TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0);
      // TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
      // TB6612_SetStat_Protect(&right_motor,TB6612_BACKWARD,1);
    }
    else
    {
      TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0 - car_data.minor_motor_delta);
      TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0 + car_data.minor_motor_delta);
      TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
      TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
      // TB6612_SetCCR_Percentage(&left_motor,car_data.motor_p0);
      // TB6612_SetCCR_Percentage(&right_motor,car_data.motor_p0);
      // TB6612_SetStat_Protect(&left_motor,TB6612_BACKWARD,1);
      // TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
    }
    break;
  }
}

/**
 * @brief 根据pid_var_dst自动选择pid还是virtual pid
 * 
 * @param pid_var_dst 在(-180,180]坐标系下的角度值
 * @retval 1->done;0->failed.
 */
int Car_PIDStart_AutoSwitch(PIDHandler* pid,float pid_var_dst)
{
  if(pid_var_dst > 180.0f || pid_var_dst < -180.0f) return 0;//out of range
  PID_End(pid);
  if(pid_var_dst >= 180.0f - car_data.angle_dead_zone || pid_var_dst <= -180.0f + car_data.angle_dead_zone)
  {
    pid->var_ptr = &car_data.virtual_yaw;
    pid->var_dst = YawToVirtual(pid_var_dst);
  }
  else{
    pid->var_ptr = &car_data.yaw;
    pid->var_dst = pid_var_dst;
  }
  PID_Start(pid);
  return 1;
}


/**
 * @brief 不使用pid，直接使用yaw判断作粗略旋转
 * 
 * @param dst_angle 
 */
static void Car_RotateBlocked(float dst_angle,float eps)
{
  //当Inf_Angle(yaw,dst_angle)处于[0,eps]之间时停止旋转
  
  if(Inf_Angle(dst_angle,car_data.yaw) <= eps) return;

  //判断最近旋转方向
  if(Angle_Sub_ClockWise(dst_angle,car_data.yaw) < Angle_Sub_ClockWise(car_data.yaw,dst_angle))
  {
    TB6612_SetStat_Protect(&left_motor,TB6612_BACKWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
  }
  else
  {
    TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
    TB6612_SetStat_Protect(&right_motor,TB6612_BACKWARD,1);
  }

  TB6612_SetCCR_Percentage(&left_motor,car_data.motor_rotate_p);
  TB6612_SetCCR_Percentage(&right_motor,car_data.motor_rotate_p);

  while(Inf_Angle(dst_angle,car_data.yaw) >= eps)
  {
    // CarData_GetADCStat();
    CarData_GetADCStat_Filtered(car_data.t_adc_filter);
    CarData_GetMPUData();
    HAL_Delay(5);
  }

  TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
  TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);
}

/**
 * @brief 使用pid精确控制旋转角度
 * 
 * @param dst_angle 
 */
void Car_PIDRotate_Blocked(float dst_angle,uint32_t timeout)
{
  uint32_t t_start = HAL_GetTick();
  Car_RotateBlocked(dst_angle,10.0f);
  Car_PIDStart_AutoSwitch(&rotate_pid,dst_angle);
  while(!PID_IsStable(&rotate_pid))
  {
    // CarData_GetADCStat();
    CarData_GetADCStat_Filtered(car_data.t_adc_filter);
    CarData_GetMPUData();
    if(HAL_GetTick() - t_start >= timeout) goto QUIT;
  }

QUIT:
  PID_End(&rotate_pid);
  TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
  TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);
}

/**
 * @brief 开始闪灯
 * 
 */
void Car_StartLedBlink(LedBlinkMode Mode,uint32_t Blink_interval)
{
  car_data.blink_mode = Mode;
  car_data.blink_cnt = 0;
  car_data.blink_interval = Blink_interval;
  car_data.is_t_last_blink_valid = 0;
  Led_TurnOff(&left_led);
  Led_TurnOff(&right_led);
}


/**
 * @brief 关闭闪灯
 * 
 */
void Car_EndLedBlink(void)
{
  car_data.blink_mode = LED_BLINK_OFF;
  car_data.is_t_last_blink_valid = 0;
  Led_TurnOff(&left_led);
  Led_TurnOff(&right_led);
}

void Car_LedBlinkUpdate(void)
{
  if(car_data.blink_mode == LED_BLINK_OFF) return;
  if(!car_data.is_t_last_blink_valid)
  {
    switch (car_data.blink_mode)
    {
    case LED_BLINK_BOTH:
      Led_TurnOn(&left_led);
      Led_TurnOn(&right_led);
      break;
    
    case LED_BLINK_LEFT:
      Led_TurnOn(&left_led);
      Led_TurnOff(&right_led);
      break;

    case LED_BLINK_RIGHT:
      Led_TurnOn(&right_led);
      Led_TurnOff(&left_led);
      break;
    default: break;
    }
    car_data.is_t_last_blink_valid = 1;
    car_data.blink_cnt++;
    return;
  }

  if(HAL_GetTick() - car_data.t_last_blink >= car_data.blink_interval)
  {
    switch(car_data.blink_mode)
    {
    case LED_BLINK_LEFT:
      Led_Toggle(&left_led);
      break;

    case LED_BLINK_RIGHT:
      Led_Toggle(&right_led);
      break;

    case LED_BLINK_BOTH:
      Led_Toggle(&left_led);
      Led_Toggle(&right_led);
      break;
    }
    car_data.is_t_last_blink_valid = 1;
    car_data.t_last_blink = HAL_GetTick();
    car_data.blink_cnt++;
  }
}

/**
 * @brief 阻塞执行闪烁逻辑
 * 
 * @param Mode 
 * @param Blink_interval 
 * @param N_Blink 更新次数
 */
void Car_LedBlink_Blocked(LedBlinkMode Mode,uint32_t Blink_interval,int N_Blink)
{
  switch (Mode)
  {
  case LED_BLINK_BOTH:
    Led_TurnOn(&left_led);
    Led_TurnOn(&right_led);
    break;
  
  case LED_BLINK_LEFT:
    Led_TurnOn(&left_led);
    Led_TurnOff(&right_led);
    break;

  case LED_BLINK_RIGHT:
    Led_TurnOn(&right_led);
    Led_TurnOff(&left_led);
    break;
  default: break;
  }

  for(int i = 0;i < N_Blink;i++)
  {
    HAL_Delay(Blink_interval);
    switch(Mode)
    {
    case LED_BLINK_LEFT:
      Led_Toggle(&left_led);
      break;

    case LED_BLINK_RIGHT:
      Led_Toggle(&right_led);
      break;

    case LED_BLINK_BOTH:
      Led_Toggle(&left_led);
      Led_Toggle(&right_led);
      break;
    }
    
  }

}

/**
 * @brief get bat voltage
 * 
 * @return float 
 */
static inline float Car_BatVoltage(void)
{
  return (car_data.adc_data[4] / 4095.0f)*(3.3f * 2.0f)+0.02f;
}

/**
 * @brief Display standard indexes.
 * 
 */
void Car_OledDisplay_Std(void)
{
  // msgt[0] = '\0';
  // strcat(msgt,"bv=");
  // fcats(msgt,Car_BatVoltage(),2);

  // strcat(msgt,"\nlrps=");
  // fcats(msgt,car_data.left_rps,1);

  // strcat(msgt,"\nrrps=");
  // fcats(msgt,car_data.right_rps,1);

  // strcat(msgt,"\nd=");
  // fcats(msgt,car_data.distance,1);

  OLED_ShowASCIIString_AutoLine(&oled,msgt,0,0,&std_ascii_font);
}

/**
 * @brief update with certain interval
 * 
 */
void Car_OledUpdate_Std(void)
{
  if(!car_data.is_t_last_oled_update_valid)
  {
    Car_OledDisplay_Std();
    car_data.is_t_last_oled_update_valid = 1;
    car_data.t_last_oled_update = HAL_GetTick();
  }
  else
  {
    if(HAL_GetTick() - car_data.t_last_oled_update >= car_data.t_oled_update_interval)
    {
      Car_OledDisplay_Std();
      car_data.t_last_oled_update = HAL_GetTick();
      car_data.is_t_last_oled_update_valid = 1;
    }
  }
}

// /**阻塞式转圈 */
// void Car_SwitchDir_Blocked(uint32_t timeout)
// {
//   // float yaw_0 = car_data.yaw;
//   uint32_t start_tick = HAL_GetTick();
//   uint8_t state_cnt = 0; // 连续确认计数器

//   // 1. 给低速
//   TB6612_SetCCR_Percentage(&left_motor, car_data.motor_rotate_p);
//   TB6612_SetCCR_Percentage(&right_motor, car_data.motor_rotate_p);

//   if(car_data.is_clockwise) {
//     TB6612_SetStat_Protect(&left_motor,TB6612_FORWARD,1);
//     TB6612_SetStat_Protect(&right_motor,TB6612_BACKWARD,1);
//   } else {
//     TB6612_SetStat_Protect(&left_motor,TB6612_BACKWARD,1);
//     TB6612_SetStat_Protect(&right_motor,TB6612_FORWARD,1);
//   }

//   // 2. 第一阶段：转出当前的线，直到彻底 LOST
//   while(1)
//   {
//       CarData_GetMPUData();
//       CarData_GetADCStat();
//       CarData_GetDistance();
//       Car_LedBlinkUpdate();
//       HAL_Delay(1);
      
//       if(HAL_GetTick() - start_tick > timeout) goto switch_end; // 超时直接跳去刹车
      
//       if (car_data.adc_state == ADC_LOST) {
//           state_cnt++;
//           if (state_cnt >= 10) break; // 连续 3 次(30ms)都是 LOST，才确认真的转出来了
//       } else {
//           state_cnt = 0; // 只要有一拍还在线上，计数器清零
//       }
//   }
  
//   // 3. 第二阶段：继续转，直到重新找到线
//   start_tick = HAL_GetTick();
//   state_cnt = 0;
//   while(1)
//   {
//       CarData_GetMPUData();
//       CarData_GetADCStat();
//       CarData_GetDistance();
//       Car_LedBlinkUpdate();
//       HAL_Delay(1);
      
//       if(HAL_GetTick() - start_tick > timeout) break; // 超时退出
      
//       if (car_data.adc_state != ADC_LOST) {
//           state_cnt++;
//           if (state_cnt >= 10) break; // 连续 3 次(30ms)都找到线，才确认真的找到了
//       } else {
//           state_cnt = 0;
//       }
//   }

// switch_end:
//   // 4. 完美刹车：速度清零，彻底断电
//   TB6612_SetCCR_Percentage(&left_motor, 0.0f);
//   TB6612_SetCCR_Percentage(&right_motor, 0.0f);
//   TB6612_SetStat_Protect(&left_motor,TB6612_BREAK,1);
//   TB6612_SetStat_Protect(&right_motor,TB6612_BREAK,1);

//   // 5. 翻转下次掉头的默认方向
//   car_data.is_clockwise = !car_data.is_clockwise;
// }

/**
 * @brief 阻塞式原地旋转找线
 *
 * @note  第一阶段先转到线彻底消失; 第二阶段再转到"线进入内圈"(STRAIGHT / MINOR_*)
 *        才停, 避免刚碰到线外侧(GREATER)就收工, 导致停下时车身仍然偏着。
 * @param timeout 每个阶段的超时(ms)
 */
void Car_SwitchDir_Blocked(uint32_t timeout)
{
  uint32_t start_tick = HAL_GetTick();
  uint8_t  state_cnt  = 0;      /* 连续确认计数器 */

  /* ---------- 1. 低速起转 ---------- */
  TB6612_SetCCR_Percentage(&left_motor,  car_data.motor_rotate_p);
  TB6612_SetCCR_Percentage(&right_motor, car_data.motor_rotate_p);

  if(car_data.is_clockwise)
  {
    TB6612_SetStat_Protect(&left_motor,  TB6612_FORWARD, 1);
    TB6612_SetStat_Protect(&right_motor, TB6612_BACKWARD, 1);
  }
  else
  {
    TB6612_SetStat_Protect(&left_motor,  TB6612_BACKWARD, 1);
    TB6612_SetStat_Protect(&right_motor, TB6612_FORWARD, 1);
  }

  /* ---------- 2. 第一阶段: 转出当前的线, 直到彻底 LOST ---------- */
  while(1)
  {
    CarData_GetMPUData();
    CarData_GetADCStat();
    CarData_GetDistance();
    Car_LedBlinkUpdate();
    HAL_Delay(1);

    if(HAL_GetTick() - start_tick > timeout) goto switch_end;

    if(car_data.adc_state == ADC_LOST)
    {
      state_cnt++;
      if(state_cnt >= 10) break;      /* 连续 10 拍都 LOST 才算真转出来 */
    }
    else state_cnt = 0;
  }

  /* ---------- 3. 第二阶段: 继续转, 直到线进入内圈 ---------- */
  start_tick = HAL_GetTick();
  state_cnt  = 0;
  while(1)
  {
    CarData_GetMPUData();
    CarData_GetADCStat();
    CarData_GetDistance();
    Car_LedBlinkUpdate();
    HAL_Delay(1);

    if(HAL_GetTick() - start_tick > timeout) break;

    if(car_data.adc_state == ADC_STRAIGHT ||
       car_data.adc_state == ADC_MINOR_LEFT ||
       car_data.adc_state == ADC_MINOR_RIGHT)
    {
      state_cnt++;
      if(state_cnt >= 3) break;       /* 内圈窗口窄, 3 拍即确认 */
    }
    else state_cnt = 0;               /* GREATER / LOST 都不算到位 */
  }

switch_end:
  /* ---------- 4. 刹车 ---------- */
  TB6612_SetCCR_Percentage(&left_motor,  0.0f);
  TB6612_SetCCR_Percentage(&right_motor, 0.0f);
  TB6612_SetStat_Protect(&left_motor,  TB6612_BREAK, 1);
  TB6612_SetStat_Protect(&right_motor, TB6612_BREAK, 1);

  /* ---------- 5. 翻转下次掉头的默认方向 ---------- */
  car_data.is_clockwise = !car_data.is_clockwise;
}