#pragma once

#include "tcs3472.h"
#include "pid.h"


typedef enum ADCState//adc四通道状态判断
{
  ADC_STRAIGHT,
  ADC_MINOR_LEFT,//小左，即中间两通道只有左通道在线
  ADC_MINOR_RIGHT,//小右，即中间两通道只有右通道在线
  ADC_GREATER_LEFT,//大左，即最左通道在线
  ADC_GREATER_RIGHT,//大右，即最右侧通道在线
  ADC_LOST,//丢失，均不在线
}ADCState;

typedef enum LedBlinkMode{
  LED_BLINK_LEFT,//只闪左灯
  LED_BLINK_RIGHT,//只闪右灯
  LED_BLINK_BOTH,//两灯一起闪
  LED_BLINK_OFF,//不闪
}LedBlinkMode;

typedef enum ColorType
{
  COLOR_RED,
  COLOR_GREEN,
  COLOR_BLUE,
  COLOR_OTHER
}ColorType;

typedef enum LoopStage//约定逆时针模式下，小车启动时，按照小车行驶方向做右手螺旋定则，大拇指指向圈内；顺时针则指向圈外
{
  LOOP_STRAIGHT_1,//启动所在直道
  LOOP_CURVE_1,//第一弯道
  LOOP_STRAIGHT_2,//第二直道
  LOOP_CURVE_2,//第二弯道
  LOOP_SLOPE_1,//斜道1，即跟在CURVE_2后面的那个
  LOOP_SLOPE_2,//斜道2，即跟在CURVE_1后面那个
  LOOP_UNKNOWN//未知
}LoopStage;

typedef enum LoopMode
{
  LOOP_MODE_PLAIN,
  LOOP_MODE_INCPLT,
  LOOP_MODE_INCPLT_SENIOR,
  LOOP_MODE_UNKNOWN
}LoopMode;

typedef struct CarData{

  //mpu
  float yaw,pitch,roll;
  uint8_t is_mpu_data_ready;
  // float yaw_offset;//累计偏移量
  float yaw_offset_per_loop;//每圈的yaw偏移
  // uint8_t is_yaw_modified;//当前圈是否已经矫正零漂
  // int last_yaw_modified_loop;//上一次矫正的圈数
  // uint8_t is_last_yaw_modified_loop_valid;//标志位
  float yaw_boot;
  
  //virtual mpu data
  float virtual_yaw;//任意角
  
  //hc_sr04
  float distance;
  uint8_t is_distance_valid;
  uint32_t hc_interval;//hc模块发送时间间隔

  //speed_measure
  float left_rps;
  float right_rps;

  //pid
  float pid_motor_p0;
  float pid_rotate_motor_p0;
  float angle_dead_zone;//用于切换pid时使用的死区

  //turing session
  uint32_t t_last_turn;
  uint8_t is_t_last_turn_valid;

  //ADC
  uint16_t adc_data[5];//v3是左，v0是右
  uint16_t adc_thres;//低于该阈值，判定为在轨道上；否则判定为脱轨
  ADCState adc_state;//adc状态
  uint32_t t_adc_filter;//滤波时长

  //tcs3472
  COLOR_RGBC rgbc_data;
  ColorType color_type;

  //loop control
  int loop_cnt;
  uint8_t is_loop_mode_switched;
  LoopMode loop_mode;
  LoopMode last_loop_mode;
  LoopStage loop_stage,last_loop_stage;
  float loop_stage_thres_angle;//判断进入下一阶段的偏转角
  // float yaw_boot;//启动时偏航角

  //controller
  float motor_p0;//直行时左右两轮默认占空比
  float motor_rotate_p;//无PID旋转时左右轮占空比
  float greater_motor_delta;//转大弯时的占空比差
  float minor_motor_delta;//转小弯时的占空比差
  uint8_t is_clockwise;//是否顺时针转
  uint8_t is_signaled_stop;//是否被色卡示意停止

  //led_blink
  int blink_cnt;
  uint32_t t_last_blink;//上一次闪灯时间
  uint8_t is_t_last_blink_valid;//
  uint32_t blink_interval;//更新间隔
  LedBlinkMode blink_mode;

  //oled
  uint32_t t_last_oled_update;
  uint8_t is_t_last_oled_update_valid;
  uint32_t t_oled_update_interval;
}CarData;

extern CarData car_data;
void CarData_Config(void);
void CarData_GetDistance(void);
void CarData_GetMPUData(void);
void CarData_GetADCStat(void);
void CarData_GetADCStat_Filtered(uint32_t filter_time);
void CarData_GetRps(void);
void CarData_GetColor(void);
void CarData_GetStopSignal(void);
void CarData_GetLoopStage(void);

void Car_Init(void);
void Car_ScanLine_MotorHandler(void);
void Car_LoopIncpltSenior_MotorHandler(void);
void Car_LoopIncplt_MotorHandler(void);
int Car_PIDStart_AutoSwitch(PIDHandler* pid,float pid_var_dst);
void Car_SwitchDir_Blocked(uint32_t timeout);
void Car_PIDRotate_Blocked(float dst_angle,uint32_t timeout);

void Car_StartLedBlink(LedBlinkMode Mode,uint32_t Blink_interval);
void Car_LedBlink_Blocked(LedBlinkMode Mode,uint32_t Blink_interval,int N_Blink);
void Car_EndLedBlink();
float Car_BatVoltage(void);

void Car_LedBlinkUpdate(void);
void Car_OledDisplay_Std(void);
void Car_OledUpdate_Std(void);