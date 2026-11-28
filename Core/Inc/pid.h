/*A PID lib for common use. Note that ONLY USE IT WITH A TIM INTERRUPTION ENABLED.
 * Also note that no hardware operation is included in this lib, do start tim_it when you use it.
 * 
 * Also, this pid integrates dt with Kp, Ki and Kd. Only use it when the constancy of time_step is assured. */
#pragma once

#define FLOAT_MAX __FLT_MAX__
#define FLOAT_MIN (-__FLT_MAX__) // 注意：必须加负号，__FLT_MIN__是最小正数


typedef struct PIDHandler
{
    //modifiable
    float factor;           // 影响因子 (计算输出)
    const float* var_ptr;   // 受控制的变量 (指向外部变量，只读)
    float var_dst;          // 受控制的变量的目标值，误差定义为 var_dst - *var_ptr
    float min_factor;       // factor 下限
    float max_factor;       // factor 上限

    float kp, ki, kd;       // PID三个系数

    //unmodifiable
    //微积分用参数
    float last_var;         // 上一次采样的 var 值
    float integral;         // 积分累积值

    unsigned char is_pid_on;
    unsigned char is_last_var_valid; // 在第一次采样开始前，都是 invalid
    unsigned char is_factor_valid;

    //校验*var_ptr是否已稳定在var_dst附近
    float eps;
    int verify_cnt;//当verify_cnt个pid计算周期内，*var_ptr均落在[var_dst - eps,var_dst + eps]内，则认为稳定。
    unsigned char is_stable;//是否稳定
    unsigned char verify_result;//是否稳定
    unsigned char is_verify_result_valid;
    int verify_rest;//本轮verify还剩多少次

} PIDHandler;

int PID_Init(PIDHandler* dst,
    const float* Var_ptr, float Var_dst,
    float Kp, float Ki, float Kd,
    float Ini_factor, float Min_factor, float Max_factor);

int PID_VerifyConfig(PIDHandler* obj,float Eps,int Verify_cnt);

void PID_DisableVerify(PIDHandler* obj);

int PID_VerifyReset(PIDHandler* obj);

int PID_IsStable(PIDHandler* obj);

int PID_Start(PIDHandler* obj);

int PID_PeriodElapsedCallback_Embedded(PIDHandler* obj);

int PID_End(PIDHandler* obj);

float PID_GetValue(PIDHandler* obj);

int PID_IsDataReady(PIDHandler* obj);

int PID_IsOn(PIDHandler* obj);