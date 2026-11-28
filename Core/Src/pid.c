#include "pid.h"

/**
 * @brief Get the Factor ,using the PID formula.
 * 
 * @param var_dst 目标值
 * @param var 当前实际值
 * @param last_var 上一次实际值
 * @param integral 积分累积项
 * @param kp 比例系数
 * @param ki 积分系数
 * @param kd 微分系数
 * @param min 输出下限
 * @param max 输出上限
 * @return float
 * @retval pid value
 */
static inline float GetFactor(float var_dst, float var, float last_var, float integral, 
                              float kp, float ki, float kd, float min, float max)
{
    // 核心公式：P(当前误差) + I(历史误差) - D(变量变化率，避免目标突变引起的微分冲击)
    float ans = kp * (var_dst - var) + ki * integral - kd * (var - last_var);
    
    if(ans <= min) return min;
    else if(ans >= max) return max;
    return ans;
}

static int inline Verify_PeriodElapsedCallback_Embedded(PIDHandler* obj)
{
    if(!obj || obj->eps <= 0.0f || obj->verify_cnt <= 0 
        || obj->verify_rest < 0)
    {
        return 0;
    }

    if(obj->verify_rest == obj->verify_cnt) obj->is_stable = 1;

    if(obj->is_stable)
    {
        float d = (*obj->var_ptr) - obj->var_dst;
        if(d < -obj->eps || d > obj->eps)
        {
            obj->is_stable = 0;
        }
    }

    obj->verify_rest--;
    if(obj->verify_rest == 0)
    {
        obj->is_verify_result_valid = 1;
        obj->verify_result = obj->is_stable;
        obj->verify_rest = obj->verify_cnt;//开启下一轮校验
        obj->is_stable = 1;
    }
    return 1;
}

/**
 * @brief Init. Verify function disabled by default.
 * @param dst 
 * @param Var_ptr pointer to the variable you are watching
 * @param Var_dst 
 * @param Kp 
 * @param Ki 
 * @param Kd 
 * @param Ini_factor 
 * @param Min_factor Minimum value of factor. Note that a "FLOAT_MIN" macro has been defined in file "pid.h".
 * @param Max_factor Maximum value of factor. Note that a "FLOAT_MAX" macro has been defined in file "pid.h".
 * @return int 
 */
int PID_Init(PIDHandler* dst,
    const float* Var_ptr, float Var_dst,
    float Kp, float Ki, float Kd,
    float Ini_factor, float Min_factor, float Max_factor)
{
    if(!dst || !Var_ptr) return 0;
    
    dst->var_ptr = Var_ptr;
    dst->var_dst = Var_dst;
    
    dst->kp = Kp; dst->ki = Ki; dst->kd = Kd;

    dst->factor = Ini_factor;
    dst->min_factor = Min_factor;
    dst->max_factor = Max_factor;

    dst->integral = 0.0f;
    dst->is_pid_on = 0;
    dst->is_last_var_valid = 0;
    dst->is_factor_valid = 0;

    dst->is_stable = 1;
    dst->verify_cnt = 0;
    dst->verify_result = 0;
    dst->is_verify_result_valid = 0;
    dst->verify_rest = -1;
    return 1;
}

/**
 * @brief config verify function
 * 
 * @param obj 
 * @param Eps 
 * @param Verify_cnt 
 * @return int 
 */
int PID_VerifyConfig(PIDHandler* obj,float Eps,int Verify_cnt)
{
    if(!obj || Verify_cnt <= 0 || Eps <= 0.0f) return 0;
    obj->eps = Eps;
    obj->verify_cnt = Verify_cnt;
    obj->is_stable = 1;
    obj->is_verify_result_valid = 0;
    obj->verify_result = 0;
    obj->verify_rest = Verify_cnt;
    return 1;
}

/**
 * @brief Disable Verify function
 * 
 * @param obj 
 */
void PID_DisableVerify(PIDHandler* obj)
{
    if(!obj) return;
    obj->verify_cnt = 0;
    obj->is_verify_result_valid = 0;
    obj->verify_result = 0;
}

/**
 * @brief reset verify data
 * 
 * @param obj 
 * @return int 
 */
int PID_VerifyReset(PIDHandler* obj)
{
    if(!obj) return 0;
    obj->is_verify_result_valid = 0;
    obj->verify_result = 0;
    obj->verify_rest = obj->verify_cnt;
    obj->is_stable = 1;
    return 1;
}

/**
 * @brief if *var_ptr is stable around var_dst
 * 
 * @param obj 
 * @return int 
 */
int PID_IsStable(PIDHandler* obj)
{
    if(!obj || !obj->is_verify_result_valid) return 0;
    return obj->verify_result;
}

/**
 * @brief start pid and reset state.
 */
int PID_Start(PIDHandler* obj)
{
    if(!obj) return 0;
    obj->integral = 0.0f;
    obj->is_last_var_valid = 0;
    obj->is_pid_on = 1;
    obj->is_factor_valid = 0;
    PID_VerifyReset(obj);
    return 1;
}

/**
 * @brief funcion that should be called inside the tim period_elapsed_callback.
 * Update obj->factor if it's called more than 1 time.
 */
int PID_PeriodElapsedCallback_Embedded(PIDHandler* obj)
{
    if(!obj) return 0;
    if(!obj->is_pid_on) return 0; // 没开启直接退出
    
    Verify_PeriodElapsedCallback_Embedded(obj);

    // 如果是第一次采样
    if(!obj->is_last_var_valid)
    {
        obj->last_var = *(obj->var_ptr);
        obj->is_last_var_valid = 1;
        obj->integral = 0.0f; // 第一次采样没有“历史误差”，积分必须清零
        return 1;
    }

    float err = obj->var_dst - *(obj->var_ptr);
    obj->integral += err;

    obj->factor = GetFactor(
        obj->var_dst,
        *obj->var_ptr, obj->last_var, obj->integral,
        obj->kp, obj->ki, obj->kd,
        obj->min_factor, obj->max_factor
    );

    obj->is_factor_valid = 1;

    // 如果输出达到上下界，撤销这次误差累加，防止积分无限膨胀
    if(obj->factor >= obj->max_factor || obj->factor <= obj->min_factor)
    {
        obj->integral -= err;
    }

    obj->last_var = *(obj->var_ptr);
    
    return 1;
}

/**
 * @brief end pid and reset state.
 */
int PID_End(PIDHandler* obj)
{
    if(!obj) return 0;
    obj->is_pid_on = 0;
    obj->is_last_var_valid = 0;
    obj->integral = 0.0f;
    obj->is_factor_valid = 0;
    return 1;
}

/**
 * @brief get factor value.
 * @retval 0.0f if data is not ready.
 */
float PID_GetValue(PIDHandler* obj)
{
    if(!obj || !obj->is_pid_on || !obj->is_last_var_valid) return 0.0f;
    return obj->factor;
}

/**
 * @brief tell if the data is usable.
 */
int PID_IsDataReady(PIDHandler* obj)
{
    if(!obj || !obj->is_last_var_valid || !obj->is_pid_on || !obj->is_last_var_valid) return 0;
    return 1;
}

/**
 * @brief tell if the pid module is on
 * 
 * @param obj 
 * @return int 1->on;0->off.
 */
int PID_IsOn(PIDHandler* obj)
{
    if(!obj) return 0;
    return obj->is_pid_on;
}