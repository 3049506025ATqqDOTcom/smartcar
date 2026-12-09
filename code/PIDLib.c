#include "pidLib.h"
#include <math.h>

float constrain_float(float amt, float low, float high)
{
    return ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)));
}

void PidInit(PidStruct *pid, PidImprove *imp, PidParam *k, PidMax *max, PidValue *val)
{
    pid->pidParam = k;
    pid->pidMax = max;
    pid->pidVallue = val;
    pid->pidImprove = imp;

    pid->out_p = 0;
    pid->out_i = 0;
    pid->out_d = 0;
    pid->out = 0;
}

/**
 * @brief 默认改进参数初始化
 *
 * @param pidImprove
 * @return PidImprove*
 */
PidImprove *DefaultImproveInit(PidImprove *pidImprove)
{
    pidImprove->beta = 10000;
    pidImprove->gamma = 0.01;
    pidImprove->K = 1;
    pidImprove->deadband = 0;
    return pidImprove;
}

/*************************************************************************
 *  函数名称：float PidLocCtrl_Classic(PidStruct pid, float get, float set)
 *  功能说明：经典pid位置式控制器输出
 *  参数说明：
 * @param    pid     pid参数
 * @param    error   pid输入误差
 *  函数返回：PID输出结果
 *  备    注：
 *************************************************************************/
float PidLocCtrl_Classic(PidStruct *pid, float get, float set)
{
    float error = set - get;
    /* 累积误差 */
    pid->pidVallue->integrator += error;

    /* 误差限幅 */
    pid->pidVallue->integrator = constrain_float(pid->pidVallue->integrator, -pid->pidMax->iMax, pid->pidMax->iMax);

    pid->out_p = constrain_float(((pid->pidParam->kp) * error),
                                 pid->pidMax->min, pid->pidMax->max);
    pid->out_i = constrain_float(((pid->pidParam->ki) * pid->pidVallue->integrator * pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);
    pid->out_d = constrain_float(((pid->pidParam->kd) * (error - pid->pidVallue->last_error) / pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);
    //    pid->out_d = constrain_float(((float)*(pid->kd)/100 * (-get + pid->last_get)), -pid->imax, pid->imax);// 微分冲击消除

    pid->pidVallue->last_get = get;
    pid->pidVallue->last_error = error;

    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d,
                               pid->pidMax->min, pid->pidMax->max);

    return pid->out;
}

/*************************************************************************
 *  函数名称：float PidLocCtrl_SplitIntegral(PidStruct pid, float get, float set)
 *  功能说明：积分分离的pid位置式控制器输出，即在误差大于一定范围的时候不进行积分
 *  参数说明：
 * @param    pid     pid参数
 * @param    error   pid输入误差
 *  函数返回：PID输出结果
 *  备    注：
 *************************************************************************/
float PidLocCtrl_SplitIntegral(PidStruct *pid, float get, float set)
{
    float error = set - get;
    /* 累积误差 */
    pid->pidVallue->integrator += error;

    /* 误差限幅 */
    pid->pidVallue->integrator = constrain_float(pid->pidVallue->integrator, -pid->pidMax->iMax, pid->pidMax->iMax);

    pid->out_p = constrain_float(((pid->pidParam->kp) * error),
                                 pid->pidMax->min, pid->pidMax->max);
    if (fabs(error) > pid->pidImprove->beta) // 误差大于一定范围的时候不进行积分，积分分离
    {
        pid->out_i = 0;
    }
    else
    {
        pid->out_i = constrain_float(((pid->pidParam->ki) * pid->pidVallue->integrator * pid->pidParam->dt),
                                     pid->pidMax->min, pid->pidMax->max);
    }
    pid->out_d = constrain_float(((pid->pidParam->kd) * (error - pid->pidVallue->last_error) / pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);
    //    pid->out_d = constrain_float(((float)*(pid->kd)/100 * (-get + pid->last_get)), -pid->imax, pid->imax);// 微分冲击消除

    pid->pidVallue->last_get = get;
    pid->pidVallue->last_error = error;

    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d,
                               pid->pidMax->min, pid->pidMax->max);

    return pid->out;
}

/*************************************************************************
 *  函数名称：float PidLocCtrl_IncompleteDerivative(PidStruct pid, float get, float set)
 *  功能说明：不完全微分的pid位置式控制器输出，即在微分输出时增加一阶滞后环节
 *  参数说明：
 * @param    pid     pid参数
 * @param    error   pid输入误差
 *  函数返回：PID输出结果
 *  备    注：
 *************************************************************************/
float PidLocCtrl_IncompleteDerivative(PidStruct *pid, float get, float set)
{
    float error = set - get;
    /* 累积误差 */
    pid->pidVallue->integrator += error;

    /* 误差限幅 */
    pid->pidVallue->integrator = constrain_float(pid->pidVallue->integrator, -pid->pidMax->iMax, pid->pidMax->iMax);

    pid->out_p = constrain_float(((pid->pidParam->kp) * error),
                                 pid->pidMax->min, pid->pidMax->max);
    pid->out_i = constrain_float(((pid->pidParam->ki) * pid->pidVallue->integrator * pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);
    pid->out_d = constrain_float(((pid->pidParam->kd) * (error - pid->pidVallue->last_error) / pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);

    pid->out_d = pid->pidVallue->last_derivative + (pid->pidImprove->gamma) * (pid->out_d - pid->pidVallue->last_derivative); // 不完全微分

    pid->pidVallue->last_get = get;
    pid->pidVallue->last_error = error;
    pid->pidVallue->last_derivative = pid->out_d;

    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d,
                               pid->pidMax->min, pid->pidMax->max);

    return pid->out;
}

/*************************************************************************
 *  函数名称：float PidLocCtrl_Deadband(PidStruct pid, float get, float set)
 *  功能说明：带死区的pid位置式控制器输出，即在误差小于一定范围的时候对误差进行增益
 *  参数说明：
 * @param    pid     pid参数
 * @param    error   pid输入误差
 *  函数返回：PID输出结果
 *  备    注：
 *************************************************************************/
float PidLocCtrl_Deadband(PidStruct *pid, float get, float set)
{
    float error = set - get;
    /* 累积误差 */
    pid->pidVallue->integrator += error;

    /* 误差限幅 */
    pid->pidVallue->integrator = constrain_float(pid->pidVallue->integrator, -pid->pidMax->iMax, pid->pidMax->iMax);

    pid->out_p = constrain_float(((pid->pidParam->kp) * error),
                                 pid->pidMax->min, pid->pidMax->max);
    pid->out_i = constrain_float(((pid->pidParam->ki) * pid->pidVallue->integrator * pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);
    pid->out_d = constrain_float(((pid->pidParam->kd) * (error - pid->pidVallue->last_error) / pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);

    if (fabs(error) < pid->pidImprove->deadband) // 误差小于一定范围的时候对误差进行增益
    {
        pid->out_p *= pid->pidImprove->K;
        pid->out_i *= pid->pidImprove->K;
        pid->out_d *= pid->pidImprove->K;
    }

    pid->pidVallue->last_get = get;
    pid->pidVallue->last_error = error;

    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d,
                               pid->pidMax->min, pid->pidMax->max);

    return pid->out;
}

/*************************************************************************
 *  函数名称：float PidLocCtrl_Improve(PidStruct pid, float get, float set)
 *  功能说明：优化的pid位置式控制器输出，包含积分分离、不完全微分、带死区等
 *  参数说明：
 * @param    pid     pid参数
 * @param    error   pid输入误差
 *  函数返回：PID输出结果
 *  备    注：
 *************************************************************************/
float PidLocCtrl_Improve(PidStruct *pid, float get, float set)
{
    float error = set - get;
    pid->out_p = constrain_float(((pid->pidParam->kp) * error),
                                 pid->pidMax->min, pid->pidMax->max);
    if (fabs(error) > pid->pidImprove->beta) // 误差大于一定范围的时候不进行积分，积分分离
    {
        pid->out_i = 0;

        pid->pidVallue->integrator = 0;
    }
    else
    {
        /* 累积误差 */
        if (fabs(error) < pid->pidImprove->deadband) // 误差小于一定范围的时候对误差进行增益
        {
            pid->pidVallue->integrator += pid->pidParam->dt * error * pid->pidImprove->K;
        }
        else
        {
            pid->pidVallue->integrator += pid->pidParam->dt * error;
        }

        /* 误差限幅 */
        pid->pidVallue->integrator = constrain_float(pid->pidVallue->integrator, -pid->pidMax->iMax, pid->pidMax->iMax);

        pid->out_i = constrain_float(((pid->pidParam->ki) * pid->pidVallue->integrator),
                                     pid->pidMax->min, pid->pidMax->max);
    }
    pid->out_d = constrain_float(((pid->pidParam->kd) * (error - pid->pidVallue->last_error) / pid->pidParam->dt),
                                 pid->pidMax->min, pid->pidMax->max);

    pid->out_d = pid->pidVallue->last_derivative + (pid->pidImprove->gamma) * (pid->out_d - pid->pidVallue->last_derivative); // 不完全微分

    // if (fabs(error) < pid->pidImprove->deadband) // 误差小于一定范围的时候对误差进行增益
    // {
    //     pid->out_p *= pid->pidImprove->K;
    //     pid->out_i *= pid->pidImprove->K;
    //     pid->out_d *= pid->pidImprove->K;
    // }

    pid->pidVallue->last_get = get;
    pid->pidVallue->last_error = error;
    pid->pidVallue->last_derivative = pid->out_d;

    pid->out = constrain_float(pid->out_p + pid->out_i + pid->out_d,
                               pid->pidMax->min, pid->pidMax->max);

    return pid->out;
}
