#ifndef CODE_PIDLIB_PIDLIB_H_
#define CODE_PIDLIB_PIDLIB_H_

#include <stdint.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
    float dt; // 单位s
} PidParam;   // pid三项参数结构体

typedef struct
{
    float iMax; // 积分限幅
    float min; // 输出最小值
    float max; // 输出最大值
} PidMax; // pid输出限幅结构体

typedef struct
{
    float integrator;      //< 积分值
    float last_error;      //< 上次误差
    float last_derivative; //< 上次误差与上上次误差之差
    float last_get;        //< 上次获取
} PidValue;                // pid暂存变量结构体

typedef struct
{
    float beta;     // 积分分离参数，不需要则改为尽可能大的值（如10000）
    float gamma;    // 不完全微分参数，不需要则改为1
    float K;        // 死区增益参数，不需要则改为1
    float deadband; // 死区，不需要则改为0
} PidImprove;       // 改进的PID控制方案参数

typedef struct
{
    PidParam *pidParam;     // pid参数
    PidMax *pidMax;         // pid限幅
    PidValue *pidVallue;    // pid暂存
    PidImprove *pidImprove; // pid改进参数

    float out_p; // KP输出
    float out_i; // KI输出
    float out_d; // KD输出
    float out;   // pid输出
} PidStruct;

void PidInit(PidStruct *pid, PidImprove *imp, PidParam *k, PidMax *max, PidValue *val);
float PidLocCtrl_Classic(PidStruct *pid, float get, float set);
float PidLocCtrl_SplitIntegral(PidStruct *pid, float get, float set);
float PidLocCtrl_IncompleteDerivative(PidStruct *pid, float get, float set);
float PidLocCtrl_Deadband(PidStruct *pid, float get, float set);
float PidLocCtrl_Improve(PidStruct *pid, float get, float set);
PidImprove *DefaultImproveInit(PidImprove *pidImprove);

#endif /* CODE_PIDLIB_PIDLIB_H_ */
