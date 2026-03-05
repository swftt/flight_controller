#include "pid.h"

void PID_Init(PIDController_t *pid, float kp, float ki, float kd, float min, float max)
{
    pid->kp      = kp;
    pid->ki      = ki;
    pid->kd      = kd;
    pid->out_min = min;
    pid->out_max = max;
    PID_Reset(pid);
}

void PID_Reset(PIDController_t *pid)
{
    pid->integral_sum = 0.0f;
    pid->last_error   = 0.0f;
}

float PID_Calculate(PIDController_t *pid, float target, float measurement, float dt)
{
    if (dt <= 0.0f)
        return 0.0f;

    float error = target - measurement;

    float p_out = pid->kp * error;

    pid->integral_sum += error * dt;
    float i_out = pid->ki * pid->integral_sum;

    float derivative = (error - pid->last_error) / dt;
    float d_out      = pid->kd * derivative;
    pid->last_error  = error;

    float output = p_out + i_out + d_out;

    if (output > pid->out_max)
    {
        output = pid->out_max;
        if (error > 0.0f)
            pid->integral_sum -= error * dt;
    }
    else if (output < pid->out_min)
    {
        output = pid->out_min;
        if (error < 0.0f)
            pid->integral_sum -= error * dt;
    }

    return output;
}
