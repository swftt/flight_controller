#ifndef INC_PID_H_
#define INC_PID_H_

#include <stdint.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
    float integral_sum;
    float last_error;
} PIDController_t;

void  PID_Init(PIDController_t *pid, float kp, float ki, float kd, float min, float max);
void  PID_Reset(PIDController_t *pid);
float PID_Calculate(PIDController_t *pid, float target, float measurement, float dt);

#endif
