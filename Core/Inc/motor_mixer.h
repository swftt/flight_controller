#ifndef INC_MOTOR_MIXER_H_
#define INC_MOTOR_MIXER_H_

#include <stdint.h>

typedef struct {
    float m1;
    float m2;
    float m3;
    float m4;
} MotorOutput_t;

void Motor_Mix(MotorOutput_t *out, float throttle,
               float pitch, float roll, float yaw);
void Motor_Stop(MotorOutput_t *out);

#endif
