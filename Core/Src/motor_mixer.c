#include "motor_mixer.h"

/*
 *  X-frame quadcopter layout (top view):
 *
 *       FRONT
 *   M1(CW)  M2(CCW)
 *      \    /
 *       \  /
 *       /  \
 *      /    \
 *   M4(CCW) M3(CW)
 *       BACK
 *
 *  Pitch+  : nose down  -> M1,M2 increase, M3,M4 decrease
 *  Roll+   : right down -> M1,M3 increase, M2,M4 decrease
 *  Yaw+    : CW viewed from above -> M1,M3 increase, M2,M4 decrease
 *            (CW motors spin up to yaw CW)
 */

#define MOTOR_MIN  0.0f
#define MOTOR_MAX  1.0f

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void Motor_Mix(MotorOutput_t *out, float throttle,
               float pitch, float roll, float yaw)
{
    out->m1 = throttle + pitch + roll + yaw;
    out->m2 = throttle + pitch - roll - yaw;
    out->m3 = throttle - pitch + roll - yaw;
    out->m4 = throttle - pitch - roll + yaw;

    out->m1 = clampf(out->m1, MOTOR_MIN, MOTOR_MAX);
    out->m2 = clampf(out->m2, MOTOR_MIN, MOTOR_MAX);
    out->m3 = clampf(out->m3, MOTOR_MIN, MOTOR_MAX);
    out->m4 = clampf(out->m4, MOTOR_MIN, MOTOR_MAX);
}

void Motor_Stop(MotorOutput_t *out)
{
    out->m1 = 0.0f;
    out->m2 = 0.0f;
    out->m3 = 0.0f;
    out->m4 = 0.0f;
}
