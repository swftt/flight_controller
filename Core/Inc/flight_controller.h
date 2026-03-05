#ifndef INC_FLIGHT_CONTROLLER_H_
#define INC_FLIGHT_CONTROLLER_H_

#include "main.h"
#include "lsm6ds3.h"
#include "remote_control.h"
#include "motor_mixer.h"

#define LOOP_TIME_MS  10
#define SYSTEM_DT     0.01f

typedef enum {
    FLIGHT_STATE_BOOT,
    FLIGHT_STATE_ERROR,
    FLIGHT_STATE_DISARMED,
    FLIGHT_STATE_ARMED,
    FLIGHT_STATE_FAILSAFE
} FlightState_t;

typedef struct {
    FlightState_t state;
    LSM6DS3Data_t imu;
    RCData_t      rc;
    MotorOutput_t motors;
} FlightController_t;

extern FlightController_t drone;

void Flight_Init(void);
void Flight_Update(void);

#endif
