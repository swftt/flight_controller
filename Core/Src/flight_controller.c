#include "flight_controller.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "pid.h"

extern QueueHandle_t     rcQueueHandle;
extern SPI_HandleTypeDef hspi2;

FlightController_t drone;

static PIDController_t pid_pitch;
static PIDController_t pid_roll;
static PIDController_t pid_yaw;

static void Check_Safety_Flags(void);
static void Error_Signal(void);
static void Send_Telemetry(void);

void Flight_Init(void)
{
    drone.state = FLIGHT_STATE_BOOT;
    Motor_Stop(&drone.motors);
    RC_Init();

    if (LSM6DS3_Init(&hspi2) != 0)
        drone.state = FLIGHT_STATE_ERROR;
    else
        drone.state = FLIGHT_STATE_DISARMED;

    PID_Init(&pid_pitch, 2.0f,  0.05f, 0.8f, -0.3f, 0.3f);
    PID_Init(&pid_roll,  2.0f,  0.05f, 0.8f, -0.3f, 0.3f);
    PID_Init(&pid_yaw,   3.0f,  0.0f,  0.0f, -0.3f, 0.3f);
}

void Flight_Update(void)
{
    RCData_t rc_temp;
    if (xQueueReceive(rcQueueHandle, &rc_temp, 0) == pdTRUE)
        drone.rc = rc_temp;
    else
        RC_Update();

    if (drone.state != FLIGHT_STATE_ERROR)
    {
        LSM6DS3_ReadRawData(&hspi2, &drone.imu);
        LSM6DS3_ProcessData(&drone.imu, SYSTEM_DT);

        Check_Safety_Flags();

        switch (drone.state)
        {
        case FLIGHT_STATE_DISARMED:
            Motor_Stop(&drone.motors);

            if (drone.rc.arm_switch == 1 && drone.rc.throttle < 0.05f)
            {
                drone.state = FLIGHT_STATE_ARMED;
                PID_Reset(&pid_pitch);
                PID_Reset(&pid_roll);
                PID_Reset(&pid_yaw);
            }
            break;

        case FLIGHT_STATE_ARMED:
        {
            if (drone.rc.arm_switch == 0)
            {
                drone.state = FLIGHT_STATE_DISARMED;
                Motor_Stop(&drone.motors);
                break;
            }

            float out_pitch = PID_Calculate(&pid_pitch, drone.rc.pitch,
                                            drone.imu.pitch, SYSTEM_DT);
            float out_roll  = PID_Calculate(&pid_roll,  drone.rc.roll,
                                            drone.imu.roll,  SYSTEM_DT);
            float out_yaw   = PID_Calculate(&pid_yaw,   drone.rc.yaw,
                                            drone.imu.gyro_z_dps, SYSTEM_DT);

            Motor_Mix(&drone.motors, drone.rc.throttle,
                      out_pitch, out_roll, out_yaw);
            break;
        }

        case FLIGHT_STATE_FAILSAFE:
            Motor_Stop(&drone.motors);

            if (drone.rc.arm_switch == 0)
                drone.state = FLIGHT_STATE_DISARMED;
            break;

        case FLIGHT_STATE_BOOT:
        {
            static uint8_t  calib_init    = 0;
            static uint16_t calib_counter = 0;
            static float    pitch_accum   = 0.0f;
            static float    roll_accum    = 0.0f;
            const  uint16_t CALIB_SAMPLES = 200;

            if (!calib_init)
            {
                calib_counter          = 0;
                pitch_accum            = 0.0f;
                roll_accum             = 0.0f;
                calib_init             = 1;
                drone.imu.pitch_offset = 0.0f;
                drone.imu.roll_offset  = 0.0f;
            }

            pitch_accum += drone.imu.pitch;
            roll_accum  += drone.imu.roll;
            calib_counter++;

            if (calib_counter % 20 == 0)
                HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

            if (calib_counter >= CALIB_SAMPLES)
            {
                LSM6DS3_SetOffsets(&drone.imu,
                                   pitch_accum / (float)CALIB_SAMPLES,
                                   roll_accum  / (float)CALIB_SAMPLES);
                drone.imu.pitch = 0.0f;
                drone.imu.roll  = 0.0f;
                calib_init      = 0;
                drone.state     = FLIGHT_STATE_DISARMED;
            }
            break;
        }

        default:
            break;
        }
    }
    else
    {
        Motor_Stop(&drone.motors);
        Error_Signal();
    }

    Send_Telemetry();
}

static void Check_Safety_Flags(void)
{
    if (drone.state == FLIGHT_STATE_BOOT || drone.state == FLIGHT_STATE_ERROR)
        return;

    if (drone.rc.is_connected == 0)
        drone.state = FLIGHT_STATE_FAILSAFE;

    if (drone.imu.pitch >  70.0f || drone.imu.pitch < -70.0f ||
        drone.imu.roll  >  70.0f || drone.imu.roll  < -70.0f)
        drone.state = FLIGHT_STATE_FAILSAFE;
}

static void Error_Signal(void)
{
    static uint32_t last_blink = 0;
    if (HAL_GetTick() - last_blink > 100)
    {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        last_blink = HAL_GetTick();
    }
}

static void Send_Telemetry(void)
{
    static uint32_t last_telemetry = 0;
    if (HAL_GetTick() - last_telemetry > 100)
    {
        char buffer[128];
        snprintf(buffer, sizeof(buffer),
                 "S:%d P:%.1f R:%.1f T:%.2f M:%.2f %.2f %.2f %.2f\r\n",
                 (int)drone.state,
                 (double)drone.imu.pitch,
                 (double)drone.imu.roll,
                 (double)drone.rc.throttle,
                 (double)drone.motors.m1,
                 (double)drone.motors.m2,
                 (double)drone.motors.m3,
                 (double)drone.motors.m4);

        HAL_UART_Transmit(&huart2, (uint8_t *)buffer, strlen(buffer), 10);
        last_telemetry = HAL_GetTick();
    }
}
