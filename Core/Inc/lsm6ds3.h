#ifndef INC_LSM6DS3_H_
#define INC_LSM6DS3_H_

#include "main.h"

#define LSM6DS3_REG_WHO_AM_I    0x0F
#define LSM6DS3_REG_CTRL1_XL    0x10
#define LSM6DS3_REG_CTRL2_G     0x11
#define LSM6DS3_REG_CTRL3_C     0x12
#define LSM6DS3_REG_OUTX_L_G    0x22
#define LSM6DS3_REG_OUTX_L_XL   0x28

#define LSM6DS3_XL_ODR_416Hz    0x60
#define LSM6DS3_XL_FS_2G        0x00
#define LSM6DS3_G_ODR_104Hz     0x40
#define LSM6DS3_G_FS_2000_DPS   0x0C
#define LSM6DS3_WHO_AM_I_VAL    0x69
#define LSM6DS3_BDU             0x40
#define LSM6DS3_IF_INC          0x04

typedef struct {
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;

    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    float pitch;
    float roll;
    float pitch_offset;
    float roll_offset;
} LSM6DS3Data_t;

uint8_t LSM6DS3_Init(SPI_HandleTypeDef *hspi);
void    LSM6DS3_ReadRawData(SPI_HandleTypeDef *hspi, LSM6DS3Data_t *data);
void    LSM6DS3_ProcessData(LSM6DS3Data_t *data, float dt);
void    LSM6DS3_SetOffsets(LSM6DS3Data_t *data, float pitch_offset, float roll_offset);

#endif
