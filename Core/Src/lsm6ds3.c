#include "lsm6ds3.h"
#include <math.h>

#define SENSITIVITY_XL_2G   0.061f
#define SENSITIVITY_G_2000  70.0f
#define FILTER_ALPHA        0.95f

static HAL_StatusTypeDef LSM6DS3_WriteReg(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t value)
{
    uint8_t data[2] = { reg, value };
    HAL_StatusTypeDef status;

    HAL_GPIO_WritePin(CS_GYRO_GPIO_Port, CS_GYRO_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(hspi, data, 2, 10);
    HAL_GPIO_WritePin(CS_GYRO_GPIO_Port, CS_GYRO_Pin, GPIO_PIN_SET);

    return status;
}

static uint8_t LSM6DS3_ReadReg(SPI_HandleTypeDef *hspi, uint8_t reg)
{
    uint8_t tx_data = reg | 0x80;
    uint8_t rx_data = 0;

    HAL_GPIO_WritePin(CS_GYRO_GPIO_Port, CS_GYRO_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(hspi, &tx_data, 1, 10);
    HAL_SPI_Receive(hspi, &rx_data, 1, 10);
    HAL_GPIO_WritePin(CS_GYRO_GPIO_Port, CS_GYRO_Pin, GPIO_PIN_SET);

    return rx_data;
}

uint8_t LSM6DS3_Init(SPI_HandleTypeDef *hspi)
{
    uint8_t who_am_i = LSM6DS3_ReadReg(hspi, LSM6DS3_REG_WHO_AM_I);

    if (who_am_i != LSM6DS3_WHO_AM_I_VAL)
        return 1;

    LSM6DS3_WriteReg(hspi, LSM6DS3_REG_CTRL3_C,  LSM6DS3_BDU | LSM6DS3_IF_INC);
    LSM6DS3_WriteReg(hspi, LSM6DS3_REG_CTRL1_XL, LSM6DS3_XL_ODR_416Hz | LSM6DS3_XL_FS_2G);
    LSM6DS3_WriteReg(hspi, LSM6DS3_REG_CTRL2_G,  LSM6DS3_G_ODR_104Hz  | LSM6DS3_G_FS_2000_DPS);

    return 0;
}

void LSM6DS3_ReadRawData(SPI_HandleTypeDef *hspi, LSM6DS3Data_t *data)
{
    uint8_t tx_buf = LSM6DS3_REG_OUTX_L_G | 0x80;
    uint8_t rx_buf[12];

    HAL_GPIO_WritePin(CS_GYRO_GPIO_Port, CS_GYRO_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(hspi, &tx_buf, 1, 10);
    HAL_SPI_Receive(hspi, rx_buf, 12, 10);
    HAL_GPIO_WritePin(CS_GYRO_GPIO_Port, CS_GYRO_Pin, GPIO_PIN_SET);

    data->gyro_x_raw  = (int16_t)((uint16_t)rx_buf[1]  << 8 | rx_buf[0]);
    data->gyro_y_raw  = (int16_t)((uint16_t)rx_buf[3]  << 8 | rx_buf[2]);
    data->gyro_z_raw  = (int16_t)((uint16_t)rx_buf[5]  << 8 | rx_buf[4]);
    data->accel_x_raw = (int16_t)((uint16_t)rx_buf[7]  << 8 | rx_buf[6]);
    data->accel_y_raw = (int16_t)((uint16_t)rx_buf[9]  << 8 | rx_buf[8]);
    data->accel_z_raw = (int16_t)((uint16_t)rx_buf[11] << 8 | rx_buf[10]);
}

void LSM6DS3_ProcessData(LSM6DS3Data_t *data, float dt)
{
    data->accel_x_g = data->accel_x_raw * SENSITIVITY_XL_2G / 1000.0f;
    data->accel_y_g = data->accel_y_raw * SENSITIVITY_XL_2G / 1000.0f;
    data->accel_z_g = data->accel_z_raw * SENSITIVITY_XL_2G / 1000.0f;

    data->gyro_x_dps = data->gyro_x_raw * SENSITIVITY_G_2000 / 1000.0f;
    data->gyro_y_dps = data->gyro_y_raw * SENSITIVITY_G_2000 / 1000.0f;
    data->gyro_z_dps = data->gyro_z_raw * SENSITIVITY_G_2000 / 1000.0f;

    float raw_accel_pitch = atan2f(data->accel_y_g,  data->accel_z_g) * (180.0f / (float)M_PI);
    float raw_accel_roll  = atan2f(-data->accel_x_g, data->accel_z_g) * (180.0f / (float)M_PI);

    float accel_pitch = raw_accel_pitch - data->pitch_offset;
    float accel_roll  = raw_accel_roll  - data->roll_offset;

    data->pitch = FILTER_ALPHA * (data->pitch + data->gyro_x_dps * dt) + (1.0f - FILTER_ALPHA) * accel_pitch;
    data->roll  = FILTER_ALPHA * (data->roll  + data->gyro_y_dps * dt) + (1.0f - FILTER_ALPHA) * accel_roll;
}

void LSM6DS3_SetOffsets(LSM6DS3Data_t *data, float pitch_offset, float roll_offset)
{
    data->pitch_offset = pitch_offset;
    data->roll_offset  = roll_offset;
}
