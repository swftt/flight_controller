#include "remote_control.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"

extern QueueHandle_t rcQueueHandle;

static uint8_t  rx_buffer[RC_BUFFER_SIZE];
static RCData_t virtual_rc;
static uint8_t  parser_head        = 0;
static uint32_t last_valid_cmd_tick = 0;

void RC_Init(void)
{
    memset(&virtual_rc, 0, sizeof(RCData_t));
    virtual_rc.throttle     = 0.0f;
    virtual_rc.is_connected = 1;
    last_valid_cmd_tick     = HAL_GetTick();

    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&huart2, rx_buffer, RC_BUFFER_SIZE);

    char log_buf[64];
    if (status == HAL_OK)
        snprintf(log_buf, sizeof(log_buf), "RC_Init: DMA Started OK!\r\n");
    else
        snprintf(log_buf, sizeof(log_buf), "RC_Init: DMA FAILED! Error: %d\r\n", (int)status);

    HAL_UART_Transmit(&huart2, (uint8_t *)log_buf, strlen(log_buf), 100);

    if (status != HAL_OK)
        Error_Handler();
}

void RC_Update(void)
{
    if ((HAL_GetTick() - last_valid_cmd_tick) > RC_TIMEOUT_MS)
        virtual_rc.is_connected = 0;

    uint8_t dma_current_pos = (uint8_t)(RC_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx));

    while (parser_head != dma_current_pos)
    {
        char    cmd           = (char)rx_buffer[parser_head];
        uint8_t valid_command = 1;

        switch (cmd)
        {
        case 'w':
            virtual_rc.throttle += 0.05f;
            if (virtual_rc.throttle > 1.0f) virtual_rc.throttle = 1.0f;
            break;
        case 's':
            virtual_rc.throttle -= 0.05f;
            if (virtual_rc.throttle < 0.0f) virtual_rc.throttle = 0.0f;
            break;
        case 'a':
            virtual_rc.yaw = -20.0f;
            break;
        case 'd':
            virtual_rc.yaw = 20.0f;
            break;
        case 'q':
            virtual_rc.yaw = 0.0f;
            break;
        case 'i':
            virtual_rc.pitch = 15.0f;
            break;
        case 'k':
            virtual_rc.pitch = -15.0f;
            break;
        case 'o':
            virtual_rc.pitch = 0.0f;
            break;
        case 'j':
            virtual_rc.roll = -15.0f;
            break;
        case 'l':
            virtual_rc.roll = 15.0f;
            break;
        case 'p':
            virtual_rc.roll = 0.0f;
            break;
        case '1':
            virtual_rc.arm_switch = 1;
            break;
        case '0':
            virtual_rc.arm_switch = 0;
            break;
        case ' ':
            virtual_rc.throttle   = 0.0f;
            virtual_rc.arm_switch = 0;
            virtual_rc.yaw        = 0.0f;
            virtual_rc.pitch      = 0.0f;
            virtual_rc.roll       = 0.0f;
            break;
        default:
            valid_command = 0;
            break;
        }

        if (valid_command)
        {
            last_valid_cmd_tick     = HAL_GetTick();
            virtual_rc.is_connected = 1;

            char debug_buf[64];
            snprintf(debug_buf, sizeof(debug_buf), "[CMD:%c] Thr:%.2f Arm:%d\r\n",
                     cmd, (double)virtual_rc.throttle, virtual_rc.arm_switch);
            HAL_UART_Transmit(&huart2, (uint8_t *)debug_buf, strlen(debug_buf), 10);

            xQueueOverwrite(rcQueueHandle, &virtual_rc);
        }

        parser_head++;
        if (parser_head >= RC_BUFFER_SIZE)
            parser_head = 0;
    }
}

void RC_GetData(RCData_t *data)
{
    *data = virtual_rc;
}
