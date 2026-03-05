#ifndef INC_REMOTE_CONTROL_H_
#define INC_REMOTE_CONTROL_H_

#include "main.h"

#define RC_BUFFER_SIZE  32
#define RC_TIMEOUT_MS   500U

typedef struct {
    float   throttle;
    float   yaw;
    float   pitch;
    float   roll;
    uint8_t arm_switch;
    uint8_t mode_switch;
    uint8_t is_connected;
} RCData_t;

void RC_Init(void);
void RC_Update(void);
void RC_GetData(RCData_t *data);

#endif
