#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef enum
{
    ENC_DIR_UNKNOWN = 0,
    ENC_DIR_CW,
    ENC_DIR_CCW
} ENC_Direction_t;

typedef struct
{
    TIM_HandleTypeDef *htim;

    int32_t position_ticks;
    int16_t last_counter;
    int32_t delta_ticks;

    uint32_t ppr;
    uint32_t encoding_mode;
    float counts_per_rev;

    float theta;           // [0, 2pi)
    float delta_theta;     // rad
    float theta_dot;       // rad/s
    float theta_ddot;      // rad/s^2
    float theta_dot_prev;

    ENC_Direction_t direction;

    uint32_t last_update_ms;
    uint32_t sample_time_ms;
} Encoder_HandleTypeDef;

void Encoder_Init(Encoder_HandleTypeDef *henc,
                  TIM_HandleTypeDef *htim,
                  uint32_t ppr,
                  uint32_t encoding_mode,
                  uint32_t sample_time_ms);

HAL_StatusTypeDef Encoder_Start(Encoder_HandleTypeDef *henc);
HAL_StatusTypeDef Encoder_Stop(Encoder_HandleTypeDef *henc);
void Encoder_Reset(Encoder_HandleTypeDef *henc);
uint8_t Encoder_Task(Encoder_HandleTypeDef *henc);

#ifdef __cplusplus
}
#endif

#endif
