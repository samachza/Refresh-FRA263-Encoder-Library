#include "encoder.h"

#define ENC_TWO_PI  6.28318530717958647692f

static int16_t Encoder_ReadCounter(Encoder_HandleTypeDef *henc)
{
    return (int16_t)__HAL_TIM_GET_COUNTER(henc->htim);
}

static float Encoder_WrapTo2Pi(float angle)
{
    while (angle >= ENC_TWO_PI)
    {
        angle -= ENC_TWO_PI;
    }

    while (angle < 0.0f)
    {
        angle += ENC_TWO_PI;
    }

    return angle;
}

static void Encoder_UpdateNow(Encoder_HandleTypeDef *henc, float dt_sec)
{
    int16_t current_counter = Encoder_ReadCounter(henc);
    int16_t diff = (int16_t)(current_counter - henc->last_counter);

    henc->delta_ticks = diff;
    henc->position_ticks += diff;
    henc->last_counter = current_counter;

    if (diff > 0)
    {
        henc->direction = ENC_DIR_CW;
    }
    else if (diff < 0)
    {
        henc->direction = ENC_DIR_CCW;
    }
    else
    {
        henc->direction = ENC_DIR_UNKNOWN;
    }

    henc->delta_theta = ((float)diff / henc->counts_per_rev) * ENC_TWO_PI;

    {
        float theta_unwrapped = ((float)henc->position_ticks / henc->counts_per_rev) * ENC_TWO_PI;
        henc->theta = Encoder_WrapTo2Pi(theta_unwrapped);
    }

    henc->theta_dot = henc->delta_theta / dt_sec;
    henc->theta_ddot = (henc->theta_dot - henc->theta_dot_prev) / dt_sec;
    henc->theta_dot_prev = henc->theta_dot;
}

void Encoder_Init(Encoder_HandleTypeDef *henc,
                  TIM_HandleTypeDef *htim,
                  uint32_t ppr,
                  uint32_t encoding_mode,
                  uint32_t sample_time_ms)
{
    if (henc == NULL || htim == NULL || ppr == 0U || encoding_mode == 0U || sample_time_ms == 0U)
    {
        return;
    }

    henc->htim = htim;

    henc->position_ticks = 0;
    henc->last_counter = Encoder_ReadCounter(henc);
    henc->delta_ticks = 0;

    henc->ppr = ppr;
    henc->encoding_mode = encoding_mode;
    henc->counts_per_rev = (float)(ppr * encoding_mode);

    henc->theta = 0.0f;
    henc->delta_theta = 0.0f;
    henc->theta_dot = 0.0f;
    henc->theta_ddot = 0.0f;
    henc->theta_dot_prev = 0.0f;

    henc->direction = ENC_DIR_UNKNOWN;

    henc->sample_time_ms = sample_time_ms;
    henc->last_update_ms = HAL_GetTick();
}

HAL_StatusTypeDef Encoder_Start(Encoder_HandleTypeDef *henc)
{
    if (henc == NULL || henc->htim == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_TIM_Encoder_Start(henc->htim, TIM_CHANNEL_ALL);
}

HAL_StatusTypeDef Encoder_Stop(Encoder_HandleTypeDef *henc)
{
    if (henc == NULL || henc->htim == NULL)
    {
        return HAL_ERROR;
    }

    return HAL_TIM_Encoder_Stop(henc->htim, TIM_CHANNEL_ALL);
}

void Encoder_Reset(Encoder_HandleTypeDef *henc)
{
    if (henc == NULL || henc->htim == NULL)
    {
        return;
    }

    __HAL_TIM_SET_COUNTER(henc->htim, 0);

    henc->position_ticks = 0;
    henc->last_counter = 0;
    henc->delta_ticks = 0;

    henc->theta = 0.0f;
    henc->delta_theta = 0.0f;
    henc->theta_dot = 0.0f;
    henc->theta_ddot = 0.0f;
    henc->theta_dot_prev = 0.0f;

    henc->direction = ENC_DIR_UNKNOWN;
    henc->last_update_ms = HAL_GetTick();
}

uint8_t Encoder_Task(Encoder_HandleTypeDef *henc)
{
    uint32_t now_ms;
    float dt_sec;

    if (henc == NULL || henc->htim == NULL)
    {
        return 0;
    }

    now_ms = HAL_GetTick();

    if ((now_ms - henc->last_update_ms) >= henc->sample_time_ms)
    {
        dt_sec = (float)(now_ms - henc->last_update_ms) / 1000.0f;
        henc->last_update_ms = now_ms;

        Encoder_UpdateNow(henc, dt_sec);
        return 1;
    }

    return 0;
}
