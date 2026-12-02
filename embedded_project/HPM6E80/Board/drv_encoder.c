#include "drv_encoder.h"

#include "bsp_api.h"
#include "encoder_mt6816.h"
#include "servo_board.h"

#define TWO_PI_F (6.28318530718f)

#define ENC_OPT_DIR_INVERT_MASK  (0x01U)

static bool s_encoder_ready;
static uint32_t s_sample_fail_cnt;

static uint8_t s_options;
static uint32_t s_single_res = PMSM_MOTOR_ENC_LINE_ORG;
static uint32_t s_single_res_real = PMSM_MOTOR_ENC_LINE_P_N;
static uint32_t s_single_less_factor = 1U;
static uint32_t s_multi_res = PMSM_MOTOR_ENC_MULTI_LINE_P_N;

static volatile uint32_t s_single_cnt;
static volatile int64_t s_multi_turns;
static volatile bool s_zero_crossing_state;
static bool s_is_first_read = true;
static uint32_t s_pos_last;

bool drv_encoder_init(void)
{
    s_encoder_ready = encoder_mt6816_init();
    s_is_first_read = true;
    s_zero_crossing_state = false;
    s_pos_last = 0U;
    s_single_cnt = 0U;
    s_multi_turns = 0;
    return s_encoder_ready;
}

void drv_encoder_set_config(ENCODER_ID id, uint8_t options,
                            uint32_t single_res, uint32_t single_res_real, uint32_t multi_res)
{
    if (id != ENCODER_ID_MOTOR)
    {
        return;
    }
    s_options = options;
    if (single_res > 0U)
    {
        s_single_res = single_res;
    }
    if (single_res_real > 0U)
    {
        s_single_res_real = single_res_real;
        s_single_less_factor = (s_single_res >= s_single_res_real) ? (s_single_res / s_single_res_real) : 1U;
        if (s_single_less_factor == 0U)
        {
            s_single_less_factor = 1U;
        }
    }
    s_multi_res = multi_res;
    s_is_first_read = true;
    s_zero_crossing_state = false;
}

void drv_encoder_sample(void)
{
    uint16_t raw = 0U;
    float abs_theta = 0.0f;
    uint32_t res_real;
    uint32_t cnt;
    int64_t turns = 0;

    if (!s_encoder_ready)
    {
        return;
    }
    /* 单帧失败不清状态：缓存保留上一次有效角度，连续失效由上层保护处理。 */
    if (!encoder_mt6816_sample())
    {
        s_sample_fail_cnt++;
        return;
    }
    if (!encoder_mt6816_get_cached_raw(&raw))
    {
        return;
    }

    res_real = (s_single_res_real > 0U) ? s_single_res_real : PMSM_MOTOR_ENC_LINE_P_N;
    cnt = (uint32_t)raw / s_single_less_factor;
    if (cnt >= res_real)
    {
        cnt %= res_real;
    }

    if (encoder_mt6816_get_cached_abs_theta_rad(&abs_theta))
    {
        turns = (int64_t)(abs_theta / TWO_PI_F);
    }

    if ((s_options & ENC_OPT_DIR_INVERT_MASK) != 0U)
    {
        cnt = (res_real - 1U) - cnt;
        turns = -turns;
    }

    s_single_cnt = cnt;
    s_multi_turns = turns;

    if (s_is_first_read)
    {
        s_is_first_read = false;
        s_pos_last = cnt;
    }
    else
    {
        int32_t delta = (int32_t)cnt - (int32_t)s_pos_last;
        if (delta < 0)
        {
            delta = -delta;
        }
        if ((uint32_t)delta > (res_real >> 1U))
        {
            s_zero_crossing_state = true;
        }
        s_pos_last = cnt;
    }
}

uint32_t drv_encoder_get_fail_count(void)
{
    return s_sample_fail_cnt;
}

uint32_t drv_encoder_get_cnt(ENCODER_ID id)
{
    if (id != ENCODER_ID_MOTOR || !s_encoder_ready)
    {
        return 0U;
    }
    return s_single_cnt;
}

int64_t drv_encoder_get_turns(ENCODER_ID id)
{
    if (id != ENCODER_ID_MOTOR || !s_encoder_ready)
    {
        return 0;
    }
    return s_multi_turns;
}

bool drv_encoder_get_state(ENCODER_ID id)
{
    return (id == ENCODER_ID_MOTOR) && s_encoder_ready && encoder_mt6816_feedback_ok();
}

uint8_t drv_encoder_get_type(ENCODER_ID id)
{
    return (id == ENCODER_ID_MOTOR) ? ENCODER_TYPE_ABS_SPI_MT68XX : ENCODER_TYPE_NONE;
}

bool drv_encoder_get_zero_crossing_state(ENCODER_ID id)
{
    ENCODER_ID real_id = id;
    uint32_t irq_state;
    bool crossed;

    if ((id == ENCODER_ID_LOAD) && (drv_encoder_get_type(id) == ENCODER_TYPE_NONE))
    {
        real_id = ENCODER_ID_MOTOR;
    }
    if (real_id != ENCODER_ID_MOTOR || !s_encoder_ready)
    {
        return false;
    }

    irq_state = bsp_irq_save();
    crossed = s_zero_crossing_state;
    s_zero_crossing_state = false;
    bsp_irq_restore(irq_state);
    return crossed;
}
