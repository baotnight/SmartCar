#include "encoder_driver.h"

#include <cmath>

#include "board_config.h"
#include "encoder.h"

static Encoder g_encoder_left;
static Encoder g_encoder_right;
static int g_left_speed = 0;
static int g_right_speed = 0;
static double g_left_raw = 0.0;
static double g_right_raw = 0.0;
static bool g_encoder_ready = false;

/* 单拍异常值（上电首拍 full 极小）会放大成上百的速度，限幅到物理合理范围。 */
static double clamp_raw(double raw)
{
    if (raw > ENCODER_MAX_ABS_RAW) return ENCODER_MAX_ABS_RAW;
    if (raw < -ENCODER_MAX_ABS_RAW) return -ENCODER_MAX_ABS_RAW;
    return raw;
}

/**
 * @brief 初始化左右编码器。
 * @retval 0 成功。
 * @retval -1 失败。
 */
int Encoder_DriverInit(void)
{
    g_encoder_ready = false;
    g_left_speed = g_right_speed = 0;
    if (Encoder_Init(&g_encoder_left, ENCODER_LEFT_PWM_PIN,
                     ENCODER_LEFT_DIR_GPIO_PIN) != 0) {
        return -1;
    }
    if (Encoder_Init(&g_encoder_right, ENCODER_RIGHT_PWM_PIN,
                     ENCODER_RIGHT_DIR_GPIO_PIN) != 0) {
        Encoder_Close(&g_encoder_left);
        return -1;
    }
    g_left_speed = 0;
    g_right_speed = 0;
    g_encoder_ready = true;
    return 0;
}

/**
 * @brief 更新左右编码器速度。
 * @retval 无。
 */
void Encoder_Update(void)
{
    if (!g_encoder_ready) return;
    g_left_raw = clamp_raw(Encoder_UpdatePulse(&g_encoder_left));
    g_right_raw = clamp_raw(Encoder_UpdatePulse(&g_encoder_right));
    // 四舍五入而不是向零截断，减少低速时反馈长期显示为0并误触发堵转保护。
    g_left_speed = (int)std::lround(g_left_raw * ENCODER_LEFT_SPEED_SCALE);
    g_right_speed = (int)std::lround(g_right_raw * ENCODER_RIGHT_SPEED_SCALE);
}

/**
 * @brief 获取左编码器速度。
 * @retval 左编码器速度。
 */
int Encoder_GetLeftSpeed(void)
{
    return g_left_speed;
}

/**
 * @brief 获取右编码器速度。
 * @retval 右编码器速度。
 */
int Encoder_GetRightSpeed(void)
{
    return g_right_speed;
}

/**
 * @brief 获取左编码器未缩放的原始读数。
 * @retval 原始读数，方向由 DIR 引脚决定。
 */
double Encoder_GetLeftRaw(void)
{
    return g_left_raw;
}

/**
 * @brief 获取右编码器未缩放的原始读数。
 * @retval 原始读数，方向由 DIR 引脚决定。
 */
double Encoder_GetRightRaw(void)
{
    return g_right_raw;
}
