#include "encoder_driver.h"

#include <chrono>
#include <cmath>

#include "board_config.h"
#include "encoder.h"

using EncoderClock = std::chrono::steady_clock;

struct EncoderFeedback {
    double raw = 0.0;
    double last_magnitude = 0.0;
    EncoderClock::time_point last_period_change{};
    int speed = 0;
};

static constexpr auto ENCODER_PERIOD_TIMEOUT = std::chrono::milliseconds(350);
static Encoder g_encoder_left;
static Encoder g_encoder_right;
static EncoderFeedback g_left_feedback;
static EncoderFeedback g_right_feedback;
static bool g_encoder_ready = false;

static void UpdateFeedback(Encoder &encoder, EncoderFeedback &feedback,
                           double scale, EncoderClock::time_point now)
{
    feedback.raw = Encoder_UpdatePulse(&encoder);
    feedback.speed = 0;
    const double magnitude = std::abs(feedback.raw);
    if (!(magnitude > 0.0 && magnitude <= ENCODER_MAX_ABS_RAW)) return;

    // 完整周期寄存器可能保留上一次捕获值。方向 GPIO 单独变化不能刷新周期。
    if (magnitude != feedback.last_magnitude) {
        feedback.last_magnitude = magnitude;
        feedback.last_period_change = now;
    }
    if (now - feedback.last_period_change >= ENCODER_PERIOD_TIMEOUT) return;

    feedback.speed = static_cast<int>(std::lround(feedback.raw * scale));
}

/**
 * @brief 初始化左右编码器。
 * @retval 0 成功。
 * @retval -1 失败。
 */
int Encoder_DriverInit(void)
{
    g_encoder_ready = false;
    g_left_feedback = {};
    g_right_feedback = {};
    if (Encoder_Init(&g_encoder_left, ENCODER_LEFT_PWM_PIN,
                     ENCODER_LEFT_DIR_GPIO_PIN) != 0) {
        return -1;
    }
    if (Encoder_Init(&g_encoder_right, ENCODER_RIGHT_PWM_PIN,
                     ENCODER_RIGHT_DIR_GPIO_PIN) != 0) {
        Encoder_Close(&g_encoder_left);
        return -1;
    }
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
    const auto now = EncoderClock::now();
    UpdateFeedback(g_encoder_left, g_left_feedback, ENCODER_LEFT_SPEED_SCALE, now);
    UpdateFeedback(g_encoder_right, g_right_feedback, ENCODER_RIGHT_SPEED_SCALE, now);
}

/**
 * @brief 获取左编码器速度。
 * @retval 左编码器速度。
 */
int Encoder_GetLeftSpeed(void)
{
    return g_left_feedback.speed;
}

/**
 * @brief 获取右编码器速度。
 * @retval 右编码器速度。
 */
int Encoder_GetRightSpeed(void)
{
    return g_right_feedback.speed;
}

/**
 * @brief 获取左编码器未缩放的原始读数。
 * @retval 原始读数，方向由 DIR 引脚决定。
 */
double Encoder_GetLeftRaw(void)
{
    return g_left_feedback.raw;
}

/**
 * @brief 获取右编码器未缩放的原始读数。
 * @retval 原始读数，方向由 DIR 引脚决定。
 */
double Encoder_GetRightRaw(void)
{
    return g_right_feedback.raw;
}
