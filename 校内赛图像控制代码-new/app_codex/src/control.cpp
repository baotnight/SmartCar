#include "control.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <atomic>
#include <chrono>

#include "board_config.h"
#include "lane_tracking.h"
#include "encoder_driver.h"
#include "motor_driver.h"
#include "servo_driver.h"

#include "zf_driver_gpio.h"  //1.导入gpio_get_level(KEY_BEGIN)

#define MOTOR_CLOSED_LOOP false  // 电机闭环控制标志，如果编码器可用，则设为 true，否则为 false

#define ABS(x) ((x) > 0 ? (x) : -(x))

static PidController g_servo_pid; // 舵机 PID 
static std::atomic<int> g_running(0); // 运行标志
static std::atomic<int> g_turning_center(IMAGE_CENTER_X); // 最近可信转向中心
static std::atomic<int> g_vision_confidence(0);
static std::atomic<int64_t> g_last_valid_vision_ms(0);
static const int VISION_SLOW_TIMEOUT_MS = 80;
static const int VISION_STOP_TIMEOUT_MS = 200;

static int64_t Control_NowMs(void)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
#if MOTOR_CLOSED_LOOP
static PidController g_motorL_pid; // 左电机 PID
static PidController g_motorR_pid; // 右电机 PID
static volatile int g_motor_base_speed = 100; // 电机基础目标速度
#else
static volatile int g_motor_base_pwm = 2000;   // 开环控制 PWM 基础值
#endif
static int g_motor_diff_k = 3; // 电机差速因子

#define Key_Launch_Delay_MS     2000   //按下后等待发车时间（ms）
#define Key_Launch_Delay_Ticks  (Key_Launch_Delay_MS / CONTROL_PERIOD_MS) //折算成5ms控制周期次数

static int g_key_last_level = 1;     // 用于检测"按下"这个动作
static int g_key_pending = 0;        // 是否有一次按键按下正在延时等待发车
static int g_key_pending_ticks = 0;  // 本次等待已经过的控制周期数

/**
 * @brief 浮点数限幅函数
 */
static float clamp_float(float value, float min_value, float max_value)
{
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }
    return value;
}

/**
 * @brief 初始化 PID 控制器。
 * @param pid PID 控制器对象。
 * @param mode PID 类型。
 */
void Pid_Init(PidController *pid, PidMode mode)
{
    if(pid == NULL)
    {
        return;
    }
    memset(pid, 0, sizeof(*pid));
    pid->mode = mode;
    pid->dt = 0.005f;
    pid->output_limit = 0.0f;   // 默认不做输出限幅
    pid->integral_limit = 0.0f; // 默认不做积分限幅
}

/**
 * @brief 复位 PID 运行状态。
 * @param pid PID 控制器对象。
 */
void Pid_Reset(PidController *pid)
{
    if(pid == NULL)
    {
        return;
    }
    pid->target = 0.0f;
    pid->actual = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/**
 * @brief 计算位置式 PID。
 * @param pid PID 控制器对象。
 * @param target 目标值。
 * @param actual 反馈值。
 * @retval PID 输出值。
 */
float Pid_CalcPosition(PidController *pid, float target, float actual)
{
    if(pid == NULL)
    {
        return 0.0f;
    }

    float dt = (pid->dt > 0.000001f) ? pid->dt : 0.005f;
    // 赋值
    pid->target = target;
    pid->actual = actual;
    pid->error = target - actual;
    // 积分项计算
    pid->integral += pid->error * dt;
    // 积分限幅
    if(pid->integral_limit > 0.0f)
    {
        pid->integral = clamp_float(pid->integral, -pid->integral_limit, pid->integral_limit);
    }
    // 微分项计算
    float derivative = (pid->error - pid->last_error) / dt;
    // 相加得输出
    pid->output = pid->kp * pid->error + pid->ki * pid->integral + pid->kd * derivative;
    // 输出限幅
    if(pid->output_limit > 0.0f)
    {
        pid->output = clamp_float(pid->output, -pid->output_limit, pid->output_limit);
    }
    // 这次误差 -> 上次误差
    pid->last_error = pid->error;
    return pid->output;
}

/**
 * @brief 计算增量式 PID。
 * @param pid PID 控制器对象。
 * @param target 目标值。
 * @param actual 反馈值。
 * @retval PID 累加输出值。
 */
float Pid_CalcIncremental(PidController *pid, float target, float actual)
{
    if(pid == NULL)
    {
        return 0.0f;
    }
    float dt = (pid->dt > 0.000001f) ? pid->dt : 0.005f;
    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;
    pid->target = target;
    pid->actual = actual;
    pid->error = target - actual;
    float delta = pid->kp * (pid->error - pid->last_error)
                + pid->ki * pid->error * dt
                + pid->kd * (pid->error - 2.0f * pid->last_error + pid->prev_error) / dt;
    pid->output += delta;
    if(pid->integral_limit > 0.0f)
    {
        pid->output = clamp_float(pid->output, -pid->integral_limit, pid->integral_limit);
    }
    if(pid->output_limit > 0.0f)
    {
        pid->output = clamp_float(pid->output, -pid->output_limit, pid->output_limit);
    }
    return pid->output;
}

/**
 * @brief 初始化控制模块。
 */
void Control_Init(void)
{
    Pid_Init(&g_servo_pid, PID_POSITION);
    g_running = 0;
    g_turning_center = IMAGE_CENTER_X; // 将转向中心设为图像左右中心，保证一开始前轮朝前
    g_vision_confidence = 0;
    g_last_valid_vision_ms = 0;
    #if MOTOR_CLOSED_LOOP
    Pid_Init(&g_motorL_pid, PID_INCREMENTAL);
    Pid_Init(&g_motorR_pid, PID_INCREMENTAL);
    g_motorL_pid.output_limit = 4000.0f; // 舵机闭环输出限幅，影响加减速能力
    g_motorR_pid.output_limit = 4000.0f; // 舵机闭环输出限幅，影响加减速能力
    #else
    // g_motor_base_pwm = 2000;
    #endif
}

static void Control_UpdateKeyLaunch(void)
{
    int key_level = gpio_get_level(KEY_BEGIN);
    if(key_level == 0 && g_key_last_level == 1) // 检测到按下动作
    {
        g_key_pending = 1;
        g_key_pending_ticks = 0;
    }
    g_key_last_level = key_level;

    if(g_key_pending)
    {
        g_key_pending_ticks++;
        if(g_key_pending_ticks >= Key_Launch_Delay_Ticks)
        {
            g_key_pending = 0;
            g_key_pending_ticks = 0;
            Control_SetRunState(1); // 发车
        }
    }
}

/**
 * @brief 5ms 周期控制中断回调函数
 */
void Control_Update5ms(void)
{
    // 读取编码器
    Encoder_Update();
    // 发车按键扫描
    Control_UpdateKeyLaunch();
    const int64_t now = Control_NowMs();
    const int64_t last_valid = g_last_valid_vision_ms.load();
    const bool vision_fresh = last_valid != 0 && now - last_valid <= VISION_STOP_TIMEOUT_MS;
    // 看门狗位于控制线程：相机线程阻塞时仍能执行停车。故障后须重新发车。
    if(g_running.load() && !vision_fresh)
    {
        Control_SetRunState(0);
        printf("[Control] vision timeout, stopped\n");
    }
    if(vision_fresh) Control_ServoByTurningCenter(g_turning_center.load());
    static int log_divider = 0;
    if(++log_divider >= 20)
    {
        log_divider = 0;
        printf("center: %d, confidence: %d, servo: %d\n",
               g_turning_center.load(), g_vision_confidence.load(), (int)g_servo_pid.output);
    }
    // 运行标志为 0 时停车
    if(g_running == 0)
    {
        Motor_Stop();
        #if MOTOR_CLOSED_LOOP
        Pid_Reset(&g_motorL_pid);
        Pid_Reset(&g_motorR_pid);
        #endif
        return;
    }
    // 低可信/刚丢线时先减速；持续失效由上面的看门狗锁存停车。
    const int speed_percent = g_vision_confidence.load() >= 75 &&
        now - last_valid <= VISION_SLOW_TIMEOUT_MS ? 100 : 50;
    // 控制电机
    #if MOTOR_CLOSED_LOOP
    Control_MotorBySpeed(g_motor_base_speed * speed_percent / 100, g_servo_pid.output);
    #else
    Control_MotorByPwm(g_motor_base_pwm * speed_percent / 100, g_servo_pid.output);
    #endif
}

/**
 * @brief 设置车辆运行状态。
 * @param running 非 0 表示发车，0 表示停车。
 */
void Control_SetRunState(int running)
{
    if(running == 0)
    {
        // 收到停车指令时，取消还没到时的按键延时发车，避免 STOP 之后又被自动发车
        g_key_pending = 0;
        g_key_pending_ticks = 0;
    }
    g_running = (running != 0) ? 1 : 0;
}

/**
 * @brief 获取车辆运行状态。
 * @retval 非 0 表示运行，0 表示停止。
 */
int Control_IsRunning(void)
{
    return g_running;
}

/**
 * @brief 设置转向中心。
 * @param center 图像处理得到的转向中心。
 */
void Control_SetTurningCenter(int center)
{
    g_turning_center = center;
}

void Control_SetVisionState(int center, int confidence)
{
    if(confidence < 0) confidence = 0;
    if(confidence > 100) confidence = 100;
    if(confidence >= LANE_MIN_CONFIDENCE)
    {
        if(center < 0) center = 0;
        if(center >= LANE_IMAGE_WIDTH) center = LANE_IMAGE_WIDTH - 1;
        g_turning_center.store(center);
        g_last_valid_vision_ms.store(Control_NowMs());
    }
    g_vision_confidence.store(confidence);
}

/**
 * @brief 设置电机开环控制基础 PWM 值
 * @param pwm 基础 PWM 值
 */
void Control_SetMotorBasePwm(int pwm)
{
    #if !MOTOR_CLOSED_LOOP
    g_motor_base_pwm = pwm;
    #endif
}

/**
 * @brief 设置电机闭环控制基础速度
 * @param speed 基础速度
 */
void Control_SetMotorBaseSpeed(int speed)
{
    #if MOTOR_CLOSED_LOOP
    g_motor_base_speed = speed;
    #endif
}

/**
 * @brief 设置电机差速因子
 * @param diff_k 差速因子
 */
void Control_SetMotorDiff(int diff_k)
{
    if(diff_k < 0)
    {
        diff_k = 0;
    }
    if(diff_k > 20)
    {
        diff_k = 20;
    }
    g_motor_diff_k = diff_k;
}

/**
 * @brief 获取当前转向中心。
 * @retval 当前转向中心。
 */
int Control_GetTurningCenter(void)
{
    return g_turning_center;
}

/**
 * @brief 设置舵机 PID 参数。
 * @param kp 比例系数。
 * @param ki 积分系数。
 * @param kd 微分系数。
 */
void Control_SetServoPid(float kp, float ki, float kd)
{
    g_servo_pid.kp = kp;
    g_servo_pid.ki = ki;
    g_servo_pid.kd = kd;
}

/**
 * @brief 设置电机 PID 参数。
 * @param kp 比例系数。
 * @param ki 积分系数。
 * @param kd 微分系数。
 */
void Control_SetMotorPid(float kp, float ki, float kd)
{
    #if MOTOR_CLOSED_LOOP
    g_motorL_pid.kp = kp;
    g_motorL_pid.ki = ki;
    g_motorL_pid.kd = kd;

    g_motorR_pid.kp = kp;
    g_motorR_pid.ki = ki;
    g_motorR_pid.kd = kd;
    #endif
}

/**
 * @brief 根据转向中心计算并设置舵机输出。
 * @param center 图像处理得到的转向中心。
 */
void Control_ServoByTurningCenter(int center)
{
    float output = Pid_CalcPosition(&g_servo_pid, (float)center, (float)IMAGE_CENTER_X);
    // 舵机输出值 = 舵机中值 - 舵机 PID 输出值
    int servo_pulse = SERVO_MID_VALUE - (int)output;
    // 限幅
    if(servo_pulse > SERVO_MAX_VALUE)
    {
        servo_pulse = SERVO_MAX_VALUE;
    }
    if(servo_pulse < SERVO_MIN_VALUE)
    {
        servo_pulse = SERVO_MIN_VALUE;
    }
    // 调用舵机接口
    Servo_SetPulse((unsigned int)servo_pulse);
}

/**
 * @brief 电机开环控制
 * @param base_pwm PWM 基础值
 * @param servo_output 舵机输出值（用于计算差速）
 */
void Control_MotorByPwm(int base_pwm, float servo_output)
{
    #if !MOTOR_CLOSED_LOOP
    int diff_num = g_motor_diff_k * ABS((int)servo_output); // 差速中间变量
    // 差速限幅
    if(diff_num > 3000)
    {
        diff_num = 3000;
    }
    else if(diff_num < 0)
    {
        diff_num = 0;
    }
    // 应用差速
    int pwmL = base_pwm;
    int pwmR = base_pwm;
    if((int)servo_output < 0) // 左转
    {
        pwmR = (int)(pwmR * (10000 + diff_num) / 10000);
        pwmL = (int)(pwmL * (10000 - diff_num) / 10000);
    }
    else if((int)servo_output > 0) // 右转
    {
        pwmL = (int)(pwmL * (10000 + diff_num) / 10000);
        pwmR = (int)(pwmR * (10000 - diff_num) / 10000);
    }
    if(g_running)
    {
        Motor_SetPwm(pwmL, -pwmR); // 如果有电机转反了，就反转其符号
    }
    else // 停车时停止 PWM 输出，小车会惯性滑行。想要快速开环停车可以短暂输出一个负的 PWM 值
    {
        Motor_SetPwm(0, 0);
    }
    #endif
}

/**
 * @brief 电机闭环控制
 * @param target_speed 目标速度
 * @param servo_output 舵机输出值（用于计算差速）
 */
void Control_MotorBySpeed(int target_speed, float servo_output)
{
    #if MOTOR_CLOSED_LOOP
    int diff_num = g_motor_diff_k * ABS((int)servo_output); // 差速中间变量
    // 差速限幅
    if(diff_num > 3000)
    {
        diff_num = 3000;
    }
    else if(diff_num < 0)
    {
        diff_num = 0;
    }
    // 把差速作用到左右轮的目标速度上（内轮减速、外轮加速）
    int target_speed_l = target_speed;
    int target_speed_r = target_speed;
    if((int)servo_output < 0) // 左转: 右轮(外轮)加速, 左轮(内轮)减速
    {
        target_speed_r = (int)(target_speed_r * (10000 + diff_num) / 10000);
        target_speed_l = (int)(target_speed_l * (10000 - diff_num) / 10000);
    }
    else if((int)servo_output > 0) // 右转: 左轮(外轮)加速, 右轮(内轮)减速
    {
        target_speed_l = (int)(target_speed_l * (10000 + diff_num) / 10000);
        target_speed_r = (int)(target_speed_r * (10000 - diff_num) / 10000);
    }
    int pwmL = (int)Pid_CalcIncremental(&g_motorL_pid, (float)target_speed_l, (float)Encoder_GetLeftSpeed());
    int pwmR = (int)Pid_CalcIncremental(&g_motorR_pid, (float)target_speed_r, (float)Encoder_GetRightSpeed());
    //输出限幅, 保证不超出电机 PWM 允许范围
    if(pwmL > MOTOR_MAX_VALUE)
    {
        pwmL = MOTOR_MAX_VALUE;
    }
    else if(pwmL < -MOTOR_MAX_VALUE)
    {
        pwmL = -MOTOR_MAX_VALUE;
    }
    if(pwmR > MOTOR_MAX_VALUE)
    {
        pwmR = MOTOR_MAX_VALUE;
    }
    else if(pwmR < -MOTOR_MAX_VALUE)
    {
        pwmR = -MOTOR_MAX_VALUE;
    }
    if(g_running)
    {
        Motor_SetPwm(pwmL, -pwmR);
    }
    else // 停车: 停止输出并复位 PID, 避免下次发车时带着上一次的累加输出
    {
        Motor_SetPwm(0, 0);
        Pid_Reset(&g_motorL_pid);
        Pid_Reset(&g_motorR_pid);
    }
    #endif
}

/**
 * @brief 处理控制参数类指令。
 * @param command 解析后的上位机指令。
 * @retval 1 已处理。
 * @retval 0 不是本模块负责的指令。
 */
int Control_HandleCommand(const ProtocolCommand *command)
{
    if(command == NULL)
    {
        return 0;
    }

    if(strcmp(command->type, "SERVO_PID") == 0 && command->param_count >= 3) // 舵机 PID 设置指令
    {
        Control_SetServoPid((float)atof(command->params[0]), (float)atof(command->params[1]), (float)atof(command->params[2]));
        return 1;
    }

    if(strcmp(command->type, "MOTOR_BASE") == 0 && command->param_count >= 1) // 电机设置指令
    {
        #if MOTOR_CLOSED_LOOP
        g_motor_base_speed = atoi(command->params[0]);  // 闭环则设置基础目标速度
        #else
        g_motor_base_pwm = atoi(command->params[0]); // 开环则设置基础 PWM 值
        #endif
        return 1;
    }

    if(strcmp(command->type, "MOTOR_DIFF") == 0 && command->param_count >= 1)
    {
        Control_SetMotorDiff(atoi(command->params[0]));
        printf("[Control] motor diff k = %d\n", g_motor_diff_k);
        return 1;
    }

    return 0;
}
