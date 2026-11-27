#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include <stdint.h>
#include <stddef.h>
#include "protocol.h"
#include "board_config.h"
#include "parking.h" // 共用单调时钟；不依赖编码器

/* 转向与动力调度在control.cpp/.h实现；下面三个开关支持编译时-D覆盖。
 * 开环默认MOTOR_BASE=2000：直道2000，普通弯1600，急弯/信息不足1300，特殊元素1400。
 * 编码器闭环默认MOTOR_BASE=10：低速即可验证起转，发车前仍可用MOTOR_BASE修改。
 * 所有档位先渐变，最后乘停车恢复比例；速度闭环使用同一档位比例。
 * 转向为视觉反馈两阶段修正，没有舵机实际角度传感器。 */
#ifndef CONTROL_TWO_STAGE_STEERING_ENABLE
#define CONTROL_TWO_STAGE_STEERING_ENABLE 1
#endif
#ifndef CONTROL_ADAPTIVE_PWM_ENABLE
#define CONTROL_ADAPTIVE_PWM_ENABLE       1
#endif
#ifndef CONTROL_LANE_PREVIEW_ENABLE
// 整车CMake已有OpenCV头路径，默认启用；无图像库的独立主机测试退化为中心偏差判断。
#if defined(IMAGE_ALGORITHM_ONLY) || __has_include(<opencv2/core.hpp>)
#define CONTROL_LANE_PREVIEW_ENABLE       1
#else
#define CONTROL_LANE_PREVIEW_ENABLE       0
#endif
#endif
#define CONTROL_STEER_FILTER_MS          25.0f
#define CONTROL_STEER_D_FILTER_MS        40.0f
#define CONTROL_STEER_D_REFERENCE_MS     20.0f // D按20ms归一化，兼容原6,0,2的数值量级
#define CONTROL_STEER_D_STEP_LIMIT       12.0f
#define CONTROL_STEER_DEADBAND_PX         1.0f
#define CONTROL_STEER_ENTRY_ERROR_PX      8.0f
#define CONTROL_STEER_ENTRY_OFFSET       60.0f // 舵机脉宽单位，首阶段最大偏移
#define CONTROL_STEER_RECHECK_MS         40
#define CONTROL_STEER_MAX_OFFSET        120.0f
#define CONTROL_STEER_OUT_RATE         1000.0f // 脉宽单位/秒，继续打方向
#define CONTROL_STEER_RETURN_RATE      1600.0f // 脉宽单位/秒，回正较快
#define CONTROL_STEER_RELIEF_GAIN          2.0f // 视觉偏差收敛时第二次减小转角
#define CONTROL_STEER_RELIEF_MAX_RATIO     0.35f
#define CONTROL_PWM_CURVE_RATIO           0.80f
#define CONTROL_PWM_SHARP_RATIO           0.65f
#define CONTROL_PWM_SPECIAL_RATIO         0.70f
#define CONTROL_PWM_START_RATIO           0.65f
#define CONTROL_PWM_STRAIGHT_CONFIRM_MS 250
#define CONTROL_PWM_CURVE_HOLD_MS       100
#define CONTROL_PWM_ACCEL_PER_SECOND   400.0f
#define CONTROL_PWM_DECEL_PER_SECOND  2000.0f
#define CONTROL_CURVE_ENTER_SCORE         8.0f
#define CONTROL_CURVE_EXIT_SCORE          4.0f
#define CONTROL_SHARP_ENTER_SCORE        20.0f

// 闭环目标使用Encoder_Get*Speed的原始单位，不是PWM，也不是m/s。
// 实测（2026-11-27 开环）：pwm≈1300~1600 时地面速度约 26~40，低于约1100基本停转，
// 所以目标必须落在 25~40 的“可持续区”；默认 30，首次试车不要沿用原PWM值2500/3000。
#ifndef CONTROL_SPEED_DEFAULT
#define CONTROL_SPEED_DEFAULT            40
#endif
#define CONTROL_SPEED_MAX               100
#define CONTROL_SPEED_ACCEL_PER_SECOND  20.0f
#define CONTROL_SPEED_DECEL_PER_SECOND  80.0f
#ifndef CONTROL_ADAPTIVE_SPEED_ENABLE
#define CONTROL_ADAPTIVE_SPEED_ENABLE     1
#endif
// 实测开环：1100~1300 之间速度从 ~6 跳到 ~30（静摩擦+齿轮箱死区），1300 以上只有缓慢变化。
// 因此增益不能大：在陡峭段 loop gain = KP × d(speed)/d(PWM) 很容易 >1 而振荡。
#define CONTROL_MOTOR_KP                 10.0f
#define CONTROL_MOTOR_KI                  4.0f
#define CONTROL_MOTOR_KD                  0.0f
#define CONTROL_MOTOR_GAIN_MAX       100000.0f
#define CONTROL_MOTOR_PWM_LIMIT       4000.0f
// 积分项单独贡献的最大PWM限幅，防止纯积分项吃满输出导致超调和积分饱和。
#define CONTROL_MOTOR_INTEGRAL_PWM_LIMIT 2000.0f
// 速度前馈按实测对象做一阶反模型：pwm ≈ 700 + 14×v（回放 tools/build_plant_map.py 生成的对象曲线得到）。
// 固定前馈在“低速目标”下必然偏离工作点，改成随目标变化，PID 只做微调。
#ifndef CONTROL_MOTOR_FF_BASE_PWM
#define CONTROL_MOTOR_FF_BASE_PWM      700.0f
#endif
#ifndef CONTROL_MOTOR_FF_PWM_PER_SPEED
#define CONTROL_MOTOR_FF_PWM_PER_SPEED  14.0f
#endif
// 起转补偿：起转瞬间至少给到该值（略高于实测门槛），达到确认速度后立即退出。
#define CONTROL_MOTOR_START_PWM        1800.0f
#define CONTROL_MOTOR_START_CONFIRM_MS    40
#define CONTROL_MOTOR_START_CONFIRM_RATIO 0.70f
#define CONTROL_MOTOR_START_RESTART_MS   100
#define CONTROL_MOTOR_START_LOW_RATIO    0.25f
// 左右速度均使用编码器原始单位。实测零点噪声 σ≈2.3 个速度单位，堵转下限取 3σ。
#define CONTROL_MOTOR_STALL_TIMEOUT_MS  2000
#define CONTROL_MOTOR_STALL_MIN_SPEED    3.0f
#define CONTROL_MOTOR_STALL_TARGET_RATIO 0.20f
#define CONTROL_MOTOR_REVERSE_CONFIRM_MS 100
#define CONTROL_MOTOR_REVERSE_MIN_PWM   200.0f
#define CONTROL_MOTOR_OVERSPEED_CONFIRM_MS 150
#define CONTROL_MOTOR_OVERSPEED_MARGIN      5.0f
#define CONTROL_MOTOR_OVERSPEED_RATIO       3.0f
#define CONTROL_MOTOR_START_PWM_RISE_PER_SECOND 6000.0f
#define CONTROL_MOTOR_PWM_RISE_PER_SECOND 2000.0f
// 反馈符号自校准：正输出必须对应正反馈。未标定时按“连续 N 拍两轮同号”定一次符号，
// 标定后若再出现反向则按真实故障停机。这样换线/接反也不会把闭环变成正反馈。
#ifndef CONTROL_MOTOR_SIGN_AUTOCAL
#define CONTROL_MOTOR_SIGN_AUTOCAL        1
#endif
#define CONTROL_MOTOR_SIGN_VOTE_TICKS     3   // 连续 3 拍（15ms）同号才认定
#define CONTROL_MOTOR_SIGN_MIN_SPEED      3   // 参与判定的最小速度幅值（速度单位）

enum ControlRoadMode {
    CONTROL_ROAD_ACQUIRE, CONTROL_ROAD_STRAIGHT, CONTROL_ROAD_CURVE,
    CONTROL_ROAD_SHARP, CONTROL_ROAD_SPECIAL, CONTROL_ROAD_STOP
};
struct ControlDriveStatus {
    uint64_t timestamp_ms = 0, frame_seq = 0;
    ControlRoadMode road_mode = CONTROL_ROAD_STOP;
    bool lane_valid = false, first_steering_stage = false;
    float near_center = IMAGE_CENTER_X, far_center = IMAGE_CENTER_X;
    float filtered_error = 0, curve_score = 0;
    float steering_target = 0, steering_applied = 0;
    int target_pwm = 0, applied_pwm = 0;
    int base_speed = 0, left_speed = 0, right_speed = 0;
    float speed_goal = 0, target_speed = 0, left_target = 0, right_target = 0;
    int left_pwm = 0, right_pwm = 0; // 两轮均按车身前进方向记正
    bool left_start_assist = true, right_start_assist = true;
    float motor_kp = 0, motor_ki = 0, motor_kd = 0;
    const char *motor_fault = "none";
};
// 线程安全读取已实际执行的控制快照；不需要修改main或上位机。
bool Control_GetDriveStatus(ControlDriveStatus *status);
int Control_FormatMotorStatus(char *out, size_t size);
#if PARKING_ENABLE
void Control_SetParkingVision(const ParkingVision &vision);
bool Control_GetParkingStatus(ParkingStatus *status);
bool Control_PopParkingEvent(ParkingEvent *event);
void Control_ResetParking(void);
#if ROUND2_MODEL_ENABLE
void Control_SetModelImagesReady(bool ready);
void Control_CompleteModelTask(unsigned run, unsigned ring, bool success);
#endif
#endif

/**
 * @brief PID 控制类型。
 */
typedef enum {
    PID_POSITION = 0,     // 位置式 PID
    PID_INCREMENTAL = 1   // 增量式 PID
} PidMode;

/**
 * @brief PID 控制器结构体。
 */
typedef struct {
    PidMode mode;        // PID 类型
    float kp;            // 比例系数
    float ki;            // 积分系数
    float kd;            // 微分系数
    float dt;            // 控制周期，单位秒
    float target;        // 目标值
    float actual;        // 反馈值
    float error;         // 本次误差
    float last_error;    // 上一次误差
    float prev_error;    // 上上次误差
    float integral;      // 位置式 PID 积分项
    float output;        // PID 输出
    float output_limit;  // 输出限幅，0 表示不限幅
    float integral_limit;// 积分限幅，0 表示不限幅
} PidController;


void Pid_Init(PidController *pid, PidMode mode);
void Pid_Reset(PidController *pid);
float Pid_CalcPosition(PidController *pid, float target, float actual);
float Pid_CalcIncremental(PidController *pid, float target, float actual);
void Control_Init(void);
void Control_Update5ms(void);
void Control_SetRunState(int running);
int Control_IsRunning(void);
void Control_SetTurningCenter(int center);
int Control_GetTurningCenter(void);
void Control_SetMotorBasePwm(int pwm);
void Control_SetMotorBaseSpeed(int speed);
void Control_SetServoPid(float kp, float ki, float kd);
void Control_SetMotorPid(float kp, float ki, float kd);
void Control_ServoByTurningCenter(int center);
void Control_MotorByPwm(int base_pwm, float servo_output);
int Control_HandleCommand(const ProtocolCommand *command);
void Control_MotorBySpeed(float target_speed, float servo_output);
void Control_SetMotorDiff(int diff_k); 

#endif /* APP_CONTROL_H */





