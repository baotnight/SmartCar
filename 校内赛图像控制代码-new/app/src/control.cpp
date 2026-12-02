#include "control.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <atomic>
#include <mutex>
#include <cmath>
#include <algorithm>
#include <cerrno>
#if ENCODER_LOG_ENABLE
#include <chrono>
#include <condition_variable>
#include <string>
#include <thread>
#include <vector>
#endif
#if CONTROL_LANE_PREVIEW_ENABLE
#include "image.h"
#endif

#include "board_config.h"
// 恢复编码器速度反馈；ENCODER_ENABLE=0仍支持原开环。
#if ENCODER_ENABLE
#include "encoder_driver.h"
#endif
#include "motor_driver.h"
#include "servo_driver.h"
#include "vehicle_comm.h"

#include "zf_driver_gpio.h"  //1.导入gpio_get_level(KEY_BEGIN)

#if MOTOR_CLOSED_LOOP && !ENCODER_ENABLE
#error "Motor closed loop requires ENCODER_ENABLE=1 and working encoders"
#endif
#if MOTOR_CLOSED_LOOP
static_assert(MOTOR_CLOSED_LOOP_LEFT_POLARITY == -1 || MOTOR_CLOSED_LOOP_LEFT_POLARITY == 1,
              "Left motor polarity must be -1 or 1");
static_assert(MOTOR_CLOSED_LOOP_RIGHT_POLARITY == -1 || MOTOR_CLOSED_LOOP_RIGHT_POLARITY == 1,
              "Right motor polarity must be -1 or 1");
#endif

#define ABS(x) ((x) > 0 ? (x) : -(x))

static PidController g_servo_pid; // 舵机 PID 
static std::atomic<int> g_running{0}; // 发车许可，与停车状态机的临停分开
static std::atomic<int> g_turning_center{IMAGE_CENTER_X};
#if MOTOR_CLOSED_LOOP
static PidController g_motorL_pid; // 左电机 PID
static PidController g_motorR_pid; // 右电机 PID
static std::atomic<int> g_motor_base_speed{CONTROL_SPEED_DEFAULT};
static float g_requested_motor_kp=CONTROL_MOTOR_KP,g_requested_motor_ki=CONTROL_MOTOR_KI;
static float g_requested_motor_kd=CONTROL_MOTOR_KD;
static unsigned g_motor_gain_version=0,g_motor_applied_version=0;
static float g_ramped_speed=0,g_speed_goal=0,g_applied_speed=0;
static float g_left_target=0,g_right_target=0;
// 由控制线程更新。故障保持到复位，轮速恢复后也不会自行启动。
static const char *g_motor_fault = nullptr;
struct WheelMotionState {
    bool assist_active = true;
    bool launch_sample_taken = false;
    double launch_invalid_raw = 0.0;
    uint64_t moving_since_ms = 0, stall_since_ms = 0, invalid_since_ms = 0;
    uint64_t reverse_since_ms = 0, last_reverse_ms = 0, overspeed_since_ms = 0;
    int pwm_before_cut = 0;
};
static WheelMotionState g_left_motion, g_right_motion;
static int g_left_samples[3]{}, g_right_samples[3]{};
static unsigned g_feedback_sample = 0;
static double g_left_raw = 0.0, g_right_raw = 0.0;
#else
static std::atomic<int> g_motor_base_pwm{2000}; // 开环基准/直道PWM上限
#endif
static std::atomic<int> g_motor_diff_k{3};

struct MotionVision {
    uint64_t seq=0, timestamp_ms=0;
    int center=IMAGE_CENTER_X;
    float near_center=IMAGE_CENTER_X, far_center=IMAGE_CENTER_X, bend=0, heading=0;
    bool valid=false, special=false, obstacle=false, blocked=false;
};
static std::mutex g_motion_mutex;
static MotionVision g_motion_vision;
static ControlDriveStatus g_drive_status;
static float g_requested_kp=0,g_requested_ki=0,g_requested_kd=0;
static unsigned g_gain_version=0,g_applied_gain_version=0;
static std::atomic<bool> g_special_element{false};
// 以下运行状态仅由控制线程访问；图像线程只提交MotionVision快照。
static MotionVision g_control_vision;
static uint64_t g_motion_tick_ms=0,g_last_frame_ms=0,g_last_frame_seq=0;
static uint64_t g_turn_entry_ms=0,g_turn_entry_seq=0,g_straight_since_ms=0,g_curve_until_ms=0;
static bool g_servo_has_frame=false,g_straight_pending=false,g_drive_was_moving=false;
static bool g_first_stage_active=false;
static int g_turn_direction=0;
static float g_filtered_error=0,g_filtered_derivative=0,g_steer_target=0,g_steer_applied=0;
static float g_motion_dt=0.005f,g_ramped_pwm=0,g_target_pwm=0,g_last_motor_pwm=0;
static ControlRoadMode g_road_mode=CONTROL_ROAD_ACQUIRE;
static float g_curve_score=0;
static int g_left_feedback=0,g_right_feedback=0,g_left_pwm=0,g_right_pwm=0;

bool Control_GetDriveStatus(ControlDriveStatus *status)
{
    if(!status) return false;
    std::lock_guard<std::mutex> lock(g_motion_mutex);
    *status=g_drive_status;return true;
}

int Control_FormatMotorStatus(char *out, size_t size)
{
    if(!out || !size) return -1;
    ControlDriveStatus s; Control_GetDriveStatus(&s);
    const char *roads[]={"ACQUIRE","STRAIGHT","CURVE","SHARP","SPECIAL","STOP"};
    const int mode=std::max(0,std::min(5,(int)s.road_mode));
    const int n=snprintf(out,size,
        "MOTOR_STATUS;closed_loop=%d;encoder=%d;unit=%s;timestamp_ms=%llu;running=%d;road=%s;"
        "base_speed=%d;speed_goal=%.2f;target_speed=%.2f;left_target=%.2f;right_target=%.2f;"
        "left_speed=%d;right_speed=%d;assist_l=%d;assist_r=%d;pwm_l=%d;pwm_r=%d;"
        "kp=%.3f;ki=%.3f;kd=%.3f;speed_min=%d;speed_max=%d;pwm_max=%d;fault=%s",
        MOTOR_CLOSED_LOOP,ENCODER_ENABLE,MOTOR_CLOSED_LOOP ? "encoder" : "PWM",
        (unsigned long long)s.timestamp_ms,Control_IsRunning(),roads[mode],s.base_speed,
        s.speed_goal,s.target_speed,s.left_target,s.right_target,s.left_speed,s.right_speed,
        s.left_start_assist,s.right_start_assist,
        s.left_pwm,s.right_pwm,s.motor_kp,s.motor_ki,s.motor_kd,
        MOTOR_CLOSED_LOOP ? CONTROL_SPEED_MIN : 0,
        MOTOR_CLOSED_LOOP ? CONTROL_SPEED_MAX : MOTOR_MAX_VALUE,
        MOTOR_CLOSED_LOOP ? CONTROL_MOTOR_PWM_LIMIT : MOTOR_MAX_VALUE,s.motor_fault);
    return n>=0 && (size_t)n<size ? n : -1;
}

static float MotionClamp(float value,float low,float high)
{ return std::max(low,std::min(high,value)); }
static float MotionApproach(float value,float target,float step)
{ return value+MotionClamp(target-value,-step,step); }

static void Control_PublishDrive(uint64_t now_ms)
{
    ControlDriveStatus s;
    s.timestamp_ms=now_ms;s.frame_seq=g_control_vision.seq;s.road_mode=g_road_mode;
    s.lane_valid=g_control_vision.valid && g_control_vision.seq && now_ms>=g_control_vision.timestamp_ms &&
        now_ms-g_control_vision.timestamp_ms<=200;s.near_center=g_control_vision.near_center;
    s.far_center=g_control_vision.far_center;s.filtered_error=g_filtered_error;s.curve_score=g_curve_score;
    s.steering_target=g_steer_target;s.steering_applied=g_steer_applied;
    s.first_steering_stage=g_first_stage_active;
    s.target_pwm=(int)g_target_pwm;s.applied_pwm=(int)g_last_motor_pwm;
    s.left_speed=g_left_feedback;s.right_speed=g_right_feedback;
    s.left_pwm=g_left_pwm;s.right_pwm=g_right_pwm;
#if MOTOR_CLOSED_LOOP
    s.left_start_assist=g_left_motion.assist_active;s.right_start_assist=g_right_motion.assist_active;
    s.base_speed=g_motor_base_speed.load();s.speed_goal=g_speed_goal;s.target_speed=g_applied_speed;
    s.left_target=g_left_target;s.right_target=g_right_target;
    s.motor_kp=g_motorL_pid.kp;s.motor_ki=g_motorL_pid.ki;s.motor_kd=g_motorL_pid.kd;
    if(g_motor_fault) s.motor_fault=g_motor_fault;
#endif
    std::lock_guard<std::mutex> lock(g_motion_mutex);g_drive_status=s;
}

static void Control_UpdateRoad(uint64_t now_ms)
{
    const bool fresh=g_control_vision.seq && now_ms>=g_control_vision.timestamp_ms &&
        now_ms-g_control_vision.timestamp_ms<=200;
    g_curve_score=std::max(std::fabs(g_filtered_error),
        std::max(g_control_vision.bend,g_control_vision.heading*0.5f));
    if(!fresh || !g_control_vision.valid) {
        g_road_mode=CONTROL_ROAD_ACQUIRE;g_straight_pending=false;return;
    }
    if(g_control_vision.special || g_special_element.load() || g_control_vision.obstacle) {
        g_road_mode=CONTROL_ROAD_SPECIAL;g_straight_pending=false;
        g_curve_until_ms=now_ms+CONTROL_PWM_CURVE_HOLD_MS;return;
    }
    if(g_curve_score>=CONTROL_SHARP_ENTER_SCORE || std::fabs(g_steer_applied)>=100) {
        g_road_mode=CONTROL_ROAD_SHARP;g_straight_pending=false;
        g_curve_until_ms=now_ms+CONTROL_PWM_CURVE_HOLD_MS;return;
    }
    if(g_curve_score>=CONTROL_CURVE_ENTER_SCORE) {
        g_road_mode=CONTROL_ROAD_CURVE;g_straight_pending=false;
        g_curve_until_ms=now_ms+CONTROL_PWM_CURVE_HOLD_MS;return;
    }
    const bool straight=g_curve_score<=CONTROL_CURVE_EXIT_SCORE && std::fabs(g_steer_applied)<25;
    if(!straight || now_ms<g_curve_until_ms) {
        g_straight_pending=false;
        if(g_road_mode==CONTROL_ROAD_STRAIGHT) g_road_mode=CONTROL_ROAD_CURVE;
        return;
    }
    if(!g_straight_pending) {g_straight_pending=true;g_straight_since_ms=now_ms;}
    unsigned confirm_ms=CONTROL_PWM_STRAIGHT_CONFIRM_MS;
    uint64_t confirm_sample_ms=now_ms;
#if MOTOR_CLOSED_LOOP && CONTROL_ADAPTIVE_SPEED_ENABLE
    if(g_motor_base_speed.load()>CONTROL_SPEED_CURVE_MAX) {
        confirm_ms=CONTROL_SPEED_FAST_STRAIGHT_CONFIRM_MS;
        confirm_sample_ms=g_control_vision.timestamp_ms;
    }
#endif
    if(confirm_sample_ms>=g_straight_since_ms &&
       confirm_sample_ms-g_straight_since_ms>=confirm_ms) {
        g_road_mode=CONTROL_ROAD_STRAIGHT;
        g_turn_direction=0;g_first_stage_active=false; // 下一个同向弯也重新经过首阶段
    }
}

#if !MOTOR_CLOSED_LOOP
static int Control_AdaptiveBasePwm(int base_pwm)
{
    const float base=(float)std::max(0,std::min(MOTOR_MAX_VALUE,base_pwm));
#if CONTROL_ADAPTIVE_PWM_ENABLE
    float ratio=CONTROL_PWM_SHARP_RATIO;
    if(g_road_mode==CONTROL_ROAD_STRAIGHT) ratio=1.0f;
    else if(g_road_mode==CONTROL_ROAD_CURVE) ratio=CONTROL_PWM_CURVE_RATIO;
    else if(g_road_mode==CONTROL_ROAD_SPECIAL) ratio=CONTROL_PWM_SPECIAL_RATIO;
    if(g_control_vision.obstacle) ratio=std::min(ratio,OBSTACLE_SPEED_RATIO);
    g_target_pwm=base*MotionClamp(ratio,0.0f,1.0f);
    if(base<=0) {g_ramped_pwm=0;g_target_pwm=0;return 0;}
    if(!g_drive_was_moving) g_ramped_pwm=std::min(g_target_pwm,base*CONTROL_PWM_START_RATIO);
    const float rate=g_target_pwm>g_ramped_pwm ? CONTROL_PWM_ACCEL_PER_SECOND : CONTROL_PWM_DECEL_PER_SECOND;
    g_ramped_pwm=MotionApproach(g_ramped_pwm,g_target_pwm,rate*g_motion_dt);
    g_ramped_pwm=MotionClamp(g_ramped_pwm,0.0f,base);g_drive_was_moving=true;
    return (int)g_ramped_pwm;
#else
    g_target_pwm=g_ramped_pwm=base;g_drive_was_moving=true;return (int)base;
#endif
}
#endif

#if MOTOR_CLOSED_LOOP
static void ResetSpeedOutput()
{
    g_ramped_speed = g_speed_goal = g_applied_speed = 0;
    g_left_target = g_right_target = 0;
    g_left_pwm = g_right_pwm = 0;
    g_last_motor_pwm = 0;
    g_left_motion = WheelMotionState{};
    g_right_motion = WheelMotionState{};
    Pid_Reset(&g_motorL_pid);
    Pid_Reset(&g_motorR_pid);
}

static bool Control_FastStraight()
{
    return CONTROL_ADAPTIVE_SPEED_ENABLE && g_road_mode==CONTROL_ROAD_STRAIGHT &&
        g_speed_goal>CONTROL_SPEED_CURVE_MAX;
}

static float Control_AdaptiveBaseSpeed(int base_speed)
{
    const float base=(float)std::max(0,std::min(CONTROL_SPEED_MAX,base_speed));
    g_speed_goal=base;
#if CONTROL_ADAPTIVE_SPEED_ENABLE
    const float sharp_goal=std::min(base*CONTROL_PWM_SHARP_RATIO,CONTROL_SPEED_SHARP_MAX);
    if(g_road_mode==CONTROL_ROAD_CURVE)
        g_speed_goal=std::min(base*CONTROL_PWM_CURVE_RATIO,CONTROL_SPEED_CURVE_MAX);
    else if(g_road_mode==CONTROL_ROAD_SPECIAL)
        g_speed_goal=std::min(base*CONTROL_PWM_SPECIAL_RATIO,CONTROL_SPEED_SPECIAL_MAX);
    else if(g_road_mode!=CONTROL_ROAD_STRAIGHT)
        g_speed_goal=sharp_goal;
    // 急弯和障碍可以叠加在特殊元素上，取最低目标。
    if(g_curve_score>=CONTROL_SHARP_ENTER_SCORE || std::fabs(g_steer_applied)>=100)
        g_speed_goal=std::min(g_speed_goal,sharp_goal);
    if(g_control_vision.obstacle)
        g_speed_goal=std::min({g_speed_goal,base*OBSTACLE_SPEED_RATIO,CONTROL_SPEED_OBSTACLE_MAX});
#endif
    const bool fast_straight=Control_FastStraight();
    if(fast_straight && !g_left_motion.assist_active && !g_right_motion.assist_active) {
        // 两轮都已起转，确认直道后同一拍切到高速目标。
        g_ramped_speed=g_speed_goal;
        return g_ramped_speed;
    }
    const float target=fast_straight ? CONTROL_SPEED_CURVE_MAX : g_speed_goal;
    const float rate=target>g_ramped_speed ? CONTROL_SPEED_ACCEL_PER_SECOND : CONTROL_SPEED_DECEL_PER_SECOND;
    if(base<=0) g_ramped_speed=0;
    else g_ramped_speed=MotionApproach(g_ramped_speed,target,rate*g_motion_dt);
    return g_ramped_speed;
}
#endif

#define Key_Launch_Delay_MS     2000   //按下后等待发车时间（ms）
#define Key_Launch_Delay_Ticks  (Key_Launch_Delay_MS / CONTROL_PERIOD_MS) //折算成5ms控制周期次数

#if !PARKING_ENABLE
static int g_key_last_level = 1;     // 用于检测"按下"这个动作
static int g_key_pending = 0;        // 是否有一次按键按下正在延时等待发车
static int g_key_pending_ticks = 0;  // 本次等待已经过的控制周期数
#else
static_assert(std::atomic<int>::is_always_lock_free && std::atomic<bool>::is_always_lock_free,
              "signal stop requires lock-free atomics");
static ParkingController g_parking;
static std::mutex g_parking_vision_mutex;
static ParkingVision g_parking_vision;
static std::mutex g_parking_status_mutex;
static ParkingStatus g_parking_status;
static ParkingEvent g_parking_events[64];
static size_t g_event_begin = 0, g_event_size = 0;
static unsigned g_event_dropped = 0;
static std::atomic<int> g_parking_switch_requested{-1};
static std::atomic<bool> g_parking_query_requested{false};
static std::atomic<bool> g_stop_requested{false};
static std::atomic<bool> g_start_requested{false};
static std::atomic<bool> g_reset_requested{false};
static std::atomic<bool> g_launch_pending{false};
static uint64_t g_launch_due_ms = 0;

struct DebouncedParkingKey {
    int stable = 1, candidate = -1;
    uint64_t since_ms = 0;
    bool Pressed(const char *path, uint64_t now_ms) {
        const int raw = gpio_get_level(path);
        const int level = (raw == 0 || raw == '0') ? 0 : (raw == 1 || raw == '1') ? 1 : -1;
        if(level < 0) { candidate = -1; return false; }
        if(level != candidate) { candidate = level; since_ms = now_ms; return false; }
        if(level != stable && now_ms - since_ms >= 30) {
            stable = level;
            return stable == 0;
        }
        return false;
    }
};
static DebouncedParkingKey g_begin_key, g_reset_key;

#if ROUND2_MODEL_ENABLE
static std::atomic<bool> g_model_images_ready{false};
struct ModelCompletion {unsigned run=0,ring=0;bool success=false,ready=false;};
static ModelCompletion g_model_completion;
static std::mutex g_model_completion_mutex;
void Control_SetModelImagesReady(bool ready) { g_model_images_ready=ready; }
void Control_CompleteModelTask(unsigned run, unsigned ring, bool success)
{
    std::lock_guard<std::mutex> lock(g_model_completion_mutex);
    g_model_completion={run,ring,success,true};
}
#endif

void Control_SetParkingVision(const ParkingVision &vision)
{
    std::lock_guard<std::mutex> lock(g_parking_vision_mutex);
    g_parking_vision = vision;
    g_special_element=vision.ring_found || vision.zebra || vision.cross_candidate || vision.cross_active;
}

bool Control_GetParkingStatus(ParkingStatus *status)
{
    if(!status) return false;
    std::lock_guard<std::mutex> lock(g_parking_status_mutex);
    *status = g_parking_status; return true;
}
bool Control_PopParkingEvent(ParkingEvent *event)
{
    if(!event) return false;
    std::lock_guard<std::mutex> lock(g_parking_status_mutex);
    if(!g_event_size) return false;
    *event = g_parking_events[g_event_begin];
    g_event_begin = (g_event_begin + 1) % 64; --g_event_size; return true;
}
static void Control_PublishParking(uint64_t now_ms)
{
    std::lock_guard<std::mutex> lock(g_parking_status_mutex);
    g_parking_status = g_parking.Status(now_ms);
    ParkingEvent event;
    while(g_parking.PopEvent(&event)) {
        if(g_event_size == 64) { g_event_begin = (g_event_begin + 1) % 64; --g_event_size; ++g_event_dropped; }
        event.dropped_events += g_event_dropped;
        g_parking_events[(g_event_begin + g_event_size) % 64] = event; ++g_event_size;
    }
}
void Control_ResetParking(void) { g_reset_requested = true; }

static void Control_UpdateParkingLaunch(uint64_t now_ms)
{
    const bool begin = g_begin_key.Pressed(KEY_BEGIN, now_ms);
    const bool reset = g_reset_key.Pressed(KEY_RESET, now_ms);
    if(g_stop_requested.exchange(false)) {
        g_start_requested = false;
        g_reset_requested = false;
        g_launch_pending = false;
        g_running = 0;
        g_parking.Cancel(now_ms);
        return;
    }
    const bool reset_request = g_reset_requested.exchange(false);
    if(reset || reset_request) {
        if(!g_running && !g_launch_pending) {
            g_parking.Reset();
#if MOTOR_CLOSED_LOOP
            g_motor_fault = nullptr;
#endif
            g_parking.Report(now_ms, "reset", "ready");
            g_start_requested = false;
            printf("[Parking] reset, ready for next launch\n");
        } else g_parking.Report(now_ms, "command_rejected", "reset_requires_idle");
        return;
    }
    const bool start_request = g_start_requested.exchange(false);
    if((begin || start_request) && !g_running && !g_launch_pending &&
       g_parking.State() == PARKING_IDLE) {
#if MOTOR_CLOSED_LOOP
        if(g_motor_fault) {
            g_parking.Report(now_ms, "launch_blocked", g_motor_fault);
            return;
        }
#endif
#if ROUND2_MODEL_ENABLE
        if(!g_model_images_ready.load()) {
            g_parking.Report(now_ms,"launch_blocked","model_images_missing");return;
        }
#endif
        g_launch_pending = true;
        g_launch_due_ms = now_ms + Key_Launch_Delay_MS;
        printf("[Parking] launch pending: %d ms\n", Key_Launch_Delay_MS);
    }
    if(g_launch_pending && now_ms >= g_launch_due_ms) {
        g_launch_pending = false;
        if(g_parking.Start(now_ms)) g_running = 1;
    }
}
#endif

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

/* ---------------- 5ms 编码器采样记录（开环标定 / 闭环校验） ----------------
 * 控制线程只把一行 CSV 拷进环形缓冲；独立线程每 50ms 落盘并批量上传，
 * 5ms 周期内不做磁盘/网络 I/O。 */
#if ENCODER_LOG_ENABLE
#if !ENCODER_ENABLE
#error "ENCODER_LOG_ENABLE requires ENCODER_ENABLE=1"
#endif
namespace {
constexpr int kEncoderLogSlots = 1024;    // 约 5s 缓冲
constexpr int kEncoderLogLineSize = 128;
char g_encoder_log_ring[kEncoderLogSlots][kEncoderLogLineSize];
int g_encoder_log_head = 0;
int g_encoder_log_size = 0;
std::mutex g_encoder_log_mutex;
std::condition_variable g_encoder_log_cv;
std::atomic<bool> g_encoder_log_stop{false};
std::thread g_encoder_log_thread;
unsigned long long g_encoder_log_seq = 0;

const char *EncoderLog_RoadName(ControlRoadMode mode)
{
    switch(mode) {
    case CONTROL_ROAD_ACQUIRE:  return "ACQUIRE";
    case CONTROL_ROAD_STRAIGHT: return "STRAIGHT";
    case CONTROL_ROAD_CURVE:    return "CURVE";
    case CONTROL_ROAD_SHARP:    return "SHARP";
    case CONTROL_ROAD_SPECIAL:  return "SPECIAL";
    case CONTROL_ROAD_STOP:     return "STOP";
    }
    return "UNKNOWN";
}

void EncoderLog_FlushLoop()
{
    FILE *file = NULL;
#if ENCODER_LOG_TO_FILE
    file = std::fopen(ENCODER_LOG_PATH, "w");
    if(file) {
        std::fprintf(file, "seq,ts_ms,run,road,speed_l,speed_r,raw_l,raw_r,"
                           "pwm_l,pwm_r,ref,servo,fault\n");
        std::fflush(file);
        std::printf("[EncLog] writing %s\n", ENCODER_LOG_PATH);
    } else {
        std::fprintf(stderr, "[EncLog] cannot open %s\n", ENCODER_LOG_PATH);
    }
#endif
    std::vector<std::string> batch;
    while(!g_encoder_log_stop.load()) {
        {
            std::unique_lock<std::mutex> lock(g_encoder_log_mutex);
            g_encoder_log_cv.wait_for(lock, std::chrono::milliseconds(50), [] {
                return g_encoder_log_size > 0 || g_encoder_log_stop.load();
            });
            while(g_encoder_log_size > 0) {
                batch.emplace_back(g_encoder_log_ring[g_encoder_log_head]);
                g_encoder_log_head = (g_encoder_log_head + 1) % kEncoderLogSlots;
                --g_encoder_log_size;
            }
        }
        if(batch.empty()) continue;
#if ENCODER_LOG_TO_FILE
        if(file) {
            for(const auto &line : batch) std::fputs(line.c_str(), file);
            std::fflush(file);
        }
#endif
#if ENCODER_LOG_UPLINK_ENABLE
        std::string joined;
        for(const auto &line : batch) {
            if(!joined.empty()) joined += '\n';
            joined += line;
        }
        VehicleComm_SendText(joined.c_str());
#endif
        batch.clear();
    }
#if ENCODER_LOG_TO_FILE
    if(file) std::fclose(file);
#endif
}

void EncoderLog_Start()
{
    if(g_encoder_log_thread.joinable()) return;
    g_encoder_log_stop.store(false);
    g_encoder_log_thread = std::thread(EncoderLog_FlushLoop);
    g_encoder_log_thread.detach();   // 进程退出时不阻塞（std::exit 不会 join）
}

void EncoderLog_Push(const char *line)
{
    std::lock_guard<std::mutex> lock(g_encoder_log_mutex);
    if(g_encoder_log_size >= kEncoderLogSlots) {   // 缓冲满时丢最旧样本
        g_encoder_log_head = (g_encoder_log_head + 1) % kEncoderLogSlots;
        --g_encoder_log_size;
    }
    const int slot = (g_encoder_log_head + g_encoder_log_size) % kEncoderLogSlots;
    std::snprintf(g_encoder_log_ring[slot], kEncoderLogLineSize, "%s", line);
    ++g_encoder_log_size;
    g_encoder_log_cv.notify_one();
}

void EncoderLog_Tick(uint64_t now_ms)
{
    static unsigned divider = 0;
    if(++divider < ENCODER_LOG_PERIOD) return;
    divider = 0;
#if MOTOR_CLOSED_LOOP
    const float ref = g_applied_speed;
    const char *fault = g_motor_fault ? g_motor_fault : "none";
#else
    const float ref = (float)g_motor_base_pwm.load();
    const char *fault = "none";
#endif
    char line[kEncoderLogLineSize];
    const int n = std::snprintf(line, sizeof(line),
        "ENC,%llu,%llu,%d,%s,%d,%d,%.3f,%.3f,%d,%d,%.1f,%d,%s\n",
        g_encoder_log_seq++, (unsigned long long)now_ms, g_running.load(),
        EncoderLog_RoadName(g_road_mode), g_left_feedback, g_right_feedback,
        Encoder_GetLeftRaw(), Encoder_GetRightRaw(),
        g_left_pwm, g_right_pwm, (double)ref, (int)g_servo_pid.output, fault);
    if(n > 0 && (size_t)n < sizeof(line)) EncoderLog_Push(line);
}
} // namespace
#endif

/**
 * @brief 初始化控制模块。
 */
void Control_Init(void)
{
    Pid_Init(&g_servo_pid, PID_POSITION);
    g_running = 0;
    g_turning_center = IMAGE_CENTER_X; // 将转向中心设为图像左右中心，保证一开始前轮朝前
    {
        std::lock_guard<std::mutex> lock(g_motion_mutex);
        g_motion_vision=MotionVision{};g_drive_status=ControlDriveStatus{};
        g_requested_kp=g_requested_ki=g_requested_kd=0;
        g_gain_version=g_applied_gain_version=0;
    }
    g_control_vision=MotionVision{};g_special_element=false;
    g_motion_tick_ms=g_last_frame_ms=g_last_frame_seq=0;
    g_left_feedback=g_right_feedback=g_left_pwm=g_right_pwm=0;
    g_turn_entry_ms=g_turn_entry_seq=g_straight_since_ms=g_curve_until_ms=0;
    g_servo_has_frame=g_straight_pending=g_drive_was_moving=false;g_turn_direction=0;
    g_first_stage_active=false;
    g_filtered_error=g_filtered_derivative=g_steer_target=g_steer_applied=0;
    g_motion_dt=0.005f;g_ramped_pwm=g_target_pwm=g_last_motor_pwm=0;g_road_mode=CONTROL_ROAD_ACQUIRE;
#if PARKING_ENABLE
    g_parking = ParkingController(Parking_DefaultConfig()); // 进程初始化恢复宏指定的默认启停
    g_stop_requested = false;
    g_start_requested = false;
    g_reset_requested = false;
    g_launch_pending = false;
    g_parking_switch_requested = -1;
    g_parking_query_requested = false;
    { std::lock_guard<std::mutex> lock(g_parking_status_mutex);
      g_event_begin = g_event_size = 0; g_event_dropped = 0; }
    g_begin_key = DebouncedParkingKey{};
    g_reset_key = DebouncedParkingKey{};
    Control_SetParkingVision(ParkingVision{});
#if ROUND2_MODEL_ENABLE
    g_model_images_ready=false;
    {std::lock_guard<std::mutex> lock(g_model_completion_mutex);g_model_completion=ModelCompletion{};}
#endif
    g_parking.Report(Parking_MonotonicMs(), "boot", "vision_timer_parking");
    Control_PublishParking(Parking_MonotonicMs());
    printf("[Parking] compiled=1 mode=VISION_TIMER runtime=%d ring=%d finish=%d\n",
           PARKING_RUNTIME_DEFAULT, PARKING_RING_ENABLE, PARKING_FINISH_ENABLE);
#endif
    #if MOTOR_CLOSED_LOOP
    Pid_Init(&g_motorL_pid, PID_POSITION);
    Pid_Init(&g_motorR_pid, PID_POSITION);
    g_motor_base_speed=CONTROL_SPEED_DEFAULT;
    g_motor_fault = nullptr;
    ResetSpeedOutput();
    for(int &sample : g_left_samples) sample = 0;
    for(int &sample : g_right_samples) sample = 0;
    g_feedback_sample = 0;
    g_left_raw = g_right_raw = 0.0;
    printf("[Build] %s %s | closed_loop=%d | encoder_scale L=%+.1f R=%+.1f | "
           "motor_polarity L=%+d R=%+d | wheel_feedforward=per_wheel | pwm_max=%d\n",
           __DATE__, __TIME__, (int)MOTOR_CLOSED_LOOP,
           (double)ENCODER_LEFT_SPEED_SCALE, (double)ENCODER_RIGHT_SPEED_SCALE,
           (int)MOTOR_CLOSED_LOOP_LEFT_POLARITY, (int)MOTOR_CLOSED_LOOP_RIGHT_POLARITY,
           CONTROL_MOTOR_PWM_LIMIT);
    g_motorL_pid.kp=g_motorR_pid.kp=CONTROL_MOTOR_KP;
    g_motorL_pid.ki=g_motorR_pid.ki=CONTROL_MOTOR_KI;
    g_motorL_pid.kd=g_motorR_pid.kd=CONTROL_MOTOR_KD;
    g_motorL_pid.output_limit=g_motorR_pid.output_limit=CONTROL_MOTOR_PWM_LIMIT;
    {
        std::lock_guard<std::mutex> lock(g_motion_mutex);
        g_requested_motor_kp=CONTROL_MOTOR_KP;g_requested_motor_ki=CONTROL_MOTOR_KI;
        g_requested_motor_kd=CONTROL_MOTOR_KD;g_motor_gain_version=g_motor_applied_version=0;
    }
    #else
    // g_motor_base_pwm = 2000;
    #endif
    Control_PublishDrive(Parking_MonotonicMs());
#if ENCODER_LOG_ENABLE
    EncoderLog_Start();
#endif
}

#if !PARKING_ENABLE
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
#endif

#if MOTOR_CLOSED_LOOP
static int MedianWheelSpeed(const int (&samples)[3])
{
    return std::max(std::min(samples[0], samples[1]),
                    std::min(std::max(samples[0], samples[1]), samples[2]));
}
#endif

#if MOTOR_CLOSED_LOOP || (PARKING_ENABLE && ENCODER_ENABLE && ROUND2_STOP_FEEDBACK_ENABLE)
static bool InvalidEncoderRaw(double raw)
{
    return !std::isfinite(raw) || std::fabs(raw) > ENCODER_MAX_ABS_RAW;
}
#endif

/**
 * @brief 5ms 周期控制中断回调函数
 */
void Control_Update5ms(void)
{
    uint64_t now_ms=Parking_MonotonicMs();
    // 编码器反馈与速度闭环保持同一5ms周期。
#if ENCODER_ENABLE
    Encoder_Update();
#if MOTOR_CLOSED_LOOP
    g_left_raw = Encoder_GetLeftRaw();
    g_right_raw = Encoder_GetRightRaw();
    g_left_samples[g_feedback_sample] = InvalidEncoderRaw(g_left_raw) ? 0 : Encoder_GetLeftSpeed();
    g_right_samples[g_feedback_sample] = InvalidEncoderRaw(g_right_raw) ? 0 : Encoder_GetRightSpeed();
    g_feedback_sample = (g_feedback_sample + 1) % 3;
    g_left_feedback = MedianWheelSpeed(g_left_samples);
    g_right_feedback = MedianWheelSpeed(g_right_samples);
#else
    g_left_feedback=Encoder_GetLeftSpeed();g_right_feedback=Encoder_GetRightSpeed();
#endif
#endif
#if MOTOR_CLOSED_LOOP
    {
        std::lock_guard<std::mutex> lock(g_motion_mutex);
        if(g_motor_gain_version!=g_motor_applied_version) {
            Pid_Reset(&g_motorL_pid);Pid_Reset(&g_motorR_pid);
            g_motorL_pid.kp=g_motorR_pid.kp=g_requested_motor_kp;
            g_motorL_pid.ki=g_motorR_pid.ki=g_requested_motor_ki;
            g_motorL_pid.kd=g_motorR_pid.kd=g_requested_motor_kd;
            g_motor_applied_version=g_motor_gain_version;
        }
    }
#endif
#if PARKING_ENABLE
    Control_UpdateParkingLaunch(now_ms);
#if ROUND2_MODEL_ENABLE
    {
        std::lock_guard<std::mutex> lock(g_model_completion_mutex);
        if(g_model_completion.ready) {
            g_parking.CompleteModelTask(g_model_completion.run,g_model_completion.ring,
                                       g_model_completion.success,now_ms);
            g_model_completion.ready=false;
        }
    }
#endif
    const int parking_switch = g_parking_switch_requested.exchange(-1);
    if(parking_switch == 0 || parking_switch == 1) g_parking.SetEnabled(parking_switch != 0, now_ms);
    else if(parking_switch != -1) g_parking.Report(now_ms, "command_error", "expected_PARKING_0_or_1");
    if(g_parking_query_requested.exchange(false)) g_parking.Report(now_ms, "status");
    if(g_running) {
        ParkingVision vision;
        {
            std::lock_guard<std::mutex> lock(g_parking_vision_mutex);
            vision = g_parking_vision;
        }
        // 图像线程可能在本周期开始后提交新帧，拷贝完成后重新取时避免误判“未来帧”。
        now_ms = Parking_MonotonicMs();
#if ENCODER_ENABLE && ROUND2_STOP_FEEDBACK_ENABLE
        const bool feedback_valid = !InvalidEncoderRaw(Encoder_GetLeftRaw()) &&
                                    !InvalidEncoderRaw(Encoder_GetRightRaw());
        g_parking.SetWheelSpeeds(g_left_feedback, g_right_feedback, feedback_valid);
#else
        g_parking.SetWheelSpeeds(g_left_feedback, g_right_feedback);
#endif
        g_parking.Update(now_ms, vision);
        if(g_parking.Terminal()) g_running = 0;
    }
    Control_PublishParking(now_ms); // 控制线程只拷贝固定大小事件，输出/图像交给主线程
    const double motor_scale = g_parking.MotorScale(now_ms);
#else
    // 发车按键扫描
    Control_UpdateKeyLaunch();
#if MOTOR_CLOSED_LOOP
    if(g_motor_fault) g_running = 0;
#endif
#endif
    // 传入转向中心，计算舵机 PID 控制舵机
    Control_ServoByTurningCenter(g_turning_center);
    now_ms=Parking_MonotonicMs();
    if(g_control_vision.blocked && now_ms>=g_control_vision.timestamp_ms &&
       now_ms-g_control_vision.timestamp_ms<=200 && g_running) {
#if PARKING_ENABLE
        g_parking.Report(now_ms,"obstacle_blocked","no_wide_white_corridor");
#endif
        Control_SetRunState(0);
    }
#if !PARKING_ENABLE
    printf("center: %d, servo: %d\n", g_turning_center.load(), (int)g_servo_pid.output);
#endif
    // 运行标志为 0 时停车
    if(g_running == 0
#if PARKING_ENABLE
       || g_stop_requested.load() || motor_scale <= 0.0
#endif
       )
    {
        Motor_Stop();
        g_left_pwm=g_right_pwm=0;
        g_ramped_pwm=g_target_pwm=g_last_motor_pwm=0;g_drive_was_moving=false;
        g_straight_pending=false;g_road_mode=CONTROL_ROAD_STOP;
        g_servo_pid.integral=0;
#if MOTOR_CLOSED_LOOP
        ResetSpeedOutput();
#endif
        Control_PublishDrive(now_ms);
#if ENCODER_LOG_ENABLE
        EncoderLog_Tick(now_ms);   // 停车/未发车也记录，便于看零点噪声
#endif
        return;
    }
    // 控制电机
    #if MOTOR_CLOSED_LOOP
#if PARKING_ENABLE
    if(g_parking.State()==PARKING_FINISH_APPROACH || g_parking.State()==PARKING_RING_RESUME)
        g_road_mode=CONTROL_ROAD_SPECIAL;
#endif
    g_applied_speed=Control_AdaptiveBaseSpeed(g_motor_base_speed.load());
#if PARKING_ENABLE
    g_applied_speed*=(float)motor_scale;
#endif
    Control_MotorBySpeed(g_applied_speed,g_servo_pid.output);
    #else
#if PARKING_ENABLE
    if(g_parking.State()==PARKING_FINISH_APPROACH || g_parking.State()==PARKING_RING_RESUME)
        g_road_mode=CONTROL_ROAD_SPECIAL;
#endif
    g_last_motor_pwm=(float)Control_AdaptiveBasePwm(g_motor_base_pwm.load());
#if PARKING_ENABLE && CONTROL_ADAPTIVE_PWM_ENABLE
    if(g_parking.State()==PARKING_FINISH_APPROACH) {
        // 定时终点接近使用固定指令档，避免继承直道/弯道的不同渐变进度。
        g_target_pwm=g_motor_base_pwm.load()*CONTROL_PWM_SPECIAL_RATIO;
        g_ramped_pwm=g_last_motor_pwm=g_target_pwm;
    }
#endif
#if PARKING_ENABLE
    g_last_motor_pwm*=(float)motor_scale; // 停车/恢复比例最后执行，不能被动力调度覆盖
#endif
    Control_MotorByPwm((int)g_last_motor_pwm, g_servo_pid.output);
    #endif
    Control_PublishDrive(now_ms);
#if ENCODER_LOG_ENABLE
    EncoderLog_Tick(now_ms);
#endif
}

/**
 * @brief 设置车辆运行状态。
 * @param running 非 0 表示发车，0 表示停车。
 */
void Control_SetRunState(int running)
{
#if PARKING_ENABLE
    // 此路径仅用无锁原子量，也供SIGINT处理函数调用；状态机由控制线程处理。
    if(running == 0) {
        g_stop_requested = true;
        g_start_requested = false;
        g_running = 0;
    }
    else if(!g_running.load()) {
        // STOP 在控制周期内优先处理，下一次 START 再发车。
        g_start_requested = true;
    }
#else
    if(running == 0)
    {
        // 收到停车指令时，取消还没到时的按键延时发车，避免 STOP 之后又被自动发车
        g_key_pending = 0;
        g_key_pending_ticks = 0;
    }
    g_running = (running != 0) ? 1 : 0;
#endif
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
    center=std::max(0,std::min(CAMERA_FRAME_WIDTH-1,center));
    g_turning_center=center;
    MotionVision v;v.center=center;v.near_center=v.far_center=(float)center;
#if CONTROL_LANE_PREVIEW_ENABLE
    // 在图像线程完成Image_Update后采样，控制线程只读取锁保护的摘要。
    float sum_x[3]={},sum_y[3]={};int counts[3]={};
    const int count=std::min(mid_point_num,std::min(edge_num_l,edge_num_r));
    for(int i=0;i<std::min(count,MAX_MID_POINT_NUM);++i) {
        const int row=mid_points[i].x,col=mid_points[i].y;
        if(edge_l[i].x!=row || edge_r[i].x!=row || edge_r[i].y-edge_l[i].y<15 ||
           col<edge_l[i].y || col>edge_r[i].y || col<0 || col>=MAX_VIDEO_POINT) continue;
        int band=-1;
        if(row>=5 && row<=15) band=0;
        else if(row>=20 && row<=30) band=1;
        else if(row>=35 && row<=50) band=2;
        if(band>=0) {sum_x[band]+=row;sum_y[band]+=col;++counts[band];}
    }
    v.valid=counts[0]>=3 && counts[1]>=3 && counts[2]>=3;
    if(v.valid) {
        for(int i=0;i<3;++i) {sum_x[i]/=counts[i];sum_y[i]/=counts[i];}
        v.near_center=sum_y[0];v.far_center=sum_y[2];
        const float near_slope=(sum_y[1]-sum_y[0])/(sum_x[1]-sum_x[0]);
        const float far_slope=(sum_y[2]-sum_y[1])/(sum_x[2]-sum_x[1]);
        v.bend=std::fabs(far_slope-near_slope)*20.0f;
        v.heading=std::fabs(v.far_center-v.near_center);
    }
    const CrossingStatus cross=Image_GetCrossingStatus();
    v.special=cross.candidate || cross.active || target_ring_found!=0;
    const ObstacleStatus obstacle=Image_GetObstacleStatus();
    v.obstacle=obstacle.active;v.blocked=obstacle.active && obstacle.blocked;
#else
    v.valid=true;
#endif
    v.timestamp_ms=Parking_MonotonicMs();
    std::lock_guard<std::mutex> lock(g_motion_mutex);
    v.seq=g_motion_vision.seq+1;g_motion_vision=v;
}

/**
 * @brief 设置电机开环控制基础 PWM 值
 * @param pwm 基础 PWM 值
 */
void Control_SetMotorBasePwm(int pwm)
{
    #if !MOTOR_CLOSED_LOOP
    g_motor_base_pwm = std::max(0,std::min(MOTOR_MAX_VALUE,pwm));
    #endif
}

/**
 * @brief 设置电机闭环控制基础速度
 * @param speed 基础速度
 */
void Control_SetMotorBaseSpeed(int speed)
{
    #if MOTOR_CLOSED_LOOP
    if(speed == 0 || (speed >= CONTROL_SPEED_MIN && speed <= CONTROL_SPEED_MAX))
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
    if(!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd)) return;
    std::lock_guard<std::mutex> lock(g_motion_mutex);
    g_requested_kp=kp;g_requested_ki=ki;g_requested_kd=kd;++g_gain_version;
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
    if(!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) || kp<0 || ki<0 || kd<0 ||
       kp>CONTROL_MOTOR_KP_MAX || ki>CONTROL_MOTOR_KI_MAX || kd>CONTROL_MOTOR_KD_MAX) return;
    std::lock_guard<std::mutex> lock(g_motion_mutex);
    g_requested_motor_kp=kp;g_requested_motor_ki=ki;g_requested_motor_kd=kd;
    ++g_motor_gain_version;
    #endif
}

/**
 * @brief 根据转向中心计算并设置舵机输出。
 * @param center 图像处理得到的转向中心。
 */
void Control_ServoByTurningCenter(int center)
{
    {
        std::lock_guard<std::mutex> lock(g_motion_mutex);
        g_control_vision=g_motion_vision;
        if(g_gain_version!=g_applied_gain_version) {
            Pid_Reset(&g_servo_pid);
            g_servo_pid.kp=g_requested_kp;g_servo_pid.ki=g_requested_ki;g_servo_pid.kd=g_requested_kd;
            g_applied_gain_version=g_gain_version;g_servo_has_frame=false;g_filtered_derivative=0;
        }
    }
    const uint64_t now_ms=Parking_MonotonicMs();
    g_motion_dt=(g_motion_tick_ms && now_ms>g_motion_tick_ms) ?
        MotionClamp((now_ms-g_motion_tick_ms)*0.001f,0.001f,0.05f) : 0.005f;
    g_motion_tick_ms=now_ms;
    const bool new_frame=g_control_vision.seq &&
        (g_control_vision.seq!=g_last_frame_seq || !g_servo_has_frame);
#if CONTROL_TWO_STAGE_STEERING_ENABLE
    if(new_frame) {
        float error=(float)g_control_vision.center-IMAGE_CENTER_X;
        if(std::fabs(error)<=CONTROL_STEER_DEADBAND_PX) error=0;
        const uint64_t frame_ms=g_control_vision.timestamp_ms;
        const bool continuous=g_servo_has_frame && frame_ms>g_last_frame_ms && frame_ms-g_last_frame_ms<=200;
        const float frame_dt=continuous ? (frame_ms-g_last_frame_ms)*0.001f : 0.02f;
        const float previous_error=g_filtered_error;
        if(!continuous) {g_filtered_error=error;g_filtered_derivative=0;}
        else {
            const float alpha=frame_dt/(CONTROL_STEER_FILTER_MS*0.001f+frame_dt);
            g_filtered_error+=alpha*(error-g_filtered_error);
            const float derivative=MotionClamp((g_filtered_error-previous_error)/frame_dt*
                (CONTROL_STEER_D_REFERENCE_MS*0.001f),-CONTROL_STEER_D_STEP_LIMIT,CONTROL_STEER_D_STEP_LIMIT);
            const float beta=frame_dt/(CONTROL_STEER_D_FILTER_MS*0.001f+frame_dt);
            g_filtered_derivative+=beta*(derivative-g_filtered_derivative);
        }
        if(g_running && std::fabs(g_steer_applied)<CONTROL_STEER_MAX_OFFSET-1)
            g_servo_pid.integral=MotionClamp(g_servo_pid.integral+g_filtered_error*frame_dt,-30.0f,30.0f);
        else g_servo_pid.integral=0;
        const float proportional=g_servo_pid.kp*g_filtered_error;
        float target=proportional+g_servo_pid.ki*g_servo_pid.integral+g_servo_pid.kd*g_filtered_derivative;
        // 第二次修正取决于新图像：偏差收敛才减小转角，持续大弯不定时盲目回正。
        if(continuous && previous_error*g_filtered_error>0 && std::fabs(g_filtered_error)<std::fabs(previous_error)) {
            const float relief=std::min(std::fabs(proportional)*CONTROL_STEER_RELIEF_MAX_RATIO,
                (std::fabs(previous_error)-std::fabs(g_filtered_error))*CONTROL_STEER_RELIEF_GAIN);
            target-=g_filtered_error>0 ? relief : -relief;
        }
        if(error==0 && std::fabs(g_filtered_error)<2) {target=0;g_filtered_derivative=0;}
        const int direction=g_filtered_error>0 ? 1 : -1;
        if(std::fabs(g_filtered_error)>=CONTROL_STEER_ENTRY_ERROR_PX && direction!=g_turn_direction) {
            g_turn_direction=direction;g_turn_entry_ms=now_ms;g_turn_entry_seq=g_control_vision.seq;
        } else if(std::fabs(g_filtered_error)<3) g_turn_direction=0;
        const bool first_stage=g_turn_direction &&
            (now_ms-g_turn_entry_ms<CONTROL_STEER_RECHECK_MS || g_control_vision.seq<=g_turn_entry_seq);
        g_first_stage_active=first_stage;
        const float limit=first_stage ? CONTROL_STEER_ENTRY_OFFSET : CONTROL_STEER_MAX_OFFSET;
        g_steer_target=MotionClamp(target,std::max(-limit,(float)(SERVO_MID_VALUE-SERVO_MAX_VALUE)),
                                        std::min(limit,(float)(SERVO_MID_VALUE-SERVO_MIN_VALUE)));
        g_servo_pid.target=(float)g_control_vision.center;g_servo_pid.actual=IMAGE_CENTER_X;
        g_servo_pid.error=g_filtered_error;g_servo_pid.last_error=previous_error;
        g_last_frame_seq=g_control_vision.seq;g_last_frame_ms=frame_ms;g_servo_has_frame=true;
    }
    const bool returning=g_steer_target*g_steer_applied<0 || std::fabs(g_steer_target)<std::fabs(g_steer_applied);
    const float rate=returning ? CONTROL_STEER_RETURN_RATE : CONTROL_STEER_OUT_RATE;
    g_steer_applied=MotionApproach(g_steer_applied,g_steer_target,rate*g_motion_dt);
#else
    g_servo_pid.dt=g_motion_dt;
    g_steer_target=Pid_CalcPosition(&g_servo_pid,(float)center,(float)IMAGE_CENTER_X);
    g_steer_applied=MotionClamp(g_steer_target,(float)(SERVO_MID_VALUE-SERVO_MAX_VALUE),
                                             (float)(SERVO_MID_VALUE-SERVO_MIN_VALUE));
    g_filtered_error=(float)center-IMAGE_CENTER_X;
    if(new_frame) {g_last_frame_seq=g_control_vision.seq;g_last_frame_ms=g_control_vision.timestamp_ms;g_servo_has_frame=true;}
#endif
    (void)center;
    const int servo_pulse=std::max(SERVO_MIN_VALUE,std::min(SERVO_MAX_VALUE,
                          SERVO_MID_VALUE-(int)std::lround(g_steer_applied)));
    g_servo_pid.output=(float)(SERVO_MID_VALUE-servo_pulse); // 差速使用最终指令
    Servo_SetPulse((unsigned int)servo_pulse);
    if(new_frame || !g_control_vision.seq || now_ms-g_control_vision.timestamp_ms>200) Control_UpdateRoad(now_ms);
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
        const int ceiling=std::max(0,std::min(MOTOR_MAX_VALUE,g_motor_base_pwm.load()));
        const int peak=std::max(pwmL,pwmR);
        if(peak>ceiling && peak>0) {
            pwmL=(int)((long long)pwmL*ceiling/peak);pwmR=(int)((long long)pwmR*ceiling/peak);
        }
        pwmL=std::max(0,std::min(ceiling,pwmL));pwmR=std::max(0,std::min(ceiling,pwmR));
        g_last_motor_pwm=(pwmL+pwmR)*0.5f;
        g_left_pwm=pwmL;g_right_pwm=pwmR;
        Motor_SetPwm(pwmL, -pwmR); // 如果有电机转反了，就反转其符号
    }
    else // 停车时停止 PWM 输出，小车会惯性滑行。想要快速开环停车可以短暂输出一个负的 PWM 值
    {
        Motor_SetPwm(0, 0);
    }
    #endif
}

#if MOTOR_CLOSED_LOOP
// 45~50 用 12-01 落地日志中的稳定轮速、PWM 窗口估计。55 以上用于递进试车。
static constexpr float kFeedforwardSpeed[] = {0, 8, 15, 25, 35, 40, 45, 50, 55, 60, 70};
struct WheelFeedforward {
    float start_pwm;
    float pwm_at_speed[sizeof(kFeedforwardSpeed) / sizeof(kFeedforwardSpeed[0])];
};
static constexpr WheelFeedforward kLeftWheel = {
    1350, {0, 1135, 1180, 1252, 1337, 1380, 1535, 1615, 1665, 1725, 1845}
};
static constexpr WheelFeedforward kRightWheel = {
    1340, {0, 1135, 1180, 1256, 1347, 1392, 1550, 1640, 1705, 1770, 1900}
};
static_assert(kLeftWheel.start_pwm <= CONTROL_MOTOR_PWM_LIMIT &&
              kRightWheel.start_pwm <= CONTROL_MOTOR_PWM_LIMIT, "Launch PWM exceeds motor limit");

static float FeedforwardPwm(float target, const WheelFeedforward &wheel)
{
    for(unsigned i = 1; i < sizeof(kFeedforwardSpeed) / sizeof(kFeedforwardSpeed[0]); ++i) {
        if(target <= kFeedforwardSpeed[i]) {
            const float weight = (target - kFeedforwardSpeed[i-1]) /
                                 (kFeedforwardSpeed[i] - kFeedforwardSpeed[i-1]);
            return wheel.pwm_at_speed[i-1] +
                   weight * (wheel.pwm_at_speed[i] - wheel.pwm_at_speed[i-1]);
        }
    }
    return wheel.pwm_at_speed[sizeof(kFeedforwardSpeed) / sizeof(kFeedforwardSpeed[0]) - 1];
}

static bool HeldFor(bool condition, uint64_t now_ms, unsigned duration_ms, uint64_t &since_ms)
{
    if(!condition) {
        since_ms = 0;
        return false;
    }
    if(!since_ms) since_ms = now_ms;
    return now_ms - since_ms >= duration_ms;
}

enum class WheelFault { None, Invalid, Reverse, Overspeed, NoMotion };

static WheelFault CheckFeedback(WheelMotionState &motion, int feedback, double raw,
                                float target, int previous_pwm, uint64_t now_ms)
{
    const bool invalid_raw = InvalidEncoderRaw(raw);
    if(!motion.launch_sample_taken) {
        motion.launch_sample_taken = true;
        if(invalid_raw && std::isfinite(raw)) motion.launch_invalid_raw = raw;
    }
    // 停车遗留的异常周期可能要等轮子转动后才能刷新。只允许在限时起转阶段等待刷新。
    if(raw != motion.launch_invalid_raw || !motion.assist_active) motion.launch_invalid_raw = 0;
    const bool invalid = invalid_raw && motion.launch_invalid_raw == 0;
    const bool armed = previous_pwm >= CONTROL_MOTOR_REVERSE_MIN_PWM || !motion.assist_active ||
                       motion.reverse_since_ms || motion.overspeed_since_ms;
    const float overspeed_limit = std::max({CONTROL_MOTOR_OVERSPEED_FLOOR,
        target + CONTROL_MOTOR_OVERSPEED_MARGIN, target * CONTROL_MOTOR_OVERSPEED_RATIO});
    const bool strong_reverse = armed && feedback <= -CONTROL_MOTOR_REVERSE_MIN_SPEED;
    const bool new_reverse = strong_reverse && !motion.reverse_since_ms;
    const bool repeated_reverse = new_reverse && motion.last_reverse_ms &&
        now_ms - motion.last_reverse_ms < CONTROL_MOTOR_REVERSE_RETRY_MS;
    if(new_reverse) motion.last_reverse_ms = now_ms;
    // 撤去动力后反向速度会下降，因此使用较低的阈值保持确认。
    const bool reverse = strong_reverse ||
        (motion.reverse_since_ms && feedback <= -CONTROL_MOTOR_STALL_MIN_SPEED);
    const bool overspeed = armed && feedback > overspeed_limit;
    const bool hard_overspeed = armed && feedback >= overspeed_limit + CONTROL_MOTOR_OVERSPEED_HARD_MARGIN;
    if(previous_pwm > 0 && (invalid || reverse || overspeed)) motion.pwm_before_cut = previous_pwm;
    if(HeldFor(invalid, now_ms, CONTROL_MOTOR_INVALID_CONFIRM_MS, motion.invalid_since_ms))
        return WheelFault::Invalid;
    if(repeated_reverse || HeldFor(reverse, now_ms, CONTROL_MOTOR_REVERSE_CONFIRM_MS, motion.reverse_since_ms))
        return WheelFault::Reverse;
    if(hard_overspeed ||
       HeldFor(overspeed, now_ms, CONTROL_MOTOR_OVERSPEED_CONFIRM_MS, motion.overspeed_since_ms))
        return WheelFault::Overspeed;
    return WheelFault::None;
}

static const char *WheelFaultName(WheelFault fault, bool is_left)
{
    switch(fault) {
    case WheelFault::Invalid: return is_left ? "encoder_invalid_left" : "encoder_invalid_right";
    case WheelFault::Reverse: return is_left ? "encoder_reverse_left" : "encoder_reverse_right";
    case WheelFault::Overspeed: return is_left ? "encoder_overspeed_left" : "encoder_overspeed_right";
    case WheelFault::NoMotion: return is_left ? "encoder_no_motion_left" : "encoder_no_motion_right";
    default: return nullptr;
    }
}

static bool BelowRunningSpeed(int feedback, float target)
{
    return feedback < std::max((float)CONTROL_MOTOR_STALL_MIN_SPEED, target * CONTROL_MOTOR_STALL_TARGET_RATIO);
}

static int ForwardWheelOutput(PidController &pid, float target, int feedback, int previous_pwm,
                              WheelMotionState &motion, const WheelFeedforward &wheel,
                              uint64_t now_ms, bool fast_straight)
{
    const float dt = g_motion_dt;
    if(motion.assist_active) {
        const bool moving = feedback >= CONTROL_MOTOR_START_MIN_SPEED &&
                            (previous_pwm >= CONTROL_MOTOR_REVERSE_MIN_PWM || motion.moving_since_ms);
        if(HeldFor(moving, now_ms, CONTROL_MOTOR_START_CONFIRM_MS, motion.moving_since_ms)) {
            motion.assist_active = false;
            motion.stall_since_ms = 0;
        }
    }

    if(motion.overspeed_since_ms) {
        // 仅超速侧降功率。积分保持，测速随采样更新，以便退出限制时衔接闭环。
        pid.actual = (float)feedback;
        pid.output = std::max(0.0f, previous_pwm - CONTROL_MOTOR_OVERSPEED_PWM_FALL_PER_SECOND * dt);
        return (int)std::lround(pid.output);
    }

    const float feedforward = FeedforwardPwm(target, wheel);
    if(motion.assist_active) {
        const bool assist = target >= CONTROL_MOTOR_START_MIN_TARGET &&
                            feedback < CONTROL_MOTOR_START_MIN_SPEED;
        const float demand = assist ? wheel.start_pwm : std::min(feedforward, wheel.start_pwm);
        const float limit = previous_pwm + CONTROL_MOTOR_START_PWM_RISE_PER_SECOND * dt;
        return (int)std::lround(std::min(demand, limit));
    }

    const float actual = (float)feedback;
    const float error = target - actual;
    const float rise_rate = fast_straight ? CONTROL_MOTOR_FAST_STRAIGHT_PWM_RISE_PER_SECOND :
                                           CONTROL_MOTOR_PWM_RISE_PER_SECOND;
    const float rise_limit = previous_pwm + rise_rate * dt;
    float upper_bound = std::min((float)CONTROL_MOTOR_PWM_LIMIT, rise_limit);
    const bool slow = BelowRunningSpeed(feedback, target);
    if(slow && (!fast_straight || feedback < CONTROL_MOTOR_START_MIN_SPEED)) {
        // 高速目标刚切入时，已确认转动的轮子可以继续加力；失去运动反馈时限住输出。
        upper_bound = std::min(upper_bound, std::max((float)previous_pwm, wheel.start_pwm));
    }
    const float derivative = pid.target > 0 ? (pid.actual - actual) / dt : 0;
    const float nonintegral = feedforward + pid.kp * error + pid.kd * derivative;
    float integral = 0;
    if(pid.ki > 1e-6f) {
        const float limit = CONTROL_MOTOR_INTEGRAL_PWM_LIMIT / pid.ki;
        integral = MotionClamp(pid.integral + error * dt, -limit, limit);
        const float demand = nonintegral + pid.ki * integral;
        if(slow ||
           (demand > upper_bound && error > 0) || (demand < 0 && error < 0)) {
            integral = pid.integral;
        }
    }

    pid.integral = integral;
    pid.dt = dt;
    pid.prev_error = pid.last_error;
    pid.last_error = error;
    pid.target = target;
    pid.actual = actual;
    pid.error = error;
    pid.output = MotionClamp(nonintegral + pid.ki * integral, 0, upper_bound);
    return (int)std::lround(pid.output);
}

static bool MotorStalled(WheelMotionState &motion, float target, int feedback, int output,
                         uint64_t now_ms)
{
    const bool below_minimum = motion.assist_active || BelowRunningSpeed(feedback, target);
    const bool drive_requested = output >= CONTROL_MOTOR_STALL_MIN_PWM ||
        target >= CONTROL_MOTOR_START_MIN_TARGET || motion.stall_since_ms;
    return HeldFor(below_minimum && drive_requested, now_ms,
                   motion.assist_active ? CONTROL_MOTOR_STALL_TIMEOUT_MS : CONTROL_MOTOR_LOST_MOTION_MS,
                   motion.stall_since_ms);
}

static void StopForMotorFault(const char *fault, uint64_t now_ms)
{
    const int left_pwm = g_left_pwm ? g_left_pwm : g_left_motion.pwm_before_cut;
    const int right_pwm = g_right_pwm ? g_right_pwm : g_right_motion.pwm_before_cut;
    const float left_target = g_left_target, right_target = g_right_target;
    Motor_Stop();
    ResetSpeedOutput();
    g_motor_fault = fault;
    g_road_mode = CONTROL_ROAD_STOP;
    g_running = 0;
    printf("[Motor] fault=%s base_speed=%d left_target=%.2f right_target=%.2f "
           "left_speed=%d right_speed=%d raw_l=%.3f raw_r=%.3f last_pwm_l=%d last_pwm_r=%d\n",
           fault, g_motor_base_speed.load(), left_target, right_target,
           g_left_feedback, g_right_feedback, Encoder_GetLeftRaw(), Encoder_GetRightRaw(),
           left_pwm, right_pwm);
#if PARKING_ENABLE
    g_parking.Cancel(now_ms);
    g_parking.Report(now_ms, "motor_fault", fault);
#endif
}
#endif

/**
 * @brief 电机闭环控制
 * @param target_speed 目标速度
 * @param servo_output 舵机输出值（用于计算差速）
 */
void Control_MotorBySpeed(float target_speed, float servo_output)
{
#if MOTOR_CLOSED_LOOP
    if(!g_running || target_speed<=0 || g_motor_fault) {
        Motor_Stop();
        ResetSpeedOutput();
        return;
    }
    const float diff = MotionClamp(g_motor_diff_k.load() * std::fabs(servo_output) / 10000.0f, 0, 0.30f);
    const float left_scale = servo_output < 0 ? 1 - diff : 1 + diff;
    const float right_scale = servo_output < 0 ? 1 + diff : 1 - diff;
    g_left_target = MotionClamp(target_speed * left_scale, 0, CONTROL_SPEED_MAX);
    g_right_target = MotionClamp(target_speed * right_scale, 0, CONTROL_SPEED_MAX);
    const uint64_t now_ms = g_motion_tick_ms;
    // 以斜坡结束时的目标判超速。停车减速时取当前与最终轮速目标的较大值。
    const float goal = std::max(g_speed_goal, target_speed);
    const WheelFault left_fault = CheckFeedback(g_left_motion, g_left_feedback, g_left_raw,
        std::min((float)CONTROL_SPEED_MAX, goal * left_scale), g_left_pwm, now_ms);
    const WheelFault right_fault = CheckFeedback(g_right_motion, g_right_feedback, g_right_raw,
        std::min((float)CONTROL_SPEED_MAX, goal * right_scale), g_right_pwm, now_ms);
    if(left_fault != WheelFault::None || right_fault != WheelFault::None) {
        const bool is_left = left_fault != WheelFault::None;
        StopForMotorFault(WheelFaultName(is_left ? left_fault : right_fault, is_left), now_ms);
        return;
    }

    // 反向和无效反馈在确认期间撤去双轮动力。
    if(g_left_motion.reverse_since_ms || g_right_motion.reverse_since_ms ||
       g_left_motion.invalid_since_ms || g_right_motion.invalid_since_ms) {
        g_left_pwm = g_right_pwm = 0;
        g_last_motor_pwm = 0;
        g_left_motion.moving_since_ms = g_right_motion.moving_since_ms = 0;
        Pid_Reset(&g_motorL_pid);
        Pid_Reset(&g_motorR_pid);
        Motor_Stop();
        return;
    }

    const bool fast_straight = Control_FastStraight() && target_speed > CONTROL_SPEED_CURVE_MAX;
    const int left_pwm = ForwardWheelOutput(g_motorL_pid, g_left_target, g_left_feedback, g_left_pwm,
                                            g_left_motion, kLeftWheel, now_ms, fast_straight);
    const int right_pwm = ForwardWheelOutput(g_motorR_pid, g_right_target, g_right_feedback, g_right_pwm,
                                             g_right_motion, kRightWheel, now_ms, fast_straight);
    const bool left_stalled = MotorStalled(g_left_motion, g_left_target, g_left_feedback, left_pwm, now_ms);
    const bool right_stalled = MotorStalled(g_right_motion, g_right_target, g_right_feedback, right_pwm, now_ms);
    if(left_stalled || right_stalled) {
        const double raw = left_stalled ? g_left_raw : g_right_raw;
        const WheelFault reason = InvalidEncoderRaw(raw) ? WheelFault::Invalid : WheelFault::NoMotion;
        StopForMotorFault(WheelFaultName(reason, left_stalled), now_ms);
        return;
    }
    g_left_pwm = left_pwm;
    g_right_pwm = right_pwm;
    g_last_motor_pwm = (g_left_pwm + g_right_pwm) * 0.5f;
    Motor_SetPwm(MOTOR_CLOSED_LOOP_LEFT_POLARITY * g_left_pwm,
                 MOTOR_CLOSED_LOOP_RIGHT_POLARITY * g_right_pwm);
#endif
}

static void Control_MotorReply(const char *command, const char *status, const char *reason)
{
    char text[192];
    snprintf(text,sizeof(text),"MOTOR_ACK;command=%s;status=%s;reason=%s",command,status,reason);
    printf("%s\n",text);VehicleComm_SendText(text);
}

static bool Control_ParseNumber(const char *text, float *value)
{
    char *end=nullptr;errno=0;
    const float parsed=strtof(text,&end);
    if(end==text || *end || errno==ERANGE || !std::isfinite(parsed)) return false;
    *value=parsed;return true;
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
    if(strcmp(command->type,"MOTOR_STATUS")==0) {
        char text[768];
        if(Control_FormatMotorStatus(text,sizeof(text))>=0) VehicleComm_SendText(text);
        return 1;
    }
#if ROUND2_COMPETITION_MODE
    if(strcmp(command->type,"START")==0 || strcmp(command->type,"STOP")==0 ||
       strcmp(command->type,"PARKING")==0 || strcmp(command->type,"PARKING_RESET")==0) {
        Control_MotorReply(command->type,"rejected","competition_physical_keys_only");return 1;
    }
#endif
    // 所有运动调参都要求停止；停车模块关闭时同样适用。
    const bool motion_tuning=strcmp(command->type,"SERVO_PID")==0 ||
        strcmp(command->type,"MOTOR_PID")==0 || strcmp(command->type,"MOTOR_BASE")==0 ||
        strcmp(command->type,"MOTOR_DIFF")==0;
    if(motion_tuning && (g_running.load()
#if PARKING_ENABLE
        || g_launch_pending.load() || g_start_requested.load()
#else
        || g_key_pending
#endif
        )) {
        Control_MotorReply(command->type,"rejected","STOP_before_tuning");return 1;
    }
    if(strcmp(command->type,"MOTOR_PID")==0) {
#if MOTOR_CLOSED_LOOP
        float kp=0,ki=0,kd=0;
        if(command->param_count!=3 || !Control_ParseNumber(command->params[0],&kp) ||
           !Control_ParseNumber(command->params[1],&ki) || !Control_ParseNumber(command->params[2],&kd) ||
           kp<0 || ki<0 || kd<0 || kp>CONTROL_MOTOR_KP_MAX || ki>CONTROL_MOTOR_KI_MAX || kd>CONTROL_MOTOR_KD_MAX) {
            Control_MotorReply(command->type,"rejected","invalid_motor_PID_range");return 1;
        }
        Control_SetMotorPid(kp,ki,kd);
        Control_MotorReply(command->type,"ok","applied_next_control_tick");
#else
        Control_MotorReply(command->type,"rejected","closed_loop_disabled");
#endif
        return 1;
    }
    if(strcmp(command->type,"MOTOR_BASE")==0) {
        float base=0;
        const float maximum=MOTOR_CLOSED_LOOP ? CONTROL_SPEED_MAX : MOTOR_MAX_VALUE;
        if(command->param_count!=1 || !Control_ParseNumber(command->params[0],&base) ||
           base<0 || base>maximum || std::floor(base)!=base ||
           (MOTOR_CLOSED_LOOP && base>0 && base<CONTROL_SPEED_MIN)) {
            char reason[96];
            if(MOTOR_CLOSED_LOOP)
                snprintf(reason,sizeof(reason),"expected_integer_encoder_speed_0_or_%d_to_%d",
                         CONTROL_SPEED_MIN, CONTROL_SPEED_MAX);
            else
                snprintf(reason,sizeof(reason),"expected_integer_PWM_0_to_%d",(int)maximum);
            Control_MotorReply(command->type,"rejected",reason);return 1;
        }
#if MOTOR_CLOSED_LOOP
        Control_SetMotorBaseSpeed((int)base);
#else
        Control_SetMotorBasePwm((int)base);
#endif
        Control_MotorReply(command->type,"ok",MOTOR_CLOSED_LOOP ? "encoder_speed_target" : "PWM_target");
        return 1;
    }
#if PARKING_ENABLE
    if(strcmp(command->type, "PARKING") == 0) {
        if(command->param_count == 1 &&
           (strcmp(command->params[0], "0") == 0 || strcmp(command->params[0], "1") == 0))
            g_parking_switch_requested = command->params[0][0] - '0';
        else g_parking_switch_requested = 2;
        return 1;
    }
    if(strcmp(command->type, "PARKING_STATUS") == 0) { g_parking_query_requested = true; return 1; }
    if(strcmp(command->type, "PARKING_RESET") == 0) { Control_ResetParking(); return 1; }
#endif

    if(strcmp(command->type, "SERVO_PID") == 0 && command->param_count >= 3) // 舵机 PID 设置指令
    {
        Control_SetServoPid((float)atof(command->params[0]), (float)atof(command->params[1]), (float)atof(command->params[2]));
        return 1;
    }

    if(strcmp(command->type, "MOTOR_DIFF") == 0 && command->param_count >= 1)
    {
        Control_SetMotorDiff(atoi(command->params[0]));
        printf("[Control] motor diff k = %d\n", g_motor_diff_k.load());
        return 1;
    }

    return 0;
}





