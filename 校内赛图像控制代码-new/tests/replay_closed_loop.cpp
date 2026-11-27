// 闭环回放：用开环采集得到的对象模型（plant.csv，由 tools/build_plant_map.py 生成）
// 驱动真实的 control.cpp 闭环代码，检查 PWM 是否顶到上限、是否触发保护故障。
//
// 用法：replay <base_speed> <plant.csv> [servo_amp] [seconds]
#include "control.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

struct Point {
    double pwm = 0.0, speed = 0.0;
};

static std::vector<Point> g_plant;
static uint64_t g_now_ms = 1000, g_frame_id = 0;
static int g_left_pwm = 0, g_right_pwm = 0;
static double g_truth = 0.0;        // 真实轮速（对象输出）
static double g_tau = 0.25;         // 一阶时间常数，实测 0.2~0.45s

uint64_t Parking_MonotonicMs() { return g_now_ms; }
void Encoder_Update() {}
int Encoder_GetLeftSpeed() { return (int)std::lround(g_truth); }
int Encoder_GetRightSpeed() { return (int)std::lround(g_truth); }
double Encoder_GetLeftRaw() { return Encoder_GetLeftSpeed() * 0.5; }
double Encoder_GetRightRaw() { return Encoder_GetRightSpeed() * 0.5; }
void Motor_Stop() { g_left_pwm = g_right_pwm = 0; }
void Motor_SetPwm(int left, int right) { g_left_pwm = left; g_right_pwm = right; }
void Servo_SetPulse(unsigned int) {}
uint8_t gpio_get_level(const char *) { return 1; }
int VehicleComm_SendText(const char *text) { (void)text; return 0; }

static bool LoadPlant(const char *path)
{
    FILE *file = fopen(path, "r");
    if (!file) {
        fprintf(stderr, "打不开 %s\n", path);
        return false;
    }
    char line[128];
    while (fgets(line, sizeof(line), file)) {
        if (strncmp(line, "pwm", 3) == 0) continue;
        Point point;
        if (sscanf(line, "%lf,%lf", &point.pwm, &point.speed) == 2) g_plant.push_back(point);
    }
    fclose(file);
    return g_plant.size() >= 2;
}

static double PlantSpeed(int pwm)
{
    const double x = std::fabs((double)pwm);
    if (x <= g_plant.front().pwm) return g_plant.front().speed;
    for (size_t i = 1; i < g_plant.size(); ++i) {
        if (x <= g_plant[i].pwm) {
            const Point &a = g_plant[i - 1];
            const Point &b = g_plant[i];
            const double span = b.pwm - a.pwm;
            const double ratio = span > 1e-6 ? (x - a.pwm) / span : 1.0;
            return a.speed + (b.speed - a.speed) * ratio;
        }
    }
    return g_plant.back().speed;
}

static void Tick5ms(double servo_amp, double t)
{
    g_now_ms += 5;
    if (g_now_ms % 20 == 0) {
        // 用正弦摆动模拟视觉中心偏差，让差速真实参与
        const int center = (int)std::lround(IMAGE_CENTER_X + servo_amp * std::sin(t * 2.0 * 3.14159265358979 / 3.0));
        Control_SetTurningCenter(center);
        ParkingVision vision;
        vision.frame_id = ++g_frame_id;
        vision.timestamp_ms = g_now_ms;
        Control_SetParkingVision(vision);
    }
    Control_Update5ms();
    const int pwm = std::max(std::abs(g_left_pwm), std::abs(g_right_pwm));
    const double target = PlantSpeed(pwm);
    g_truth += (target - g_truth) * (0.005 / g_tau);
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "用法: replay <base_speed> <plant.csv> [servo_amp] [seconds]\n");
        return 2;
    }
    const int base = atoi(argv[1]);
    const double servo_amp = argc > 3 ? atof(argv[3]) : 40.0;
    const double seconds = argc > 4 ? atof(argv[4]) : 8.0;
    if (!LoadPlant(argv[2])) return 2;

    Control_Init();
    Control_SetServoPid(6.0f, 0.0f, 2.0f);
    Control_SetMotorBaseSpeed(base);
    Control_SetRunState(1);
    for (int i = 0; i < 2100 / 5; ++i) Tick5ms(servo_amp, i * 0.005);   // 发车延时

    int max_pwm = 0, at_limit = 0, ticks = 0, fault_ticks = 0;
    double error_sum = 0.0;
    int error_count = 0;
    const char *fault = nullptr;
    ControlDriveStatus status;
    const int total = (int)(seconds * 1000.0) / 5;
    for (int i = 0; i < total; ++i) {
        Tick5ms(servo_amp, 2.1 + i * 0.005);
        Control_GetDriveStatus(&status);
        const int pwm = std::max(std::abs(g_left_pwm), std::abs(g_right_pwm));
        if (pwm > max_pwm) max_pwm = pwm;
        if (pwm >= (int)CONTROL_MOTOR_PWM_LIMIT - 5) ++at_limit;
        ++ticks;
        if (status.motor_fault && strcmp(status.motor_fault, "none") != 0) {
            fault = status.motor_fault;
            ++fault_ticks;
            break;
        }
        if (g_now_ms > 3000) {          // 起转以后再看跟踪误差
            error_sum += std::fabs((double)status.speed_goal - g_truth);
            ++error_count;
        }
    }
    Control_GetDriveStatus(&status);
    printf("base=%3d servo=%.0f | 最大PWM=%4d (%.0f%%上限) 贴限%d/%d拍 | 稳态误差=%.1f | 末速=%.1f 目标=%.1f | 故障=%s\n",
           base, servo_amp, max_pwm, 100.0 * max_pwm / CONTROL_MOTOR_PWM_LIMIT, at_limit, ticks,
           error_count ? error_sum / error_count : 0.0, g_truth, status.speed_goal,
           fault ? fault : "none");
    return fault ? 1 : 0;
}

