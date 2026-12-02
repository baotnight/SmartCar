#include "init.h"
#include "control.h"
#include "encoder.h"
#include "encoder_driver.h"
#include "periodic_timer.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <thread>
#define CHECK(x) do { if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static int fail_pin=-1,closed=0,stopped=0,communications=0,timers=0,control_inits=0;
static double left_pulse=3.0,right_pulse=-4.0;
int Encoder_Init(Encoder *encoder,int pin,int) {
    encoder->base_addr=(unsigned)pin;return pin==fail_pin ? -1 : 0;
}
void Encoder_Close(Encoder *) { ++closed; }
double Encoder_UpdatePulse(Encoder *encoder) {
    // 实车日志（2026-11-27 开环采集，见 docs/6.md）确认：前进命令下 raw_l>0、raw_r<0
    // （两轮镜像安装，符号必然相反）。scale 为 (左 +2, 右 −2)，所以两轮乘完都为正。
    return encoder->base_addr==ENCODER_LEFT_PWM_PIN ? left_pulse : right_pulse;
}
int Motor_Init() { return 0; }
int Servo_Init() { return 0; }
void Motor_Stop() { ++stopped; }
void Control_Init() { ++control_inits; }
void Control_Update5ms() {}
int VehicleComm_Init(const char *,uint16_t) { ++communications;return 0; }
int VehicleComm_Start(VehicleComm_CommandCallback) { return 0; }
int Image_Init() { return 0; }
int PeriodicTimer_InitMs(uint32_t ms,PeriodicTimer_Callback) {
    CHECK(ms==5);++timers;return 0;
}
static void CheckScaling() {
    fail_pin=-1;
    CHECK(Encoder_DriverInit()==0);
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==6 && Encoder_GetRightSpeed()==8);
    CHECK(Encoder_GetLeftRaw()>0.0 && Encoder_GetRightRaw()<0.0);
    left_pulse=-3.0;right_pulse=4.0;
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==-6 && Encoder_GetRightSpeed()==-8);
}
static void CheckFeedbackFiltering() {
    left_pulse=ENCODER_MAX_ABS_RAW+1.0;
    right_pulse=-left_pulse;
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetRightSpeed()==0);
    CHECK(Encoder_GetLeftRaw()==left_pulse && Encoder_GetRightRaw()==right_pulse);

    left_pulse=std::numeric_limits<double>::quiet_NaN();
    right_pulse=std::numeric_limits<double>::infinity();
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetRightSpeed()==0);

    left_pulse=12.0;right_pulse=-10.0;
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==24 && Encoder_GetRightSpeed()==20);

    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    left_pulse=-12.0;right_pulse=-11.0;
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetLeftRaw()==-12.0);
    CHECK(Encoder_GetRightSpeed()==22);

    left_pulse=13.0;
    Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==26 && Encoder_GetRightSpeed()==22);
}
int main() {
    volatile int running=1;
#if MOTOR_CLOSED_LOOP
    // 闭环：编码器初始化失败必须拒绝启动，防止没有反馈时失控。
    fail_pin=ENCODER_LEFT_PWM_PIN;
    CHECK(systemInit(nullptr,&running)==-1);
    CHECK(stopped==1 && communications==0 && timers==0 && control_inits==0);
    fail_pin=ENCODER_RIGHT_PWM_PIN;
    CHECK(systemInit(nullptr,&running)==-1 && closed==1);
    Encoder_Update();CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetRightSpeed()==0);
    fail_pin=-1;
    CHECK(systemInit(nullptr,&running)==0);
    CHECK(communications==1 && timers==1 && control_inits==1);
#else
    // 开环采集：编码器初始化失败只打印，不阻塞启动（没有编码器也能跑开环）。
    fail_pin=ENCODER_LEFT_PWM_PIN;
    CHECK(systemInit(nullptr,&running)==0);
    CHECK(stopped==0 && communications==1 && timers==1 && control_inits==1);
    Encoder_Update();CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetRightSpeed()==0);
#endif
    CheckScaling();
    CheckFeedbackFiltering();
    std::puts("PASS: encoder initialization, scaling, outlier and stale-period handling");
}
