#include "init.h"
#include "control.h"
#include "encoder.h"
#include "encoder_driver.h"
#include "periodic_timer.h"
#include <cstdio>
#include <cstdlib>
#define CHECK(x) do { if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static int fail_pin=-1,closed=0,stopped=0,communications=0,timers=0,control_inits=0;
static bool reverse=false;
int Encoder_Init(Encoder *encoder,int pin,int) {
    encoder->base_addr=(unsigned)pin;return pin==fail_pin ? -1 : 0;
}
void Encoder_Close(Encoder *) { ++closed; }
double Encoder_UpdatePulse(Encoder *encoder) {
    // 实车日志确认：向前时 raw_l<0、raw_r>0（两轮镜像安装，符号必然相反）。
    // scale 为 (左 −2, 右 +2)，所以两轮乘完都应为正。
    const double forward=encoder->base_addr==ENCODER_LEFT_PWM_PIN ? -3.0 : 4.0;
    return reverse ? -forward : forward;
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
    CHECK(Encoder_GetLeftRaw()<0.0 && Encoder_GetRightRaw()>0.0);
    reverse=true;Encoder_Update();
    CHECK(Encoder_GetLeftSpeed()==-6 && Encoder_GetRightSpeed()==-8);
    reverse=false;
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
    CheckScaling();
    std::puts("PASS: real encoder driver scales and hardware initialization failure blocks closed loop");
#else
    // 开环采集：编码器初始化失败只打印，不阻塞启动（没有编码器也能跑开环）。
    fail_pin=ENCODER_LEFT_PWM_PIN;
    CHECK(systemInit(nullptr,&running)==0);
    CHECK(stopped==0 && communications==1 && timers==1 && control_inits==1);
    Encoder_Update();CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetRightSpeed()==0);
    CheckScaling();
    std::puts("PASS: open-loop keeps running without encoders; driver scales reverse-safe");
#endif
}
