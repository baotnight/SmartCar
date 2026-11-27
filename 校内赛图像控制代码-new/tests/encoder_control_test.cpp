#include "control.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>

#define CHECK(x) do { if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static uint64_t now_ms=1000;
#if PARKING_ENABLE
static uint64_t frame_id=0;
#endif
static int left_pwm=0,right_pwm=0,left_speed=0,right_speed=0,updates=0;
static int center=IMAGE_CENTER_X;
static bool ring=false;
static std::string reply;
uint64_t Parking_MonotonicMs() { return now_ms; }
void Encoder_Update() { ++updates; }
int Encoder_GetLeftSpeed() { return left_speed; }
int Encoder_GetRightSpeed() { return right_speed; }
void Motor_Stop() { left_pwm=right_pwm=0; }
void Motor_SetPwm(int l,int r) { left_pwm=l;right_pwm=r; }
void Servo_SetPulse(unsigned int) {}
uint8_t gpio_get_level(const char *) { return 1; }
int VehicleComm_SendText(const char *text) { reply=text;return 0; }
static void Tick(int ms=5) {
    for(int elapsed=0;elapsed<ms;elapsed+=5) {
        now_ms+=5;
        if(now_ms%20==0) {
            Control_SetTurningCenter(center);
#if PARKING_ENABLE
            ParkingVision v;v.frame_id=++frame_id;v.timestamp_ms=now_ms;
            v.ring_found=ring;v.ring_row=20;v.ring_col=40;v.ring_radius=8;
            Control_SetParkingVision(v);
#endif
        }
        Control_Update5ms();
    }
}
static ControlDriveStatus Status() {
    ControlDriveStatus s;CHECK(Control_GetDriveStatus(&s));return s;
}
static void Command(const char *text, bool accepted=true) {
    ProtocolCommand c;CHECK(Protocol_ParseCommand(text,&c)==0);
    reply.clear();CHECK(Control_HandleCommand(&c)==1);
    if(std::strncmp(text,"MOTOR_",6)==0 && std::strcmp(text,"MOTOR_STATUS")!=0)
        CHECK(reply.find(accepted ? "status=ok" : "status=rejected")!=std::string::npos);
    Tick();
}
static void Init() {
    center=IMAGE_CENTER_X;ring=false;left_speed=right_speed=0;
    Control_Init();Control_SetServoPid(0,0,0);Tick(40);
}
static void Start() {
    Control_SetRunState(1);
#if PARKING_ENABLE
    Tick(2100);
#else
    Tick(100);
#endif
    CHECK(Control_IsRunning());
}
static void Stop() { Control_SetRunState(0);Tick();CHECK(left_pwm==0 && right_pwm==0); }

int main() {
    Init();CHECK(Status().base_speed==0);
    Command("MOTOR_BASE,3000",false);CHECK(Status().base_speed==0);
    Command("MOTOR_BASE,nan",false);Command("MOTOR_BASE,-1",false);
    Command("MOTOR_BASE,10junk",false);Command("MOTOR_PID,20,nan,0",false);
    Command("MOTOR_PID,-1,0,0",false);
    Command("MOTOR_PID,1e38,0,0",false);
    Start();Tick(400);CHECK(left_pwm==0 && right_pwm==0);Stop();
    Command("MOTOR_PID,20,10,0");Command("MOTOR_BASE,20");
    CHECK(Status().motor_kp==20 && Status().motor_ki==10);
    Control_SetRunState(1);
#if PARKING_ENABLE
    Command("MOTOR_BASE,30",false); // START请求/待发车时同样不能调参。
    Tick(2200);
#else
    Tick(200);
#endif
    left_speed=right_speed=1; // 正常测速场景在启动后收到正向反馈。
    Tick(1500);CHECK(Control_IsRunning());
    CHECK(std::fabs(Status().target_speed-20)<0.05f);
    CHECK(left_pwm*MOTOR_CLOSED_LOOP_LEFT_POLARITY>0 &&
          right_pwm*MOTOR_CLOSED_LOOP_RIGHT_POLARITY>0);
    CHECK(updates>0);
    Command("MOTOR_BASE,30",false);CHECK(Status().base_speed==20);
    Command("MOTOR_PID,50,0,0",false);CHECK(Status().motor_kp==20);
    left_speed=right_speed=10;Tick(5);const int loaded_pwm=Status().left_pwm;
    left_speed=right_speed=25;Tick(5);CHECK(Status().left_pwm<loaded_pwm);
    CHECK(Status().left_pwm>=0 && Status().right_pwm>=0);
    Command("MOTOR_STATUS");CHECK(reply.find("closed_loop=1")!=std::string::npos);
    CHECK(reply.find("left_speed=25")!=std::string::npos);
    left_speed=right_speed=0;
    center=90;Tick(300);CHECK(std::fabs(Status().speed_goal-16)<0.05f);
    center=115;Tick(300);CHECK(std::fabs(Status().speed_goal-13)<0.05f);
    CHECK(std::abs(left_pwm)<=CONTROL_MOTOR_PWM_LIMIT);
#if PARKING_ENABLE
    Command("PARKING,0");ring=true;Tick(100);
    CHECK(std::fabs(Status().speed_goal-13)<0.05f); // SPECIAL不得覆盖急弯低档。
#endif
    Stop();CHECK(Status().target_speed==0 && Status().left_pwm==0);
    // STOP清除PID累加输出，重新启动必须从低输出重新加速。
    center=IMAGE_CENTER_X;ring=false;Command("MOTOR_PID,20,0,0");Start();Tick(1200);
    CHECK(Status().left_pwm>0 && Status().left_pwm<500);Stop();
    Command("MOTOR_BASE,0");Start();Tick(200);CHECK(left_pwm==0 && right_pwm==0);Stop();
#if PARKING_ENABLE
    Init();Command("MOTOR_BASE,20");Start();Tick(1100);
    ring=true;Tick(80);CHECK(Control_IsRunning() && left_pwm==0 && right_pwm==0);
    CHECK(Status().left_target==0);
    ring=false;Tick(1400);CHECK(Control_IsRunning() && Status().left_pwm>0);
    Stop();Command("PARKING,0");Tick(1500);CHECK(left_pwm==0 && right_pwm==0);
#endif

    Init();Command("MOTOR_BASE,1");Start();Tick(CONTROL_MOTOR_STALL_TIMEOUT_MS+100);
    CHECK(!Control_IsRunning() && left_pwm==0 && right_pwm==0);
    CHECK(std::strcmp(Status().motor_fault,"encoder_no_motion_left")==0);
    left_speed=right_speed=1;Control_SetRunState(1);Tick(2200);
    CHECK(!Control_IsRunning() && left_pwm==0 && right_pwm==0);
#if PARKING_ENABLE
    Command("PARKING_RESET");CHECK(std::strcmp(Status().motor_fault,"none")==0);
#endif

    Init();Command("MOTOR_BASE,1");Start();
    right_speed=-2;Tick(); // 在反馈进入PID之前停机，防止正反馈失控。
    CHECK(!Control_IsRunning() && left_pwm==0 && right_pwm==0);
    Command("MOTOR_STATUS");CHECK(reply.find("fault=encoder_reverse_right")!=std::string::npos);

    Init();Command("MOTOR_BASE,1");Start();
    left_speed=30;Tick(); // 模拟拨轮后速度到达远高于当前目标的值。
    CHECK(!Control_IsRunning() && left_pwm==0 && right_pwm==0);
    CHECK(std::strcmp(Status().motor_fault,"encoder_overspeed_left")==0);

    Init();Command("MOTOR_PID,100000,0,0");Command("MOTOR_BASE,20");
    Start();const int pwm_before=Status().left_pwm;
    Tick();CHECK(Status().left_pwm-pwm_before<=
                 CONTROL_MOTOR_PWM_RISE_PER_SECOND*CONTROL_PERIOD_MS/1000.0f+1);
    std::puts("PASS: encoder closed loop, feedback response, speed scheduling, commands, STOP and parking");
    std::puts("PASS: reverse, overspeed and no-motion feedback stop both motors and latch; PWM rise is bounded");
}
