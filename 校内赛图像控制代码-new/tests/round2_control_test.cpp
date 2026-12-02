#include "control.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static uint64_t now=1000,frame=0;
static int begin=1,reset=1,left=0,right=0;
static bool ring=false;
static bool invalid_feedback=false;
static std::string reply;
uint64_t Parking_MonotonicMs() {return now;}
void Encoder_Update() {}
int Encoder_GetLeftSpeed() {return 0;}
int Encoder_GetRightSpeed() {return 0;}
double Encoder_GetLeftRaw() {return invalid_feedback ? 666.667 : 0;}
double Encoder_GetRightRaw() {return 0;}
void Motor_Stop() {left=right=0;}
void Motor_SetPwm(int l,int r) {left=l;right=r;}
void Servo_SetPulse(unsigned int) {}
uint8_t gpio_get_level(const char *p) {return std::strcmp(p,KEY_BEGIN)==0 ? begin : reset;}
int VehicleComm_SendText(const char *s) {reply=s;return 0;}
static void Tick(int ms=5) {
    for(int i=0;i<ms;i+=5) {
        now+=5;
        if(now%20==0) {
            Control_SetTurningCenter(IMAGE_CENTER_X);ParkingVision v;
            v.frame_id=++frame;v.timestamp_ms=now;v.ring_found=ring;
            v.ring_row=20;v.ring_col=60;v.ring_radius=8;Control_SetParkingVision(v);
        }
        Control_Update5ms();
    }
}
static void Reject(const char *s) {
    ProtocolCommand c;CHECK(Protocol_ParseCommand(s,&c)==0);reply.clear();
    CHECK(Control_HandleCommand(&c)==1 && reply.find("status=rejected")!=std::string::npos);Tick();
}
static void PressBegin() {begin=0;Tick(50);begin=1;Tick(40);}
static bool Driving() {
    ControlDriveStatus s;Control_GetDriveStatus(&s);
    return Control_IsRunning() && s.left_pwm>0 && s.right_pwm>0 && left!=0 && right!=0;
}
int main() {
    Control_Init();Control_SetServoPid(0,0,0);Control_SetMotorBaseSpeed(20);Tick(40);
    Reject("START");Reject("STOP");Reject("PARKING,0");Reject("PARKING_RESET");
    PressBegin();Tick(2300);CHECK(!Control_IsRunning()); // 图片未就绪不能物理发车。
    Control_SetModelImagesReady(true);PressBegin();Tick(1800);CHECK(!Control_IsRunning());
    Tick(300);CHECK(Driving());
    Reject("MOTOR_BASE,30");Reject("PARKING,0");Reject("STOP");CHECK(Control_IsRunning());
    ring=true;Tick(80);CHECK(left==0 && right==0);
    invalid_feedback=true;Tick(450);
    ParkingStatus s;CHECK(Control_GetParkingStatus(&s) && s.state==PARKING_RING_STOPPING);
    invalid_feedback=false;Tick(200);
    CHECK(Control_GetParkingStatus(&s) && s.state==PARKING_RING_HOLD);
    Tick(800);CHECK(left==0 && right==0);
    Control_CompleteModelTask(s.run_id,s.ring_count,true);ring=false;Tick(700);
    CHECK(Driving());
    Control_SetRunState(0);Tick();CHECK(left==0 && right==0); // 内部/信号安全停机仍有效。
    std::puts("PASS: physical launch, missing-image interlock, competition command rejection and model resume");
}
