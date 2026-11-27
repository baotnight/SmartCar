#include "control.h"
#include "parking.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define CHECK(x) do { if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static uint64_t now_ms=1000;
#if PARKING_ENABLE
static uint64_t frame_id=0;
#endif
static int left_pwm=0,right_pwm=0,begin=1,reset=1,encoder_reads=0;
static bool ring=false,zebra=false;
uint64_t Parking_MonotonicMs() { return now_ms; }
void Encoder_Update() { ++encoder_reads; }
int Encoder_GetLeftSpeed() { ++encoder_reads; return 0; }
int Encoder_GetRightSpeed() { ++encoder_reads; return 0; }
void Motor_Stop() { left_pwm=right_pwm=0; }
void Motor_SetPwm(int l,int r) { left_pwm=l; right_pwm=r; }
void Servo_SetPulse(unsigned int) {}
int VehicleComm_SendText(const char *) { return 0; }
uint8_t gpio_get_level(const char *p) { return std::strcmp(p,KEY_BEGIN)==0 ? begin : reset; }
static void Tick(int ms=5) {
    for(int elapsed=0;elapsed<ms;elapsed+=5) {
        now_ms+=5;
#if PARKING_ENABLE
        if(now_ms%20==0) {
            ParkingVision v; v.frame_id=++frame_id; v.timestamp_ms=now_ms;
            v.ring_found=ring; v.ring_row=20; v.ring_col=40; v.ring_radius=8;
            v.zebra=v.zebra_at_reference=zebra; Control_SetParkingVision(v);
        }
#endif
        Control_Update5ms();
    }
}
#if PARKING_ENABLE
static void Command(const char *text) {
    ProtocolCommand cmd; CHECK(Protocol_ParseCommand(text,&cmd)==0);
    CHECK(Control_HandleCommand(&cmd)==1); Tick();
}
#endif
static void Init() {
    begin=reset=1; ring=zebra=false;
    Control_Init(); Control_SetServoPid(0,0,0); Control_SetMotorBasePwm(1000); Tick(40);
}
int main() {
    Init();
#if PARKING_ENABLE
    Control_SetRunState(1); Tick(2000); CHECK(left_pwm==0);
    Tick(5); CHECK(Control_IsRunning() && left_pwm>0 && right_pwm<0);
    ring=true; Tick(60); CHECK(left_pwm==0 && Control_IsRunning());
    Control_SetRunState(1); Tick(100); CHECK(left_pwm==0);
    Command("PARKING,0"); Tick(550); CHECK(left_pwm>0);
    ParkingStatus status; CHECK(Control_GetParkingStatus(&status) && !status.enabled);
    Command("PARKING,1"); Tick(100); CHECK(left_pwm>0);
    ring=false; Tick(1800); ring=true; Tick(60); CHECK(left_pwm==0);
    Control_SetRunState(0); Command("PARKING,0"); Tick(1500);
    CHECK(!Control_IsRunning() && left_pwm==0); // 关闭自动停车不能撤销STOP
    Command("PARKING_STATUS"); Command("PARKING,garbage");
    ParkingEvent e; bool error=false; while(Control_PopParkingEvent(&e))
        if(std::strcmp(e.event,"command_error")==0) error=true;
    CHECK(Control_GetParkingStatus(&status) && error && !status.enabled);
    Init(); Control_SetRunState(1); Tick(500); Control_SetRunState(0); Tick(2200);
    CHECK(!Control_IsRunning() && left_pwm==0);
    Init(); Control_SetRunState(1); Tick(2020);
    zebra=true; Tick(100); zebra=false; Tick(6500); zebra=true; Tick(800);
    CHECK(!Control_IsRunning() && left_pwm==0);
    Command("PARKING,0"); Control_SetRunState(1); Tick(2100);
    CHECK(!Control_IsRunning() && left_pwm==0);
    Command("PARKING_RESET"); zebra=false; Control_SetRunState(1); Tick(2020);
    CHECK(Control_IsRunning());
    std::puts("PASS: real control integration, no encoders, runtime commands, STOP priority and finish reset");
#else
    Control_SetRunState(1); Tick(); CHECK(Control_IsRunning() && left_pwm>0 && right_pwm<0);
    Control_SetRunState(0); Tick(); CHECK(!Control_IsRunning() && left_pwm==0);
    std::puts("PASS: macro-off legacy START/STOP");
#endif
#if !ENCODER_ENABLE
    CHECK(encoder_reads==0);
#endif
}
