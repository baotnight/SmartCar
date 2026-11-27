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
    const double forward=encoder->base_addr==ENCODER_LEFT_PWM_PIN ? 3.0 : -4.0;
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
int main() {
    volatile int running=1;
    fail_pin=ENCODER_LEFT_PWM_PIN;
    CHECK(systemInit(nullptr,&running)==-1);
    CHECK(stopped==1 && communications==0 && timers==0 && control_inits==0);
    fail_pin=ENCODER_RIGHT_PWM_PIN;
    CHECK(systemInit(nullptr,&running)==-1 && closed==1);
    Encoder_Update();CHECK(Encoder_GetLeftSpeed()==0 && Encoder_GetRightSpeed()==0);
    fail_pin=-1;
    CHECK(systemInit(nullptr,&running)==0);
    CHECK(communications==1 && timers==1 && control_inits==1);
    Encoder_Update();CHECK(Encoder_GetLeftSpeed()==6 && Encoder_GetRightSpeed()==8);
    reverse=true;Encoder_Update();CHECK(Encoder_GetLeftSpeed()==-6 && Encoder_GetRightSpeed()==-8);
    std::puts("PASS: real encoder driver scales and hardware initialization failure blocks closed loop");
}
