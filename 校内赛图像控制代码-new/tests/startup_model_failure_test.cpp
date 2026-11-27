#include "init.h"
#include "control.h"
#include "periodic_timer.h"
#include <cstdio>
#include <cstdlib>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static int stops=0,comm_inits=0,comm_starts=0,cameras=0,timers=0,models=0;
static bool model_ok=false;
int Motor_Init() {return 0;}
int Servo_Init() {return 0;}
int Encoder_DriverInit() {return 0;}
void Motor_Stop() {++stops;}
void Control_Init() {}
void Control_Update5ms() {}
int Model_Init() {++models;return model_ok ? 0 : -1;}
int VehicleComm_Init(const char *,uint16_t) {++comm_inits;return 0;}
int VehicleComm_Start(VehicleComm_CommandCallback) {++comm_starts;return 0;}
int Image_Init() {++cameras;return 0;}
int PeriodicTimer_InitMs(uint32_t,PeriodicTimer_Callback) {++timers;return 0;}
int main() {
    volatile int running=1;
    CHECK(systemInit(nullptr,&running)==-1);
    CHECK(stops==1 && models==1 && comm_inits==0 && comm_starts==0 && cameras==0 && timers==0);
    model_ok=true;CHECK(systemInit(nullptr,&running)==0);
    CHECK(models==2 && comm_inits==1 && comm_starts==1 && cameras==1 && timers==1);
    std::puts("PASS: missing model fails before any communication threads or control timer start");
}
