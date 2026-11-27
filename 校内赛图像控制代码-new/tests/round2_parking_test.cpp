#include "parking.h"
#include "board_config.h"
#include <cstdio>
#include <cstdlib>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
struct Sim {
    ParkingController car;
    ParkingVision vision;
    uint64_t now=1000;
    explicit Sim() {vision.frame_id=1;vision.timestamp_ms=now;CHECK(car.Start(now));}
    void Tick(int ms,bool ring=false,int speed=0) {
        for(int i=0;i<ms;i+=5) {
            now+=5;
            if(now%20==0) {
                ++vision.frame_id;vision.timestamp_ms=now;vision.ring_found=ring;
                vision.ring_col=60;vision.ring_row=20;vision.ring_radius=8;
            }
            car.SetWheelSpeeds(speed,speed);car.Update(now,vision);
        }
    }
    void Hold() {Tick(80,true);CHECK(car.State()==PARKING_RING_STOPPING);Tick(400,true);CHECK(car.State()==PARKING_RING_HOLD);}
};
int main() {
    Sim s;s.Tick(400,true,10);CHECK(s.car.State()==PARKING_RING_STOPPING);
    s.Tick(170,true);CHECK(s.car.State()==PARKING_RING_HOLD && s.car.MotorScale(s.now)==0);
    const unsigned run=s.car.Status(s.now).run_id;
    s.car.CompleteModelTask(run,2,true,s.now);s.Tick(900);
    CHECK(s.car.State()==PARKING_RING_HOLD && !s.car.Status(s.now).model_done);
    s.car.CompleteModelTask(run,1,true,s.now);s.Tick(600);
    CHECK(s.car.State()==PARKING_DRIVING);
    s.Tick(1800);s.Hold();CHECK(s.car.RingCount()==2);
    s.car.CompleteModelTask(run,2,true,s.now);s.Tick(1200);CHECK(s.car.State()==PARKING_DRIVING);
    s.Tick(1800);s.Tick(100,true);CHECK(s.car.State()==PARKING_DRIVING && s.car.RingCount()==2);
    Sim timeout;timeout.Hold();timeout.Tick(5200);CHECK(timeout.car.State()==PARKING_FAULT);
    Sim failed;failed.Hold();failed.car.CompleteModelTask(failed.car.Status(failed.now).run_id,1,false,failed.now);
    CHECK(failed.car.State()==PARKING_FAULT);
    Sim moving;moving.Hold();moving.Tick(5,false,1);CHECK(moving.car.State()==PARKING_FAULT);
    Sim stale;stale.Hold();const unsigned old=stale.car.Status(stale.now).run_id;
    stale.car.Cancel(stale.now);CHECK(stale.car.Start(stale.now));stale.Hold();
    stale.car.CompleteModelTask(old,1,true,stale.now);CHECK(!stale.car.Status(stale.now).model_done);
    Sim no_stop;no_stop.Tick(3400,true,10);CHECK(no_stop.car.State()==PARKING_FAULT);
    std::puts("PASS: two local model tasks, verified stop, completion identity, timeout and movement faults");
}
