#include "parking.h"
#include "board_config.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define CHECK(x) do { if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
struct Sim {
    ParkingController p;
    ParkingVision frame;
    uint64_t now = 1000;
    explicit Sim(ParkingConfig config = Parking_DefaultConfig()) : p(config) {
        CHECK(p.Start(now)); frame.ring_row = 20; frame.ring_col = 40; frame.ring_radius = 8;
    }
    void Tick(bool fresh = true, uint64_t dt = 20) {
        now += dt; if(fresh) { ++frame.frame_id; frame.timestamp_ms = now; } p.Update(now, frame);
    }
    void Ticks(int n) { while(n--) Tick(); }
    void Clear(int n = PARKING_CLEAR_FRAMES) { frame.ring_found = frame.zebra = frame.zebra_at_reference = false; Ticks(n); }
    void Ring() { frame.ring_found = true; Ticks(PARKING_CONFIRM_FRAMES); }
    void Zebra() { frame.zebra = frame.zebra_at_reference = true; Ticks(PARKING_CONFIRM_FRAMES); }
};
static void RingTests()
{
    Sim s; s.frame.ring_found = true; s.Ticks(PARKING_CONFIRM_FRAMES-1);
    CHECK(s.p.State()==PARKING_DRIVING); s.Tick();
    CHECK(s.p.State()==PARKING_RING_STOPPING && s.p.MotorScale(s.now)==0);
    s.Ticks(PARKING_COAST_WAIT_MS/20); CHECK(s.p.State()==PARKING_RING_HOLD);
    s.Ticks(PARKING_HOLD_MS/20-1); CHECK(s.p.MotorScale(s.now)==0);
    s.Tick(); CHECK(s.p.State()==PARKING_RING_RESUME);
    s.Ticks(10); CHECK(s.p.MotorScale(s.now)>0 && s.p.MotorScale(s.now)<1);
    s.Ticks(60); CHECK(s.p.State()==PARKING_DRIVING && s.p.RingCount()==1);
    s.Clear(); s.Ring(); CHECK(s.p.RingCount()==2);
    s.p.Cancel(s.now); s.Ticks(100); CHECK(s.p.State()==PARKING_IDLE && s.p.MotorScale(s.now)==0);
    Sim duplicates; duplicates.frame.ring_found=true; duplicates.Tick();
    for(int i=0;i<8;++i) duplicates.Tick(false);
    CHECK(duplicates.p.State()==PARKING_DRIVING);
    Sim jump; jump.frame.ring_found=true; jump.Ticks(2); jump.frame.ring_col+=50; jump.Tick();
    CHECK(jump.p.State()==PARKING_DRIVING);
    Sim gap; gap.frame.ring_found=true; gap.Ticks(2); gap.frame.frame_id+=2; gap.Tick();
    CHECK(gap.p.State()==PARKING_DRIVING);
}
static void RuntimeAndFinishTests()
{
    Sim s; s.p.SetEnabled(false,s.now); s.Ring(); s.Ticks(100);
    CHECK(s.p.State()==PARKING_DRIVING && s.p.RingCount()==0);
    s.p.SetEnabled(true,s.now); s.Ticks(10);
    CHECK(s.p.State()==PARKING_DRIVING); s.Clear(); s.Ring();
    CHECK(s.p.State()==PARKING_RING_STOPPING);
    s.p.SetEnabled(false,s.now); CHECK(s.p.State()==PARKING_RING_RESUME);
    s.Ticks(30); CHECK(s.p.State()==PARKING_DRIVING);
    s.p.Cancel(s.now); s.p.SetEnabled(true,s.now); CHECK(s.p.State()==PARKING_IDLE);
    Sim lap; lap.Zebra(); lap.Ticks(300); CHECK(lap.p.State()==PARKING_DRIVING);
    lap.Clear(); lap.Zebra(); CHECK(lap.p.State()==PARKING_FINISH_APPROACH);
    lap.Ticks(PARKING_FINISH_DRIVE_MS/20); CHECK(lap.p.State()==PARKING_FINISH_STOPPING);
    CHECK(lap.p.MotorScale(lap.now)==0); lap.Ticks(PARKING_COAST_WAIT_MS/20);
    CHECK(lap.p.State()==PARKING_FINISHED && lap.p.RingCount()==0);
    lap.p.SetEnabled(false,lap.now); CHECK(!lap.p.Start(lap.now));
    lap.p.Cancel(lap.now); CHECK(lap.p.State()==PARKING_FINISHED);
    lap.p.Reset(); CHECK(!lap.p.Status(lap.now).enabled); CHECK(lap.p.Start(lap.now));
    Sim early; early.Zebra(); early.Clear(); early.Zebra(); CHECK(early.p.State()==PARKING_DRIVING);
    ParkingConfig config=Parking_DefaultConfig(); config.ring_enabled=config.finish_enabled=false;
    Sim disabled(config); disabled.Ring(); disabled.Zebra(); disabled.Clear(300); disabled.Zebra();
    CHECK(disabled.p.State()==PARKING_DRIVING && disabled.p.RingCount()==0);
}
static void FaultAndEventTests()
{
    Sim stale; stale.Tick(); for(int i=0;i<14;++i) stale.Tick(false);
    CHECK(stale.p.State()==PARKING_FAULT);
    Sim blocked; blocked.Tick(); blocked.Tick(true,101); CHECK(blocked.p.State()==PARKING_FAULT);
    Sim order; order.Ticks(2); order.frame.frame_id=1; order.Tick(false); CHECK(order.p.State()==PARKING_FAULT);
    Sim events; events.Ring(); ParkingEvent e; bool confirmed=false;
    while(events.p.PopEvent(&e)) {
        if(std::strcmp(e.event,"ring_confirmed")==0) {
            confirmed=true; CHECK(e.status.frame_id==3 && e.status.capture_ms==events.now);
            char text[1024]; CHECK(Parking_FormatEvent(e,text,sizeof(text))>0);
            CHECK(std::strstr(text,"mode=VISION_TIMER") && std::strstr(text,"frame_id=3"));
            char tiny[2]; CHECK(Parking_FormatEvent(e,tiny,sizeof(tiny))==-1);
        }
    }
    CHECK(confirmed);
    for(int i=0;i<100;++i) events.p.Report(events.now,"status");
    int count=0; unsigned dropped=0;
    while(events.p.PopEvent(&e)) {++count; dropped=e.dropped_events;}
    CHECK(count==64 && dropped>0);
    Sim cross;cross.frame.cross_candidate=true;cross.Tick();
    cross.frame.cross_active=true;cross.frame.cross_repaired_rows=20;cross.Tick();
    bool found=false;
    while(cross.p.PopEvent(&e)) if(std::strcmp(e.event,"cross_confirmed")==0) {
        found=true;CHECK(e.status.frame_id==2 && e.status.cross_repaired_rows==20);
    }
    CHECK(found && cross.p.State()==PARKING_DRIVING); // 十字事件只留证，不触发圆环停车
}
static void ZebraImages()
{
    uint8_t image[97][160]; std::memset(image,255,sizeof(image));
    CHECK(!Parking_ObserveZebra(&image[0][0],97,160,160,127).found);
    for(int row=5;row<=20;++row) for(int stripe=0;stripe<5;++stripe)
        for(int col=25+stripe*20;col<30+stripe*20;++col) image[row][col]=0;
    auto z=Parking_ObserveZebra(&image[0][0],97,160,160,127); CHECK(z.found && z.at_reference);
    std::memset(image[PARKING_ZEBRA_REFERENCE_ROW],255,160);
    z=Parking_ObserveZebra(&image[0][0],97,160,160,127); CHECK(z.found && !z.at_reference);
    CHECK(!Parking_ObserveZebra(nullptr,97,160,160,127).found);
}
int main() {
    RingTests(); RuntimeAndFinishTests(); FaultAndEventTests(); ZebraImages();
    std::puts("PASS: vision/timer parking, runtime switch, STOP/latch, faults, exact-frame events and zebra images");
}
