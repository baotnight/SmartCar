// Exercise the actual main-thread scheduler with a deliberately blocked inference.
#include "control.h"
#include "model.h"
#include "vehicle_comm.h"
#include <future>
#include <chrono>
#include <cstdio>
#include <string>
#include "round2_async.inc" // 测试脚本从实际main.cpp原样提取调度函数。
#include <atomic>
#include <cstdlib>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static ParkingStatus test_status;
static std::promise<void> gate;
static std::shared_future<void> shared_gate;
static std::atomic<int> inferences{0};
static int completed=0;
static std::string last_event;
bool Control_GetParkingStatus(ParkingStatus *s) {*s=test_status;return true;}
void Control_CompleteModelTask(unsigned run,unsigned ring,bool ok) {
    CHECK(run==test_status.run_id && ring==test_status.ring_count && ok);++completed;
}
uint64_t Parking_MonotonicMs() {return 5000;}
int VehicleComm_SendText(const char *text) {last_event=text;return 0;}
const char *Model_CategoryName(int) {return "武器";}
ModelResult Model_InferTask(unsigned run,unsigned ring) {
    ++inferences;shared_gate.wait();ModelResult r;
    r.run=run;r.ring=ring;r.image_index=(int)ring;r.category=0;r.ok=true;r.confidence=.95f;return r;
}
static void NewGate() {gate=std::promise<void>();shared_gate=gate.get_future().share();}
int main() {
    CHECK(!g_model_images_ready);
    test_status.state=PARKING_RING_HOLD;test_status.run_id=1;test_status.ring_count=1;
    NewGate();UpdateModelTask();CHECK(g_model_future.valid());
    // A second main-loop iteration returns while the first inference is still blocked.
    UpdateModelTask();CHECK(completed==0 && g_model_future.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready);
    gate.set_value();CHECK(g_model_future.wait_for(std::chrono::seconds(2))==std::future_status::ready);
    UpdateModelTask();CHECK(completed==1 && !g_model_future.valid());
    UpdateModelTask();CHECK(inferences==1 && !g_model_future.valid());
    test_status.run_id=2;NewGate();UpdateModelTask();CHECK(g_model_future.valid());
    test_status.state=PARKING_IDLE;test_status.run_id=3;
    gate.set_value();CHECK(g_model_future.wait_for(std::chrono::seconds(2))==std::future_status::ready);
    UpdateModelTask();CHECK(completed==1 && last_event.find("stale=1")!=std::string::npos);
    std::puts("PASS: actual async scheduler keeps main loop free and ignores cancelled-run inference");
}
