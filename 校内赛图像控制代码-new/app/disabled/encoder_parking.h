// 原编码器停车实现，按要求整段注释保留，不参与当前构建。
#if 0
#ifndef APP_PARKING_H
#define APP_PARKING_H

#include <stdint.h>

// 图像线程只提交值快照；控制线程独占状态机，不直接共享图像全局变量。
struct ParkingVision {
    uint64_t frame_id = 0;
    uint64_t timestamp_ms = 0;
    bool ring_found = false;
    int ring_row = 0;
    int ring_col = 0;
    int ring_radius = 0;
    bool zebra = false;
    bool zebra_at_reference = false;
};

enum ParkingState {
    PARKING_IDLE, PARKING_DRIVING, PARKING_RING_STOPPING, PARKING_RING_HOLD,
    PARKING_RING_RESUME, PARKING_FINISH_APPROACH, PARKING_FINISH_STOPPING,
    PARKING_FINISHED, PARKING_FAULT
};

struct ParkingConfig {
    bool ring_enabled;
    bool finish_enabled;
    bool calibrated;
    double encoder_mm_per_unit_second;
    double zebra_ref_to_axle_mm;
    double coast_mm;
    double finish_offset_mm;
    double min_lap_mm;
    uint64_t min_lap_ms;
};

struct ParkingZebraObservation {
    bool found = false;
    bool at_reference = false;
};

// 输入与ImagePoint相同：第0行是图像底行，stride为每行字节数。
ParkingZebraObservation Parking_ObserveZebra(const uint8_t *image, int rows, int cols,
                                           int stride, uint8_t threshold);

ParkingConfig Parking_DefaultConfig();
uint64_t Parking_MonotonicMs();
const char *Parking_StateName(ParkingState state);

class ParkingController {
public:
    explicit ParkingController(const ParkingConfig &config = Parking_DefaultConfig());
    void Reset();                  // 仅由控制线程在待机/终态调用
    void Cancel();                 // STOP取消一切自动恢复
    bool Start(uint64_t now_ms, bool encoder_available);
    void Update(uint64_t now_ms, double left_speed, double right_speed,
                bool encoder_available, const ParkingVision &vision);
    ParkingState State() const { return state_; }
    bool Terminal() const { return state_ == PARKING_FINISHED || state_ == PARKING_FAULT; }
    double MotorScale(uint64_t now_ms) const;
    double DistanceMm() const { return distance_mm_; }
    unsigned RingCount() const { return ring_count_; }
    const char *FaultReason() const { return fault_reason_; }

private:
    void Fail(const char *reason);
    void BeginStop(ParkingState state, uint64_t now_ms);
    void ProcessVision(uint64_t now_ms, const ParkingVision &vision, double observed_mm);
    bool CheckStill(uint64_t now_ms, double left_mm_s, double right_mm_s);

    ParkingConfig config_;
    ParkingState state_ = PARKING_IDLE;
    const char *fault_reason_ = "";
    uint64_t last_update_ms_ = 0, state_since_ms_ = 0, still_since_ms_ = 0;
    bool still_tracking_ = false;
    double distance_mm_ = 0.0;
    uint64_t last_frame_id_ = 0, last_frame_ms_ = 0;
    int ring_hits_ = 0, ring_clear_ = 0, zebra_hits_ = 0, zebra_clear_ = 0;
    int ring_row_ = 0, ring_col_ = 0, ring_radius_ = 0;
    bool ring_armed_ = true, zebra_armed_ = true;
    double last_ring_mm_ = 0.0;
    uint64_t last_ring_ms_ = 0;
    unsigned ring_count_ = 0;
    bool start_pending_ = false, start_passed_ = false;
    double start_line_mm_ = 0.0, finish_line_mm_ = 0.0;
    uint64_t start_passed_ms_ = 0;
};

#endif

#endif
