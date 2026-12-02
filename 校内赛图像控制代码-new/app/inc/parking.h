#ifndef APP_PARKING_H
#define APP_PARKING_H
#include <stdint.h>
#include <stddef.h>

struct ParkingVision {
    uint64_t frame_id = 0, timestamp_ms = 0;
    bool ring_found = false;
    int ring_row = 0, ring_col = 0, ring_radius = 0;
    bool zebra = false, zebra_at_reference = false;
    bool cross_candidate = false, cross_active = false;
    int cross_repaired_rows = 0;
};
enum ParkingState {
    PARKING_IDLE, PARKING_DRIVING, PARKING_RING_STOPPING, PARKING_RING_HOLD,
    PARKING_RING_RESUME, PARKING_FINISH_APPROACH, PARKING_FINISH_STOPPING,
    PARKING_FINISHED, PARKING_FAULT
};
struct ParkingConfig {
    bool ring_enabled = true, finish_enabled = true;
    uint64_t coast_wait_ms = 300, hold_ms = 500, resume_ms = 500;
    uint64_t min_lap_ms = 5000, finish_drive_ms = 300, ring_rearm_ms = 1500;
    bool model_tasks = false, stop_feedback = false;
};
struct ParkingZebraObservation { bool found = false, at_reference = false; };
struct ParkingStatus {
    bool compiled = false, enabled = false, running = false;
    ParkingState state = PARKING_IDLE;
    uint64_t timestamp_ms = 0, frame_id = 0, capture_ms = 0;
    unsigned ring_count = 0;
    unsigned run_id = 0;
    bool model_done = false;
    int ring_hits = 0, zebra_hits = 0;
    bool cross_candidate = false, cross_active = false;
    int cross_repaired_rows = 0;
};
struct ParkingEvent {
    ParkingStatus status;
    const char *event = "";
    const char *reason = "";
    int ring_row = 0, ring_col = 0, ring_radius = 0;
    unsigned dropped_events = 0;
};
ParkingZebraObservation Parking_ObserveZebra(const uint8_t *, int rows, int cols, int stride, uint8_t threshold);
ParkingConfig Parking_DefaultConfig();
uint64_t Parking_MonotonicMs();
const char *Parking_StateName(ParkingState);
int Parking_FormatEvent(const ParkingEvent &, char *, size_t);

class ParkingController {
public:
    explicit ParkingController(const ParkingConfig &config = Parking_DefaultConfig());
    void Reset(); // 只复位比赛，保留本次进程的临时启停设置
    void Cancel(uint64_t now_ms);
    bool Start(uint64_t now_ms);
    void Update(uint64_t now_ms, const ParkingVision &vision);
    void SetEnabled(bool enabled, uint64_t now_ms);
    void SetWheelSpeeds(int left, int right, bool valid = true) {
        left_speed_=left;right_speed_=right;wheel_feedback_valid_=valid;
    }
    void CompleteModelTask(unsigned run, unsigned ring, bool success, uint64_t now_ms);
    void Report(uint64_t now_ms, const char *event, const char *reason = "");
    bool PopEvent(ParkingEvent *);
    ParkingStatus Status(uint64_t now_ms) const;
    ParkingState State() const { return state_; }
    bool Terminal() const { return state_ == PARKING_FINISHED || state_ == PARKING_FAULT; }
    double MotorScale(uint64_t now_ms) const;
    unsigned RingCount() const { return ring_count_; }
private:
    void Transition(ParkingState, uint64_t now_ms, const char *reason);
    void ProcessVision(uint64_t now_ms, const ParkingVision &);
    ParkingConfig config_;
    ParkingState state_ = PARKING_IDLE;
    bool enabled_ = true, ring_armed_ = true, zebra_armed_ = true, start_seen_ = false;
    uint64_t last_update_ms_ = 0, state_since_ms_ = 0, start_ms_ = 0;
    uint64_t last_ring_ms_ = 0, ring_sample_ms_ = 0, zebra_sample_ms_ = 0;
    ParkingVision vision_;
    int ring_hits_ = 0, zebra_hits_ = 0, ring_clear_ = 0, zebra_clear_ = 0;
    unsigned ring_count_ = 0;
    unsigned run_id_ = 1;
    bool model_done_ = false;
    bool wheel_feedback_valid_ = true;
    int left_speed_ = 0, right_speed_ = 0;
    uint64_t stationary_since_ms_ = 0;
    ParkingEvent events_[64];
    size_t event_begin_ = 0, event_size_ = 0;
    unsigned dropped_events_ = 0;
};
#endif
