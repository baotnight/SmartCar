#include "parking.h"
#include "board_config.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

static_assert(PARKING_CONFIRM_FRAMES > 0 && PARKING_CLEAR_FRAMES > 0, "invalid frame counts");
static_assert(PARKING_ZEBRA_REFERENCE_ROW >= 5 && PARKING_ZEBRA_REFERENCE_ROW <= 20, "invalid zebra row");
ParkingZebraObservation Parking_ObserveZebra(const uint8_t *image, int rows, int cols, int stride, uint8_t threshold)
{
    ParkingZebraObservation result;
    if(!image || rows <= 20 || cols < 2 || stride < cols) return result;
    int run = 0, longest = 0;
    for(int row = 5; row <= 20; ++row) {
        const uint8_t *pixels = image + row * stride;
        int whites = 0, blacks = 0, width = 1;
        bool previous = pixels[0] > threshold;
        for(int col = 1; col < cols; ++col) {
            bool white = pixels[col] > threshold;
            if(white == previous) ++width;
            else {
                if(width >= 2) {
                    if(previous) ++whites;
                    else if(col - width > 0) ++blacks;
                }
                previous = white; width = 1;
            }
        }
        if(previous && width >= 2) ++whites;
        bool striped = whites >= 5 && blacks >= 4;
        run = striped ? run + 1 : 0;
        longest = std::max(longest, run);
        if(row == PARKING_ZEBRA_REFERENCE_ROW) result.at_reference = striped;
    }
    result.found = longest >= 3;
    return result;
}
ParkingConfig Parking_DefaultConfig()
{
    return {PARKING_RING_ENABLE != 0, PARKING_FINISH_ENABLE != 0,
            PARKING_COAST_WAIT_MS, PARKING_HOLD_MS, PARKING_RESUME_MS,
            PARKING_MIN_LAP_MS, PARKING_FINISH_DRIVE_MS, PARKING_RING_REARM_MS,
            ROUND2_MODEL_ENABLE != 0, ROUND2_STOP_FEEDBACK_ENABLE != 0};
}
uint64_t Parking_MonotonicMs()
{
    return (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
const char *Parking_StateName(ParkingState state)
{
    switch(state) {
    case PARKING_IDLE: return "IDLE";
    case PARKING_DRIVING: return "DRIVING";
    case PARKING_RING_STOPPING: return "RING_STOPPING";
    case PARKING_RING_HOLD: return "RING_HOLD";
    case PARKING_RING_RESUME: return "RING_RESUME";
    case PARKING_FINISH_APPROACH: return "FINISH_APPROACH";
    case PARKING_FINISH_STOPPING: return "FINISH_STOPPING";
    case PARKING_FINISHED: return "FINISHED";
    case PARKING_FAULT: return "FAULT";
    }
    return "UNKNOWN";
}
int Parking_FormatEvent(const ParkingEvent &e, char *out, size_t size)
{
    if(!out || size == 0) return -1;
    const auto &s = e.status;
    int n = std::snprintf(out, size,
        "PARKING_EVENT;mode=VISION_TIMER;compiled=%d;enabled=%d;running=%d;event=%s;reason=%s;"
        "timestamp_ms=%llu;frame_id=%llu;capture_ms=%llu;state=%s;rings=%u;run_id=%u;model_done=%d;"
        "ring_hits=%d;zebra_hits=%d;ring_row=%d;ring_col=%d;ring_radius=%d;dropped_events=%u;"
        "cross=%d;cross_candidate=%d;cross_repaired=%d",
        s.compiled, s.enabled, s.running, e.event, e.reason,
        (unsigned long long)s.timestamp_ms, (unsigned long long)s.frame_id,
        (unsigned long long)s.capture_ms, Parking_StateName(s.state), s.ring_count,s.run_id,s.model_done,
        s.ring_hits, s.zebra_hits, e.ring_row, e.ring_col, e.ring_radius, e.dropped_events,
        s.cross_active,s.cross_candidate,s.cross_repaired_rows);
    return n < 0 || (size_t)n >= size ? -1 : n;
}
ParkingController::ParkingController(const ParkingConfig &config) : config_(config),
    enabled_(PARKING_RUNTIME_DEFAULT != 0) {}
ParkingStatus ParkingController::Status(uint64_t now_ms) const
{
    ParkingStatus s;
    s.compiled = PARKING_ENABLE != 0; s.enabled = enabled_; s.state = state_;
    s.running = state_ != PARKING_IDLE && !Terminal();
    s.timestamp_ms = now_ms; s.frame_id = vision_.frame_id; s.capture_ms = vision_.timestamp_ms;
    s.ring_count = ring_count_; s.ring_hits = ring_hits_; s.zebra_hits = zebra_hits_;
    s.run_id=run_id_;s.model_done=model_done_;
    s.cross_candidate=vision_.cross_candidate;s.cross_active=vision_.cross_active;
    s.cross_repaired_rows=vision_.cross_repaired_rows;
    return s;
}
void ParkingController::Report(uint64_t now_ms, const char *event, const char *reason)
{
#if !PARKING_DIAGNOSTICS_ENABLE
    if(std::strstr(event, "candidate") || std::strstr(event, "visible") ||
       std::strcmp(event, "observed_disabled") == 0) return;
#endif
    if(event_size_ == 64) {
        event_begin_ = (event_begin_ + 1) % 64; --event_size_; ++dropped_events_;
    }
    ParkingEvent &e = events_[(event_begin_ + event_size_) % 64];
    e = ParkingEvent{}; e.status = Status(now_ms); e.event = event; e.reason = reason;
    e.ring_row = vision_.ring_row; e.ring_col = vision_.ring_col; e.ring_radius = vision_.ring_radius;
    e.dropped_events = dropped_events_; ++event_size_;
}
bool ParkingController::PopEvent(ParkingEvent *out)
{
    if(!out || event_size_ == 0) return false;
    *out = events_[event_begin_]; event_begin_ = (event_begin_ + 1) % 64; --event_size_;
    return true;
}
void ParkingController::Transition(ParkingState state, uint64_t now_ms, const char *reason)
{
    state_ = state; state_since_ms_ = now_ms; Report(now_ms, "state", reason);
}
void ParkingController::Reset()
{
    // 保留尚未输出的事件，避免复位命令吞掉此前STOP/完成记录。
    state_ = PARKING_IDLE;
    ring_armed_ = zebra_armed_ = true; start_seen_ = false;
    last_update_ms_ = state_since_ms_ = start_ms_ = last_ring_ms_ = 0;
    ring_sample_ms_ = zebra_sample_ms_ = 0; vision_ = ParkingVision{};
    ring_hits_ = zebra_hits_ = ring_clear_ = zebra_clear_ = 0; ring_count_ = 0;
    ++run_id_;model_done_=false;stationary_since_ms_=0;
}

void ParkingController::CompleteModelTask(unsigned run, unsigned ring, bool success, uint64_t now_ms)
{
    if(!config_.model_tasks || run!=run_id_ || ring!=ring_count_ ||
       state_!=PARKING_RING_HOLD || model_done_) return;
    if(!success) {Transition(PARKING_FAULT,now_ms,"model_inference_failed");return;}
    model_done_=true;Report(now_ms,"model_completed","local_inference_ready");
}
void ParkingController::Cancel(uint64_t now_ms)
{
    if(!Terminal()) {
        const ParkingVision last = vision_; Reset(); vision_ = last;
        Report(now_ms, "stop", "manual_stop");
    }
    else Report(now_ms, "stop", "terminal_latched");
}
bool ParkingController::Start(uint64_t now_ms)
{
    if(state_ != PARKING_IDLE) return false;
    if(config_.resume_ms == 0 || config_.min_lap_ms == 0) {
        Transition(PARKING_FAULT, now_ms, "invalid_timer_config"); return false;
    }
    last_update_ms_ = now_ms; Transition(PARKING_DRIVING, now_ms, "launch");
    return true;
}
void ParkingController::SetEnabled(bool enabled, uint64_t now_ms)
{
    if(enabled_ != enabled) {
        enabled_ = enabled;
        ring_hits_ = zebra_hits_ = ring_clear_ = zebra_clear_ = 0;
        // 开关切换后先等标志离开，避免对同一标志重复临停。
        ring_armed_ = zebra_armed_ = false;
        if(!enabled && state_ != PARKING_IDLE && state_ != PARKING_DRIVING && !Terminal())
            Transition(PARKING_RING_RESUME, now_ms, "runtime_disabled_resume");
    }
    Report(now_ms, "switch", enabled ? "enabled" : "disabled");
}
void ParkingController::ProcessVision(uint64_t now_ms, const ParkingVision &v)
{
    if(v.frame_id == vision_.frame_id) return;
    if(v.frame_id < vision_.frame_id || (vision_.frame_id && v.timestamp_ms <= vision_.timestamp_ms)) {
        Transition(PARKING_FAULT, now_ms, "out_of_order_frame"); return;
    }
    const bool gap = vision_.frame_id && (v.frame_id != vision_.frame_id + 1 ||
        v.timestamp_ms - vision_.timestamp_ms > PARKING_MAX_FRAME_GAP_MS);
    if(gap) ring_hits_ = zebra_hits_ = ring_clear_ = zebra_clear_ = 0;
    const bool same_ring = ring_hits_ > 0 &&
        std::abs(v.ring_row - vision_.ring_row) <= PARKING_RING_MAX_ROW_STEP &&
        std::abs(v.ring_col - vision_.ring_col) <= PARKING_RING_MAX_COL_STEP &&
        std::abs(v.ring_radius - vision_.ring_radius) <= PARKING_RING_MAX_RADIUS_STEP;
    const bool cross_enter=v.cross_candidate && !vision_.cross_candidate;
    const bool cross_confirm=v.cross_active && !vision_.cross_active;
    const bool cross_exit=!v.cross_active && vision_.cross_active;
    vision_ = v;
    if(cross_enter) Report(now_ms,"cross_candidate");
    if(cross_confirm) Report(now_ms,"cross_confirmed");
    if(cross_exit) Report(now_ms,"cross_exit");
    ring_clear_ = v.ring_found ? 0 : std::min(ring_clear_ + 1, PARKING_CLEAR_FRAMES);
    zebra_clear_ = v.zebra ? 0 : std::min(zebra_clear_ + 1, PARKING_CLEAR_FRAMES);
    if(!ring_armed_ && state_ == PARKING_DRIVING && ring_clear_ >= PARKING_CLEAR_FRAMES &&
       now_ms - last_ring_ms_ >= config_.ring_rearm_ms) ring_armed_ = true;
    if(!zebra_armed_ && zebra_clear_ >= PARKING_CLEAR_FRAMES) zebra_armed_ = true;
    if(!enabled_) {
        ring_hits_ = zebra_hits_ = 0;
        if((v.ring_found || v.zebra) && now_ms - ring_sample_ms_ >= PARKING_DIAGNOSTIC_SAMPLE_MS) {
            ring_sample_ms_ = now_ms; Report(now_ms, "observed_disabled", v.ring_found ? "ring" : "zebra");
        }
        return;
    }
    if(config_.finish_enabled && state_ == PARKING_DRIVING) {
        zebra_hits_ = v.zebra && v.zebra_at_reference && zebra_armed_ ?
            std::min(zebra_hits_ + 1, PARKING_CONFIRM_FRAMES) : 0;
        if(zebra_hits_ > 0) Report(now_ms, "zebra_candidate");
        if(zebra_hits_ >= PARKING_CONFIRM_FRAMES) {
            zebra_armed_ = false; zebra_hits_ = 0;
            if(!start_seen_) {
                start_seen_ = true; start_ms_ = now_ms; Report(now_ms, "start_zebra");
            } else if(now_ms - start_ms_ >= config_.min_lap_ms) {
                Report(now_ms, "finish_zebra");
                Transition(PARKING_FINISH_APPROACH, now_ms, "finish_timer_started");
            } else Report(now_ms, "zebra_ignored", "minimum_lap_time");
        }
    } else zebra_hits_ = 0;
    if(config_.ring_enabled && state_ == PARKING_DRIVING && ring_armed_ &&
       (!config_.model_tasks || ring_count_<ROUND2_MODEL_TASK_COUNT)) {
        ring_hits_ = v.ring_found ? (same_ring ? ring_hits_ + 1 : 1) : 0;
        if(ring_hits_ > 0) Report(now_ms, "ring_candidate");
        if(ring_hits_ >= PARKING_CONFIRM_FRAMES) {
            ring_armed_ = false; last_ring_ms_ = now_ms; ++ring_count_;
            model_done_=false;stationary_since_ms_=0;
            Report(now_ms, "ring_confirmed"); ring_hits_ = 0;
            Transition(PARKING_RING_STOPPING, now_ms, "zero_pwm_coast_wait");
        }
    } else ring_hits_ = 0;
    if(v.ring_found && now_ms - ring_sample_ms_ >= PARKING_DIAGNOSTIC_SAMPLE_MS) {
        ring_sample_ms_ = now_ms; Report(now_ms, "ring_visible");
    }
    if(v.zebra && now_ms - zebra_sample_ms_ >= PARKING_DIAGNOSTIC_SAMPLE_MS) {
        zebra_sample_ms_ = now_ms; Report(now_ms, "zebra_visible");
    }
}
void ParkingController::Update(uint64_t now_ms, const ParkingVision &vision)
{
    if(state_ == PARKING_IDLE || Terminal()) return;
    if(now_ms < last_update_ms_ || now_ms - last_update_ms_ > PARKING_MAX_CONTROL_GAP_MS) {
        Transition(PARKING_FAULT, now_ms, "control_deadline_missed"); return;
    }
    last_update_ms_ = now_ms;
    if(!vision.frame_id || vision.timestamp_ms > now_ms ||
       now_ms - vision.timestamp_ms > PARKING_FRAME_TIMEOUT_MS) {
        Transition(PARKING_FAULT, now_ms, "vision_timeout"); return;
    }
    ProcessVision(now_ms, vision);
    const bool stopped=wheel_feedback_valid_ && std::abs(left_speed_)<=ROUND2_STOP_SPEED_MAX &&
        std::abs(right_speed_)<=ROUND2_STOP_SPEED_MAX;
    if(stopped) {if(!stationary_since_ms_) stationary_since_ms_=now_ms;}
    else stationary_since_ms_=0;
    const bool stop_ready=!config_.stop_feedback ||
        (stationary_since_ms_ && now_ms-stationary_since_ms_>=ROUND2_STOP_CONFIRM_MS);
    if(state_==PARKING_RING_HOLD && config_.stop_feedback && !stopped) {
        Transition(PARKING_FAULT,now_ms,wheel_feedback_valid_ ?
            "wheel_moved_during_model" : "wheel_feedback_invalid");return;
    }
    if((state_==PARKING_RING_STOPPING || state_==PARKING_FINISH_STOPPING) &&
       now_ms-state_since_ms_>ROUND2_STOP_TIMEOUT_MS && !stop_ready) {
        Transition(PARKING_FAULT,now_ms,"wheel_stop_timeout");return;
    }
    if(state_ == PARKING_RING_STOPPING && now_ms - state_since_ms_ >= config_.coast_wait_ms && stop_ready)
        Transition(PARKING_RING_HOLD, now_ms, "coast_wait_elapsed");
    else if(state_==PARKING_RING_HOLD && config_.model_tasks && !model_done_ &&
            now_ms-state_since_ms_>=ROUND2_MODEL_TASK_TIMEOUT_MS)
        Transition(PARKING_FAULT,now_ms,"model_task_timeout");
    else if(state_ == PARKING_RING_HOLD && (!config_.model_tasks || model_done_) &&
            now_ms - state_since_ms_ >= config_.hold_ms)
        Transition(PARKING_RING_RESUME, now_ms, "hold_elapsed");
    else if(state_ == PARKING_RING_RESUME && now_ms - state_since_ms_ >= config_.resume_ms)
        Transition(PARKING_DRIVING, now_ms, "resume_complete");
    else if(state_ == PARKING_FINISH_APPROACH && now_ms - state_since_ms_ >= config_.finish_drive_ms)
        Transition(PARKING_FINISH_STOPPING, now_ms, "finish_zero_pwm");
    else if(state_ == PARKING_FINISH_STOPPING && now_ms - state_since_ms_ >= config_.coast_wait_ms && stop_ready)
        Transition(PARKING_FINISHED, now_ms, "finish_wait_elapsed");
}
double ParkingController::MotorScale(uint64_t now_ms) const
{
    if(state_ == PARKING_DRIVING || state_ == PARKING_FINISH_APPROACH) return 1.0;
    if(state_ == PARKING_RING_RESUME && now_ms >= state_since_ms_)
        return std::min(1.0, double(now_ms - state_since_ms_) / config_.resume_ms);
    return 0.0;
}
