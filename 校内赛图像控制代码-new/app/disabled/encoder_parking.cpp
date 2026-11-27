// 原编码器停车实现，按要求整段注释保留，不参与当前构建。
#if 0
#include "parking.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include "board_config.h"

static_assert(PARKING_CONFIRM_FRAMES > 0 && PARKING_CLEAR_FRAMES > 0, "invalid frame counts");
static_assert(PARKING_RESUME_MS > 0, "invalid resume duration");
static_assert(PARKING_ZEBRA_REFERENCE_ROW >= 5 && PARKING_ZEBRA_REFERENCE_ROW <= 20,
              "zebra reference row must be in scan band");

ParkingZebraObservation Parking_ObserveZebra(const uint8_t *image, int rows, int cols,
                                           int stride, uint8_t threshold)
{
    ParkingZebraObservation result;
    if(image == nullptr || rows <= 20 || cols < 2 || stride < cols) return result;
    int run = 0, longest = 0;
    for(int row = 5; row <= 20; ++row) {
        const uint8_t *pixels = image + row * stride;
        int white_runs = 0, black_runs = 0;
        bool previous_white = pixels[0] > threshold;
        int width = 1;
        for(int col = 1; col < cols; ++col) {
            const bool white = pixels[col] > threshold;
            if(white == previous_white) ++width;
            else {
                // 单像素噪声不能充当条纹；黑段必须两侧都有白色。
                if(width >= 2) {
                    if(previous_white) ++white_runs;
                    else if(col - width > 0) ++black_runs;
                }
                previous_white = white;
                width = 1;
            }
        }
        if(previous_white && width >= 2) ++white_runs;
        const bool striped = white_runs >= 5 && black_runs >= 4;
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
            PARKING_CALIBRATED != 0, PARKING_ENCODER_MM_PER_UNIT_SECOND,
            PARKING_ZEBRA_REF_TO_AXLE_MM, PARKING_COAST_MM,
            PARKING_FINISH_OFFSET_MM, PARKING_MIN_LAP_MM, PARKING_MIN_LAP_MS};
}

uint64_t Parking_MonotonicMs()
{
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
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

ParkingController::ParkingController(const ParkingConfig &config) : config_(config) {}

void ParkingController::Reset()
{
    *this = ParkingController(config_);
}

void ParkingController::Cancel()
{
    // 完成/故障必须显式复位，STOP不能意外解除终态锁存。
    if(!Terminal()) Reset();
}

void ParkingController::Fail(const char *reason)
{
    state_ = PARKING_FAULT;
    fault_reason_ = reason;
}

bool ParkingController::Start(uint64_t now_ms, bool encoder_available)
{
    if(state_ != PARKING_IDLE) return false;
    if(!config_.calibrated || !std::isfinite(config_.encoder_mm_per_unit_second) ||
       config_.encoder_mm_per_unit_second <= 0.0 || !encoder_available) {
        Fail("encoder/calibration unavailable");
        return false;
    }
    if(config_.finish_enabled &&
       (!std::isfinite(config_.zebra_ref_to_axle_mm) || config_.zebra_ref_to_axle_mm <= 0.0 ||
        !std::isfinite(config_.coast_mm) || config_.coast_mm <= 0.0 ||
        !std::isfinite(config_.finish_offset_mm) ||
        config_.finish_offset_mm <= config_.coast_mm || config_.finish_offset_mm >= 1500.0 ||
        !std::isfinite(config_.min_lap_mm) || config_.min_lap_mm <= 0.0 || config_.min_lap_ms == 0)) {
        Fail("invalid finish distance calibration");
        return false;
    }
    state_ = PARKING_DRIVING;
    last_update_ms_ = state_since_ms_ = now_ms;
    return true;
}

void ParkingController::BeginStop(ParkingState state, uint64_t now_ms)
{
    state_ = state;
    state_since_ms_ = now_ms;
    still_tracking_ = false;
}

bool ParkingController::CheckStill(uint64_t now_ms, double left_mm_s, double right_mm_s)
{
    if(std::fabs(left_mm_s) > PARKING_STILL_SPEED_MM_S ||
       std::fabs(right_mm_s) > PARKING_STILL_SPEED_MM_S) {
        still_tracking_ = false;
        return false;
    }
    if(!still_tracking_) {
        still_tracking_ = true;
        still_since_ms_ = now_ms;
    }
    return now_ms - still_since_ms_ >= PARKING_STILL_CONFIRM_MS;
}

void ParkingController::ProcessVision(uint64_t now_ms, const ParkingVision &vision, double observed_mm)
{
    // 一张相机图像只能计一次，不能按5ms控制回调次数累计确认帧。
    if(vision.frame_id == last_frame_id_) return;
    if(vision.frame_id < last_frame_id_ ||
       (last_frame_ms_ != 0 && vision.timestamp_ms <= last_frame_ms_)) {
        Fail("out-of-order vision frame");
        return;
    }
    const bool gap = last_frame_id_ != 0 &&
        (vision.frame_id != last_frame_id_ + 1 ||
         vision.timestamp_ms - last_frame_ms_ > PARKING_MAX_FRAME_GAP_MS);
    if(gap) ring_hits_ = ring_clear_ = zebra_hits_ = zebra_clear_ = 0;
    last_frame_id_ = vision.frame_id;
    last_frame_ms_ = vision.timestamp_ms;

    ring_clear_ = vision.ring_found ? 0 : std::min(ring_clear_ + 1, PARKING_CLEAR_FRAMES);
    zebra_clear_ = vision.zebra ? 0 : std::min(zebra_clear_ + 1, PARKING_CLEAR_FRAMES);
    if(!ring_armed_ && state_ == PARKING_DRIVING && ring_clear_ >= PARKING_CLEAR_FRAMES &&
       distance_mm_ - last_ring_mm_ >= PARKING_RING_REARM_MM &&
       now_ms - last_ring_ms_ >= PARKING_RING_REARM_MS) ring_armed_ = true;
    if(!zebra_armed_ && !start_pending_ && zebra_clear_ >= PARKING_CLEAR_FRAMES)
        zebra_armed_ = true;

    if(config_.finish_enabled && state_ == PARKING_DRIVING) {
        // 参考行位置固定，距离标定与检测位置一致；不是任意一帧“看到斑马线”就计圈。
        zebra_hits_ = vision.zebra && vision.zebra_at_reference && zebra_armed_
                      ? std::min(zebra_hits_ + 1, PARKING_CONFIRM_FRAMES) : 0;
        if(zebra_hits_ >= PARKING_CONFIRM_FRAMES) {
            zebra_armed_ = false;
            zebra_hits_ = 0;
            if(!start_passed_ && !start_pending_) {
                start_line_mm_ = observed_mm + config_.zebra_ref_to_axle_mm;
                start_pending_ = true;
            }
            else if(start_passed_ && distance_mm_ - start_line_mm_ >= config_.min_lap_mm &&
                    now_ms - start_passed_ms_ >= config_.min_lap_ms) {
                finish_line_mm_ = observed_mm + config_.zebra_ref_to_axle_mm;
                state_ = PARKING_FINISH_APPROACH;
            }
        }
    }
    else zebra_hits_ = 0;

    if(config_.ring_enabled && state_ == PARKING_DRIVING && ring_armed_) {
        const bool same = ring_hits_ > 0 &&
            std::abs(vision.ring_row - ring_row_) <= PARKING_RING_MAX_ROW_STEP &&
            std::abs(vision.ring_col - ring_col_) <= PARKING_RING_MAX_COL_STEP &&
            std::abs(vision.ring_radius - ring_radius_) <= PARKING_RING_MAX_RADIUS_STEP;
        ring_hits_ = vision.ring_found ? (same ? ring_hits_ + 1 : 1) : 0;
        ring_row_ = vision.ring_row;
        ring_col_ = vision.ring_col;
        ring_radius_ = vision.ring_radius;
        if(ring_hits_ >= PARKING_CONFIRM_FRAMES) {
            ring_hits_ = 0;
            ring_armed_ = false;
            last_ring_mm_ = distance_mm_;
            last_ring_ms_ = now_ms;
            ++ring_count_;
            BeginStop(PARKING_RING_STOPPING, now_ms);
        }
    }
    else ring_hits_ = 0;
}

void ParkingController::Update(uint64_t now_ms, double left_speed, double right_speed,
                               bool encoder_available, const ParkingVision &vision)
{
    if(state_ == PARKING_IDLE || Terminal()) return;
    if(now_ms < last_update_ms_ || now_ms - last_update_ms_ > PARKING_MAX_CONTROL_GAP_MS) {
        Fail("control deadline missed");
        return;
    }
    if(!encoder_available || !std::isfinite(left_speed) || !std::isfinite(right_speed)) {
        Fail("encoder unavailable");
        return;
    }
    if(vision.frame_id == 0 || vision.timestamp_ms > now_ms ||
       now_ms - vision.timestamp_ms > PARKING_FRAME_TIMEOUT_MS) {
        Fail("vision timeout");
        return;
    }
    const double left = left_speed * config_.encoder_mm_per_unit_second;
    const double right = right_speed * config_.encoder_mm_per_unit_second;
    if(left < -PARKING_STILL_SPEED_MM_S || right < -PARKING_STILL_SPEED_MM_S) {
        Fail("encoder direction must be forward-positive");
        return;
    }
    distance_mm_ += std::max(0.0, (left + right) * 0.5) *
                    static_cast<double>(now_ms - last_update_ms_) / 1000.0;
    last_update_ms_ = now_ms;
    if(start_pending_ && distance_mm_ >= start_line_mm_) {
        start_pending_ = false;
        start_passed_ = true;
        start_passed_ms_ = now_ms;
    }
    // 用当前轮速补偿拍摄到控制执行的时间差；仍需以本车完整图像链路标定距离。
    const double observed_mm = std::max(0.0, distance_mm_ -
        std::max(0.0, (left + right) * 0.5) * (now_ms - vision.timestamp_ms) / 1000.0);
    ProcessVision(now_ms, vision, observed_mm);
    if(state_ == PARKING_FINISH_APPROACH &&
       distance_mm_ >= finish_line_mm_ + config_.finish_offset_mm - config_.coast_mm)
        BeginStop(PARKING_FINISH_STOPPING, now_ms);

    if(state_ == PARKING_RING_STOPPING || state_ == PARKING_FINISH_STOPPING) {
        if(CheckStill(now_ms, left, right)) {
            if(state_ == PARKING_RING_STOPPING) {
                state_ = PARKING_RING_HOLD;
                state_since_ms_ = now_ms;
            }
            else if(distance_mm_ < finish_line_mm_ || distance_mm_ > finish_line_mm_ + 1500.0)
                Fail("finish rear axle outside allowed area");
            else state_ = PARKING_FINISHED;
        }
        else if(now_ms - state_since_ms_ >= PARKING_STOP_TIMEOUT_MS)
            Fail("wheels did not stop; check encoder zero/coasting");
    }
    else if(state_ == PARKING_RING_HOLD) {
        // 停留期间发生滑动，重新确认静止和完整停留时长。
        if(std::fabs(left) > PARKING_STILL_SPEED_MM_S || std::fabs(right) > PARKING_STILL_SPEED_MM_S)
            BeginStop(PARKING_RING_STOPPING, now_ms);
        else if(now_ms - state_since_ms_ >= PARKING_HOLD_MS) {
            state_ = PARKING_RING_RESUME;
            state_since_ms_ = now_ms;
        }
    }
    else if(state_ == PARKING_RING_RESUME && now_ms - state_since_ms_ >= PARKING_RESUME_MS)
        state_ = PARKING_DRIVING;
}

double ParkingController::MotorScale(uint64_t now_ms) const
{
    if(state_ == PARKING_DRIVING || state_ == PARKING_FINISH_APPROACH) return 1.0;
    if(state_ == PARKING_RING_RESUME && now_ms >= state_since_ms_)
        return std::min(1.0, static_cast<double>(now_ms - state_since_ms_) / PARKING_RESUME_MS);
    return 0.0;
}

#endif
