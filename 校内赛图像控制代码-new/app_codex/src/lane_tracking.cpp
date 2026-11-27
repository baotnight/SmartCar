#include "lane_tracking.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {
const int kMaxRuns = (LANE_IMAGE_WIDTH + 1) / 2;
const int kMergeGap = 3;
const int kMaxPredictedRows = 3;
const int kZebraConfirmFrames = 3;
const int kCrossConfirmFrames = 2;
const int kElementExitFrames = 3;

struct WhiteRun { int left, right; };
struct Candidate {
    float left, right, score;
    int confidence, source;
    bool found;
};

// 静态存储，避免在 5ms/图像线程栈上反复分配整帧候选。
WhiteRun g_runs[LANE_IMAGE_HEIGHT][kMaxRuns];
int g_run_count[LANE_IMAGE_HEIGHT];
LaneTrackingResult g_previous;
float g_width[LANE_IMAGE_HEIGHT];
bool g_initialized = false;
int g_lost_frames = 0;
int g_zebra_hits = 0, g_zebra_clear = 0;
int g_cross_hits = 0, g_cross_clear = 0, g_cross_age = 0;
bool g_zebra_active = false, g_cross_active = false;
bool g_cross_inhibited = false;

float Clamp(float v, float lo, float hi)
{
    return std::max(lo, std::min(v, hi));
}

float DefaultWidth(int row)
{
    // 当前 160×97 相机视角的初值，只在双边可靠时缓慢学习。
    return std::max(12.0f, 110.0f - 1.15f * row);
}

float RowCenter(const LaneRowResult &row)
{
    return 0.5f * (row.left + row.right);
}

void PredictedBounds(int row, float *left, float *right)
{
    float center = 80.0f;
    if(g_previous.valid && g_previous.rows[row].confidence >= 65)
        center = RowCenter(g_previous.rows[row]);
    *left = center - 0.5f * (g_width[row] - 1.0f);
    *right = center + 0.5f * (g_width[row] - 1.0f);
}

void CollectRuns(const uint8_t image[][LANE_IMAGE_WIDTH], uint8_t threshold)
{
    for(int row = LANE_SEARCH_START_ROW; row < LANE_IMAGE_HEIGHT; ++row) {
        int count = 0;
        for(int col = 0; col < LANE_IMAGE_WIDTH;) {
            if(image[row][col] <= threshold) { ++col; continue; }
            const int left = col;
            while(col < LANE_IMAGE_WIDTH && image[row][col] > threshold) ++col;
            if(count < kMaxRuns) g_runs[row][count++] = {left, col - 1};
        }
        g_run_count[row] = count;
    }
}

bool ZebraRow(const uint8_t image[][LANE_IMAGE_WIDTH], uint8_t threshold,
              int row, float left, float right)
{
    // 只检查走廊内部完整的黑条；挡板文字和截断的赛道外黑区不参与计数。
    const int lo = std::max(1, (int)std::ceil(left + 5.0f));
    const int hi = std::min(LANE_IMAGE_WIDTH - 2, (int)std::floor(right - 5.0f));
    int widths[LANE_IMAGE_WIDTH / 2], positions[LANE_IMAGE_WIDTH / 2], count = 0;
    for(int col = lo; col <= hi;) {
        if(image[row][col] > threshold) { ++col; continue; }
        const int start = col;
        while(col <= hi && image[row][col] <= threshold) ++col;
        const int width = col - start;
        if(start > lo && col <= hi && width >= 2 && width <= 12) {
            widths[count] = width;
            positions[count++] = (start + col - 1) / 2;
        }
    }
    if(count < 3) return false;
    int min_width = widths[0], max_width = widths[0];
    int min_gap = LANE_IMAGE_WIDTH, max_gap = 0;
    for(int i = 0; i < count; ++i) {
        min_width = std::min(min_width, widths[i]);
        max_width = std::max(max_width, widths[i]);
        if(i) {
            const int gap = positions[i] - positions[i - 1];
            min_gap = std::min(min_gap, gap);
            max_gap = std::max(max_gap, gap);
        }
    }
    return max_width <= 2.5f * min_width && min_gap >= 3 &&
           max_gap <= 2.5f * min_gap &&
           positions[count - 1] - positions[0] >= 0.35f * (hi - lo + 1);
}

bool BilateralOpening(int row, float left, float right)
{
    // 必须是同一段白块向两侧同时外扩，不能用两个不相关的跳点拼十字。
    if(left < 10.0f || right > LANE_IMAGE_WIDTH - 11.0f) return false;
    for(int i = 0; i < g_run_count[row]; ++i)
        if(g_runs[row][i].left <= left - 9.0f &&
           g_runs[row][i].right >= right + 9.0f) return true;
    return false;
}

void UpdateElementState(bool zebra, bool cross)
{
    g_zebra_hits = zebra ? std::min(g_zebra_hits + 1, 10) : 0;
    if(g_zebra_hits >= kZebraConfirmFrames) g_zebra_active = true;
    g_zebra_clear = zebra ? 0 : g_zebra_clear + 1;
    if(g_zebra_clear >= kElementExitFrames) g_zebra_active = false;

    g_cross_hits = cross && !g_zebra_active && !g_cross_inhibited ? std::min(g_cross_hits + 1, 10) : 0;
    if(g_cross_hits >= kCrossConfirmFrames) g_cross_active = true;
    g_cross_clear = cross ? 0 : g_cross_clear + 1;
    if(g_cross_active) ++g_cross_age;
    if(g_cross_age > 45) g_cross_inhibited = true;
    if(g_cross_clear >= kElementExitFrames) g_cross_inhibited = false;
    if(g_cross_clear >= kElementExitFrames || g_cross_inhibited || g_zebra_active) {
        g_cross_active = false;
        g_cross_age = 0;
        g_cross_hits = 0;
    }
}

void ConsiderCandidate(int row, int left, int right, bool merged,
                       float predicted_left, float predicted_right, Candidate *best)
{
    const float expected = g_width[row];
    const float predicted_center = 0.5f * (predicted_left + predicted_right);
    const float visible_width = std::max(8.0f,
        std::min(159.0f, predicted_right) - std::max(0.0f, predicted_left) + 1.0f);
    float l = (float)left, r = (float)right;
    float width = r - l + 1.0f;
    int source = merged ? LANE_POINT_MERGED : LANE_POINT_OBSERVED;
    int confidence = merged ? 82 : 95;
    const float edge_tolerance = std::max(4.0f, expected * 0.09f);
    const bool left_close = std::fabs(l - predicted_left) <= edge_tolerance;
    const bool right_close = std::fabs(r - predicted_right) <= edge_tolerance;

    // 一端贴画面或突然外扩时，只信另一条连续边，不把挡板当第二条边。
    if(width > visible_width * 1.22f || left <= 0 || right >= 159) {
        if(left_close && (!right_close || right >= 159)) {
            r = l + expected - 1.0f;
            source = LANE_POINT_SINGLE_EDGE; confidence = 62;
        } else if(right_close && (!left_close || left <= 0)) {
            l = r - expected + 1.0f;
            source = LANE_POINT_SINGLE_EDGE; confidence = 62;
        } else if(width > visible_width * 1.4f) return;
        width = r - l + 1.0f;
    }
    if(width < expected * 0.55f || width > expected * 1.45f) return;
    const float center = 0.5f * (l + r);
    const float center_error = std::fabs(center - predicted_center) / expected;
    if(center_error > 0.48f) return;
    const float width_error = std::fabs(width - expected) / expected;
    const float overlap = std::max(0.0f, std::min(r, predicted_right) -
                                  std::max(l, predicted_left) + 1.0f);
    const float score = 2.5f * center_error + 1.8f * width_error +
                        0.5f * (1.0f - std::min(1.0f, overlap / expected)) +
                        (source == LANE_POINT_SINGLE_EDGE ? 0.20f : 0.0f);
    confidence -= (int)(40.0f * std::min(1.0f, center_error + width_error));
    if(confidence < 45 || score >= 1.15f) return;
    if(!best->found || score < best->score) {
        *best = {Clamp(l, 0.0f, 159.0f), Clamp(r, 0.0f, 159.0f),
                 score, confidence, source, true};
    }
}

Candidate SelectCandidate(int row, float predicted_left, float predicted_right)
{
    Candidate best = {};
    for(int i = 0; i < g_run_count[row]; ++i) {
        const int left = g_runs[row][i].left;
        int right = g_runs[row][i].right;
        ConsiderCandidate(row, left, right, false, predicted_left, predicted_right, &best);
        // 一个圆环最多切出三段路面；禁止把整行文字/碎噪点连锁合并成赛道。
        for(int j = i + 1; j < g_run_count[row] && j <= i + 2; ++j) {
            const int next_left = g_runs[row][j].left;
            if(next_left - right - 1 > kMergeGap) break;
            // 黑缝必须位于预测路面内部，不能跨过预测外边界接到挡板。
            const float margin = std::max(3.0f, g_width[row] * 0.06f);
            if(right < predicted_left + margin ||
               next_left > predicted_right - margin) break;
            right = g_runs[row][j].right;
            if(right - left + 1 > 1.3f * g_width[row]) break;
            ConsiderCandidate(row, left, right, true, predicted_left, predicted_right, &best);
        }
    }
    return best;
}
} // namespace

void LaneTracking_Reset(void)
{
    std::memset(&g_previous, 0, sizeof(g_previous));
    g_previous.turning_center = 80;
    for(int row = 0; row < LANE_IMAGE_HEIGHT; ++row) g_width[row] = DefaultWidth(row);
    g_lost_frames = 0;
    g_zebra_hits = g_zebra_clear = g_cross_hits = g_cross_clear = g_cross_age = 0;
    g_zebra_active = g_cross_active = false;
    g_cross_inhibited = false;
    g_initialized = true;
}

void LaneTracking_Process(const uint8_t image[][LANE_IMAGE_WIDTH], uint8_t threshold,
                          LaneTrackingResult *result)
{
    if(!result || !image) return;
    if(!g_initialized) LaneTracking_Reset();
    std::memset(result, 0, sizeof(*result));
    result->turning_center = g_previous.turning_center;
    CollectRuns(image, threshold);

    bool zebra_rows[LANE_IMAGE_HEIGHT] = {};
    int zebra_run = 0, max_zebra_run = 0, opening_run = 0, max_opening_run = 0;
    bool bilateral_corner = false;
    for(int row = LANE_SEARCH_START_ROW; row <= LANE_CONTROL_END_ROW; ++row) {
        float left, right; PredictedBounds(row, &left, &right);
        zebra_rows[row] = row <= 35 && ZebraRow(image, threshold, row, left, right);
        zebra_run = zebra_rows[row] ? zebra_run + 1 : 0;
        max_zebra_run = std::max(max_zebra_run, zebra_run);
        opening_run = row >= 14 && BilateralOpening(row, left, right) ? opening_run + 1 : 0;
        max_opening_run = std::max(max_opening_run, opening_run);
        if(row >= 14 && BilateralOpening(row, left, right)) {
            // 正常弯道会逐渐变宽；十字还须有同一位置的双侧突然外扩。
            for(int i = 0; i < g_run_count[row]; ++i) {
                const WhiteRun &wide = g_runs[row][i];
                if(wide.left > left - 9 || wide.right < right + 9) continue;
                for(int j = 0; j < g_run_count[row - 2]; ++j) {
                    const WhiteRun &near = g_runs[row - 2][j];
                    const float width = (float)(near.right - near.left + 1);
                    if(near.left <= (left + right) * 0.5f && near.right >= (left + right) * 0.5f &&
                       width >= 0.6f * g_width[row - 2] && width <= 1.3f * g_width[row - 2] &&
                       near.left - wide.left >= 8 && wide.right - near.right >= 8)
                        bilateral_corner = true;
                }
            }
        }
    }
    const bool has_entrance = g_previous.valid &&
        (g_previous.rows[LANE_SEARCH_START_ROW + 4].confidence >= 65 || g_cross_active);
    UpdateElementState(max_zebra_run >= 3,
        max_opening_run >= 4 && has_entrance && (bilateral_corner || g_cross_active));
    result->zebra = g_zebra_active;
    result->cross = g_cross_active;

    float last_center = 80.0f, slope = 0.0f;
    int missing = 0, last_row = -1;
    for(int row = LANE_SEARCH_START_ROW; row < LANE_IMAGE_HEIGHT; ++row) {
        float predicted_left, predicted_right; PredictedBounds(row, &predicted_left, &predicted_right);
        float center = 0.5f * (predicted_left + predicted_right);
        if(last_row >= 0) {
            center = last_center + slope * (row - last_row);
            if(g_previous.valid && g_previous.rows[row].confidence >= 70 &&
               std::fabs(RowCenter(g_previous.rows[row]) - center) < g_width[row] * 0.25f)
                center = 0.8f * center + 0.2f * RowCenter(g_previous.rows[row]);
        }
        predicted_left = center - 0.5f * (g_width[row] - 1.0f);
        predicted_right = center + 0.5f * (g_width[row] - 1.0f);
        Candidate best = SelectCandidate(row, predicted_left, predicted_right);

        // 元素补线只作用于本行已确认的局部，不覆盖出口与后续真实弯道。
        const bool zebra_bridge = g_zebra_active && row <= 35 && zebra_rows[row];
        const bool cross_bridge = g_cross_active && row <= LANE_CONTROL_END_ROW &&
            BilateralOpening(row, predicted_left, predicted_right);
        if(zebra_bridge || cross_bridge) {
            best = {Clamp(predicted_left, 0.0f, 159.0f), Clamp(predicted_right, 0.0f, 159.0f),
                    0.0f, 60, zebra_bridge ? LANE_POINT_ZEBRA : LANE_POINT_CROSS, true};
        }
        if(!best.found) {
            if(last_row < 0 || ++missing > kMaxPredictedRows) break;
            result->rows[row] = {(int16_t)Clamp(predicted_left, 0.0f, 159.0f),
                                 (int16_t)Clamp(predicted_right, 0.0f, 159.0f),
                                 25, LANE_POINT_PREDICTED};
            continue;
        }
        missing = 0;
        LaneRowResult &output = result->rows[row];
        output = {(int16_t)std::lround(best.left), (int16_t)std::lround(best.right),
                  (uint8_t)best.confidence, (uint8_t)best.source};
        const float new_center = RowCenter(output);
        if(last_row >= 0) {
            const float measured_slope = Clamp((new_center - last_center) / (row - last_row), -2.5f, 2.5f);
            slope = 0.65f * slope + 0.35f * measured_slope;
        }
        last_center = new_center; last_row = row;
    }

    double weighted_center = 0.0, weights = 0.0, confidence_sum = 0.0;
    int usable = 0, observed = 0;
    for(int row = LANE_SEARCH_START_ROW; row <= LANE_CONTROL_END_ROW; ++row) {
        const LaneRowResult &point = result->rows[row];
        if(point.confidence < 45) continue;
        const float spatial = (float)std::min(row - LANE_SEARCH_START_ROW + 1, 20);
        const float confidence = point.confidence / 100.0f;
        const float weight = spatial * confidence * confidence;
        weighted_center += weight * RowCenter(point); weights += weight;
        confidence_sum += point.confidence; ++usable;
        if(point.source == LANE_POINT_OBSERVED || point.source == LANE_POINT_MERGED) ++observed;
    }
    if(usable >= 12 && weights > 0.0) {
        result->confidence = (int)(confidence_sum / usable);
        result->valid = result->confidence >= LANE_MIN_CONFIDENCE &&
            (observed >= 6 || ((result->zebra || result->cross) && has_entrance));
        if(result->valid) {
            const float measured = (float)(weighted_center / weights);
            result->turning_center = (int)std::lround(g_previous.valid ?
                0.65f * measured + 0.35f * g_previous.turning_center : measured);
        }
    }
    if(result->valid) {
        g_lost_frames = 0;
        for(int row = LANE_SEARCH_START_ROW; row < LANE_IMAGE_HEIGHT; ++row) {
            const LaneRowResult &point = result->rows[row];
            if(point.source == LANE_POINT_OBSERVED && point.confidence >= 85 &&
               point.left > 1 && point.right < 158 && !result->zebra && !result->cross) {
                const float width = point.right - point.left + 1.0f;
                if(std::fabs(width - g_width[row]) < g_width[row] * 0.20f)
                    g_width[row] = Clamp(0.98f * g_width[row] + 0.02f * width,
                                        DefaultWidth(row) * 0.75f, DefaultWidth(row) * 1.25f);
            }
        }
        g_previous = *result;
    } else {
        // 不用失效帧污染历史；几帧后允许重新从当前画面获取赛道。
        result->confidence = std::min(result->confidence, LANE_MIN_CONFIDENCE - 1);
        if(++g_lost_frames >= 3) g_previous.valid = 0;
    }
}
