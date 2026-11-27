#include "image.h"
#include <string.h>
#ifndef IMAGE_ALGORITHM_ONLY
#include <opencv2/imgproc.hpp>
#endif
#include "board_config.h"
#ifndef IMAGE_ALGORITHM_ONLY
#include "camera_driver.h"
#endif
#include <math.h>
#include <iostream>

/* ==================== 全局图像与算法状态 ==================== */

uint8_t g_VideoImageData[MAX_VIDEO_LINE][MAX_VIDEO_POINT];
uint8_t binary_threshold = 130;

int edge_num_l = 0;
ImagePoint edge_l[MAX_EDGE_POINT_NUM];
int edge_num_r = 0;
ImagePoint edge_r[MAX_EDGE_POINT_NUM];
int mid_point_num = 0;
ImagePoint mid_points[MAX_MID_POINT_NUM];

int turning_center = IMAGE_CENTER_X;

#ifndef IMAGE_ALGORITHM_ONLY
static cv::Mat g_raw_frame;
static cv::Mat g_gray_frame;
static cv::Mat g_binary_frame;
static cv::Mat g_overlay_frame;
#endif
static CrossingStatus g_crossing_status;
static ObstacleStatus g_obstacle_status;
#if PARKING_ENABLE
static ParkingVision g_parking_vision;
static uint64_t g_parking_frame_id = 0;
#endif

/* ==================== 宏与工具 ==================== */

#define IMG g_VideoImageData
#define IMG_H MAX_VIDEO_LINE
#define IMG_W MAX_VIDEO_POINT
#define MAX_WB_NUM MAX_WHITE_BLOCK_NUM
#define TURN_HEIGHT TURNING_CALC_HEIGHT
#define WB_MERGE_GAP_MAX 3

#define IS_WHITE(x, y) (IMG[(x)][(y)] > binary_threshold)
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

static void variable_init(void)
{
    edge_num_l = 0;
    edge_num_r = 0;
    mid_point_num = 0;
    g_crossing_status = CrossingStatus{};
    g_obstacle_status = ObstacleStatus{};
}

/* ==================== 靶环识别（两版一致，保留） ==================== */

int target_ring_found = 0;
ImagePoint target_ring_center = {0, 0};
int target_ring_radius = 0;
int target_ring_reached = 0;

#define RING_LINE_MAX_W   6
#define RING_INNER_MIN_W  2
#define RING_INNER_MAX_W  40
#define RING_MAX_SECTION  128
#define RING_ROW_GAP      8
#define RING_MIN_ROWS     4
#define RING_MIN_RADIUS   2
#define RING_MAX_RADIUS   35
#define RING_MAX_RES      3.0f
#define RING_MAX_RES2     3.0f
#define RING_OUTER_CHECK  3
#define RING_OUTER_RATIO  7
#define RING_REACHED_RADIUS  20
#define RING_REACHED_COL_TOL 10

typedef struct {
    int16_t row, col_l, col_r;
    float half_w, mid_col;
} RingSection;

typedef struct {
    float center_row, center_col, radius, rms;
    int sec_num;
} RingResult;

static RingSection g_ring_sec[RING_MAX_SECTION];

static int ring_collect_section(void)
{
    int num = 0;
    for(int row = 0; row < IMG_H; row++)
    {
        int prev_start = -1, prev_end = -1, col = 0;
        while(col < IMG_W)
        {
            if(IS_WHITE(row, col)) { col++; continue; }
            int start = col;
            while(col < IMG_W && !IS_WHITE(row, col)) col++;
            int end = col - 1;
            if(end - start + 1 <= RING_LINE_MAX_W)
            {
                if(prev_start >= 0)
                {
                    int inner = start - prev_end - 1;
                    if(inner >= RING_INNER_MIN_W && inner <= RING_INNER_MAX_W && num < RING_MAX_SECTION)
                    {
                        g_ring_sec[num].row     = (int16_t)row;
                        g_ring_sec[num].col_l   = (int16_t)prev_start;
                        g_ring_sec[num].col_r   = (int16_t)end;
                        g_ring_sec[num].half_w  = (float)(end - prev_start + 1) * 0.5f;
                        g_ring_sec[num].mid_col = (float)(prev_start + end) * 0.5f;
                        num++;
                    }
                }
                prev_start = start; prev_end = end;
            }
            else { prev_start = -1; prev_end = -1; }
        }
    }
    return num;
}

static int ring_fit(const RingSection *sec, int num, RingResult *out)
{
    if(num < RING_MIN_ROWS) return -1;
    double sum_y = 0, sum_u = 0, sum_yy = 0, sum_yu = 0;
    for(int i = 0; i < num; i++)
    {
        double y = (double)sec[i].row;
        double w = (double)sec[i].half_w;
        double u = w * w + y * y;
        sum_y += y; sum_u += u; sum_yy += y * y; sum_yu += y * u;
    }
    double den = (double)num * sum_yy - sum_y * sum_y;
    if(fabs(den) < 1e-6) return -1;
    double k = ((double)num * sum_yu - sum_y * sum_u) / den;
    double b = (sum_u - k * sum_y) / (double)num;
    out->center_row = (float)(k * 0.5);
    double r2 = b + (double)out->center_row * out->center_row;
    if(r2 <= 0.0) return -1;
    out->radius = (float)sqrt(r2);
    double err = 0.0;
    for(int i = 0; i < num; i++)
    {
        double dy = (double)sec[i].row - (double)out->center_row;
        double d = sqrt((double)sec[i].half_w * (double)sec[i].half_w + dy * dy) - (double)out->radius;
        err += d * d;
    }
    out->rms = (float)sqrt(err / (double)num);
    out->sec_num = num;
    return 0;
}

static int ring_fit_points(const float *px, const float *py, int num, float *rms_out)
{
    if(num < 6) return -1;
    double Sx=0,Sy=0,Sxx=0,Syy=0,Sxy=0,Sz=0,Sxz=0,Syz=0;
    for(int i = 0; i < num; i++)
    {
        double x = px[i], y = py[i], z = x * x + y * y;
        Sx += x; Sy += y; Sxx += x*x; Syy += y*y; Sxy += x*y;
        Sz += z; Sxz += x*z; Syz += y*z;
    }
    double M[3][4];
    M[0][0]=Sxx; M[0][1]=Sxy; M[0][2]=Sx;    M[0][3]=-Sxz;
    M[1][0]=Sxy; M[1][1]=Syy; M[1][2]=Sy;    M[1][3]=-Syz;
    M[2][0]=Sx;  M[2][1]=Sy;  M[2][2]=(double)num; M[2][3]=-Sz;
    for(int col = 0; col < 3; col++)
    {
        int piv = col;
        for(int r = col + 1; r < 3; r++) if(fabs(M[r][col]) > fabs(M[piv][col])) piv = r;
        if(fabs(M[piv][col]) < 1e-9) return -1;
        if(piv != col) for(int c = col; c < 4; c++) { double t=M[col][c]; M[col][c]=M[piv][c]; M[piv][c]=t; }
        for(int r = 0; r < 3; r++) {
            if(r == col) continue;
            double f = M[r][col] / M[col][col];
            for(int c = col; c < 4; c++) M[r][c] -= f * M[col][c];
        }
    }
    double D = M[0][3]/M[0][0], E = M[1][3]/M[1][1], F = M[2][3]/M[2][2];
    double cx = -D*0.5, cy = -E*0.5;
    double r2 = cx*cx + cy*cy - F;
    if(r2 <= 0.0) return -1;
    double R = sqrt(r2), err = 0.0;
    for(int i = 0; i < num; i++)
    {
        double dx = px[i] - cx, dy = py[i] - cy;
        double d = sqrt(dx*dx + dy*dy) - R;
        err += d*d;
    }
    *rms_out = (float)sqrt(err / (double)num);
    return 0;
}

static int ring_eval_cluster(const RingSection *sec, int num, RingResult *out)
{
    static RingSection cur[RING_MAX_SECTION];
    int cur_num = (num < RING_MAX_SECTION) ? num : RING_MAX_SECTION;
    for(int i = 0; i < cur_num; i++) cur[i] = sec[i];
    RingResult r;
    for(int iter = 0; iter < 5; iter++)
    {
        if(ring_fit(cur, cur_num, &r) != 0) return -1;
        int keep = 0;
        for(int i = 0; i < cur_num; i++)
        {
            double dy = (double)cur[i].row - (double)r.center_row;
            double d = sqrt((double)cur[i].half_w * (double)cur[i].half_w + dy * dy);
            if(fabs(d - (double)r.radius) <= (double)RING_MAX_RES) { cur[keep] = cur[i]; keep++; }
        }
        if(keep == cur_num) break;
        cur_num = keep;
        if(cur_num < RING_MIN_ROWS) return -1;
    }
    if(ring_fit(cur, cur_num, &r) != 0 || r.rms > RING_MAX_RES) return -1;
    if(r.radius < (float)RING_MIN_RADIUS || r.radius > (float)RING_MAX_RADIUS) return -1;
    float w_min = cur[0].half_w, w_max = cur[0].half_w, col_sum = 0.0f;
    int outer_ok = 0;
    for(int i = 0; i < cur_num; i++)
    {
        if(cur[i].half_w < w_min) w_min = cur[i].half_w;
        if(cur[i].half_w > w_max) w_max = cur[i].half_w;
        col_sum += cur[i].mid_col;
        int row = cur[i].row;
        int lcol = cur[i].col_l - RING_OUTER_CHECK;
        int rcol = cur[i].col_r + RING_OUTER_CHECK;
        if(lcol >= 0 && rcol < IMG_W && IS_WHITE(row, lcol) && IS_WHITE(row, rcol)) outer_ok++;
    }
    if(w_max - w_min < 2.0f) return -1;
    if(outer_ok * 10 < cur_num * RING_OUTER_RATIO) return -1;
    {
        static float px[2*RING_MAX_SECTION], py[2*RING_MAX_SECTION];
        int pnum = 0;
        for(int i = 0; i < cur_num; i++)
        {
            px[pnum] = (float)cur[i].col_l; py[pnum] = (float)cur[i].row; pnum++;
            px[pnum] = (float)cur[i].col_r; py[pnum] = (float)cur[i].row; pnum++;
        }
        float rms2 = 0.0f;
        if(ring_fit_points(px, py, pnum, &rms2) != 0 || rms2 > RING_MAX_RES2) return -1;
    }
    r.center_col = col_sum / (float)cur_num;
    *out = r;
    return 0;
}

static void TargetRing_Detect(void)
{
    target_ring_found = 0;
    target_ring_radius = 0;
    target_ring_reached = 0;
    int num = ring_collect_section();
    if(num < RING_MIN_ROWS) return;
    RingResult best;
    int has_best = 0, i = 0;
    while(i < num)
    {
        int j = i + 1;
        while(j < num && (g_ring_sec[j].row - g_ring_sec[j-1].row) <= RING_ROW_GAP) j++;
        RingResult r;
        if(ring_eval_cluster(&g_ring_sec[i], j - i, &r) == 0)
        {
            if(!has_best || r.sec_num > best.sec_num ||
               (r.sec_num == best.sec_num && r.rms < best.rms))
            {
                best = r; has_best = 1;
            }
        }
        i = j;
    }
    if(!has_best) return;
    target_ring_found = 1;
    target_ring_center.x = (int16_t)(best.center_row + 0.5f);
    target_ring_center.y = (int16_t)(best.center_col + 0.5f);
    target_ring_radius = (int)(best.radius + 0.5f);
    if(target_ring_radius >= RING_REACHED_RADIUS &&
       abs(target_ring_center.y - IMAGE_CENTER_X) <= RING_REACHED_COL_TOL)
        target_ring_reached = 1;
}

#if PARKING_ENABLE
static void Parking_DetectZebra(void)
{
    const ParkingZebraObservation zebra = Parking_ObserveZebra(
        &g_VideoImageData[0][0], IMG_H, IMG_W, IMG_W, binary_threshold);
    g_parking_vision.zebra = zebra.found;
    g_parking_vision.zebra_at_reference = zebra.at_reference;
}
#endif

/* ==================== 搜线 + 斑马线 + 十字 ==================== */

void Search()
{
    variable_init();
    int line = 0;

    uint8_t row_wb_num[MAX_VIDEO_LINE] = {0};

#if !CROSSING_REPAIR_ENABLE
    /* 内联回退专用：黑隙行标记 & 跳过起点（来自 image(3).cpp） */
    uint8_t black_gap_row[MAX_VIDEO_LINE] = {0};
    int black_skip_from = MAX_VIDEO_LINE;
#endif

    for(line = 0; line < IMG_H; line++)
    {
        int white_block_num = 0;
        static uint8_t wb_start[MAX_WB_NUM] = {};
        static uint8_t wb_end[MAX_WB_NUM] = {};

        for(int i = 0; i < IMG_W && white_block_num < MAX_WB_NUM; )
        {
            if(IS_WHITE(line, i))
            {
                wb_start[white_block_num] = i;
                do { i++; } while(i < IMG_W && IS_WHITE(line, i));
                wb_end[white_block_num] = i - 1;
                white_block_num++;
            }
            else i++;
        }

        /* 窄缝合并（靶环细黑线 → 跨过缝隙仍视作一整段） */
        int raw_wb_num = white_block_num;
        if(white_block_num > 1)
        {
            int merged_num = 1;
            for(int i = 1; i < white_block_num; i++)
            {
                if(wb_start[i] - wb_end[merged_num - 1] - 1 <= WB_MERGE_GAP_MAX)
                    wb_end[merged_num - 1] = wb_end[i];
                else
                {
                    wb_start[merged_num] = wb_start[i];
                    wb_end[merged_num] = wb_end[i];
                    merged_num++;
                }
            }
            white_block_num = merged_num;
        }
        row_wb_num[line] = raw_wb_num;

        if(line == 0)
        {
            if(white_block_num == 0) return;
            int base_block = 0;
            if(white_block_num >= 4)
            {
                /* 底线被斑马线切碎 → 直接取最左/最右作为地基 */
                edge_l[0].x = line; edge_l[0].y = wb_start[0]; edge_num_l = 1;
                edge_r[0].x = line; edge_r[0].y = wb_end[white_block_num - 1]; edge_num_r = 1;
            }
            else
            {
                int wb_width = wb_end[0] - wb_start[0];
                for(int i = 1; i < white_block_num; i++)
                {
                    int temp = wb_end[i] - wb_start[i];
                    if(temp > wb_width) { wb_width = temp; base_block = i; }
                }
                edge_l[0].x = line; edge_l[0].y = wb_start[base_block]; edge_num_l = 1;
                edge_r[0].x = line; edge_r[0].y = wb_end[base_block]; edge_num_r = 1;
            }
        }
        else
        {
            if(white_block_num == 0) break;

            int cover_length = 0, cover_num = 0;
            static int cover_wb[MAX_WB_NUM] = {};
            for(int i = 0; i < white_block_num; i++)
            {
                cover_length = MIN(wb_end[i], edge_r[edge_num_r - 1].y)
                             - MAX(wb_start[i], edge_l[edge_num_l - 1].y) + 1;
                if(cover_length > 0) { cover_wb[cover_num] = i; cover_num++; }
            }

            if(cover_num == 1)
            {
                edge_l[edge_num_l].x = line; edge_l[edge_num_l].y = wb_start[cover_wb[0]]; edge_num_l++;
                edge_r[edge_num_r].x = line; edge_r[edge_num_r].y = wb_end[cover_wb[0]];   edge_num_r++;
            }
            else if(cover_num == 0) break;
            else
            {
                /* 【新版核心】轨迹预测打分：左右必须同白块，避免跨黑拼假赛道 */
                const int last_left_y  = edge_l[edge_num_l - 1].y;
                const int last_right_y = edge_r[edge_num_r - 1].y;
                const float previous_center = (last_left_y + last_right_y) * 0.5f;
                float slope = 0.0f;
                if(edge_num_l >= 3)
                    slope = (previous_center -
                             (edge_l[edge_num_l - 3].y + edge_r[edge_num_r - 3].y) * 0.5f) * 0.5f;
                slope = MAX(-2.5f, MIN(2.5f, slope));
                const float predicted_center = previous_center + slope;
                int best_idx = cover_wb[0];
                float best_score = 1e9f;
                for(int i = 0; i < cover_num; i++)
                {
                    int wb_index = cover_wb[i];
                    const float center = (wb_start[wb_index] + wb_end[wb_index]) * 0.5f;
                    const int width = wb_end[wb_index] - wb_start[wb_index] + 1;
                    const int overlap = MIN(wb_end[wb_index], last_right_y)
                                      - MAX(wb_start[wb_index], last_left_y) + 1;
                    const float score = fabs(center - predicted_center)
                                      + 0.15f * fabs(width - (last_right_y - last_left_y + 1))
                                      - 0.10f * overlap;
                    if(score < best_score) { best_score = score; best_idx = wb_index; }
                }
                edge_l[edge_num_l].x = line; edge_l[edge_num_l].y = wb_start[best_idx]; edge_num_l++;
                edge_r[edge_num_r].x = line; edge_r[edge_num_r].y = wb_end[best_idx];   edge_num_r++;

#if !CROSSING_REPAIR_ENABLE
                /* 【旧版特性恢复】同时记录"宽黑隙切成两段"的十字特征，供内联修复用 */
                {
                    int bl = cover_wb[0], br = cover_wb[0];
                    int mdl = 10000, mdr = 10000;
                    for(int i = 0; i < cover_num; i++)
                    {
                        int wi = cover_wb[i];
                        int dl = abs(wb_start[wi] - last_left_y);
                        int dr = abs(wb_end[wi]   - last_right_y);
                        if(dl < mdl) { mdl = dl; bl = wi; }
                        if(dr < mdr) { mdr = dr; br = wi; }
                    }
                    if(bl != br && line <= IMG_H - 20 && row_wb_num[line] <= 3)
                    {
                        int li = bl, ri = br;
                        if(wb_start[li] > wb_start[ri]) { int tt = li; li = ri; ri = tt; }
                        int gap_begin = wb_end[li];
                        int gap_end   = wb_start[ri];
                        int gap_w     = gap_end - gap_begin - 1;
                        int last_mid2 = (last_left_y + last_right_y) / 2;
                        int gap_wl = wb_end[li] - wb_start[li] + 1;
                        int gap_wr = wb_end[ri] - wb_start[ri] + 1;
                        if(gap_w >= 18 && MIN(gap_wl, gap_wr) >= 8
                           && MAX(gap_wl, gap_wr) >= 30
                           && last_mid2 > gap_begin && last_mid2 < gap_end)
                        {
                            black_gap_row[line] = 1;
                            if(line >= 3 && black_gap_row[line-1] && black_gap_row[line-2] && black_gap_row[line-3])
                                black_skip_from = line - 3;
                        }
                    }
                }
#endif
            }
        }
    }

    /* ---------- 斑马线识别与拉线 ---------- */
    {
        int check_start_line = 5, check_end_line = 20, required_zebra_lines = 3;
        int zebra_line_count = 0;
        for(int cl = check_start_line; cl <= check_end_line && cl < IMG_H; cl++)
            if(row_wb_num[cl] >= 5) zebra_line_count++;

        if(zebra_line_count >= required_zebra_lines)
        {
            int start_idx = -1, end_idx = -1;
            for(int i = 0; i < edge_num_l; i++)
                if(row_wb_num[edge_l[i].x] >= 4) { start_idx = i; break; }
            if(start_idx != -1)
            {
                end_idx = start_idx;
                for(int i = start_idx; i < edge_num_l; i++)
                    if(row_wb_num[edge_l[i].x] >= 4) end_idx = i;
                start_idx = MAX(0, start_idx - 2);
                end_idx = MIN(edge_num_l - 1, end_idx + 2);
                if(end_idx > start_idx)
                {
                    ImagePoint ls = edge_l[start_idx], le = edge_l[end_idx];
                    float lk = (le.x != ls.x) ? (float)(le.y - ls.y) / (le.x - ls.x) : 0.0f;
                    for(int i = start_idx + 1; i < end_idx; i++)
                        edge_l[i].y = ls.y + (int)(lk * (edge_l[i].x - ls.x));
                    ImagePoint rs = edge_r[start_idx], re = edge_r[end_idx];
                    float rk = (re.x != rs.x) ? (float)(re.y - rs.y) / (re.x - rs.x) : 0.0f;
                    for(int i = start_idx + 1; i < end_idx; i++)
                        edge_r[i].y = rs.y + (int)(rk * (edge_r[i].x - rs.x));
                }
            }
        }
    }

    /* ---------- 黑色障碍：锁定较宽一侧，不能跨黑块补中线 ---------- */
    {
        const int count=MIN(edge_num_l,edge_num_r);
        int left[MAX_VIDEO_LINE]={},right[MAX_VIDEO_LINE]={};
        for(int i=0;i<count;++i) {left[i]=edge_l[i].y;right[i]=edge_r[i].y;}
        g_obstacle_status=Obstacle_Update(IMG,binary_threshold,left,right,count);
        for(int i=0;i<count;++i) {edge_l[i].y=(int16_t)left[i];edge_r[i].y=(int16_t)right[i];}
    }

    /* ---------- 十字修复 ---------- */
    int jw_keep_mid[MAX_EDGE_POINT_NUM];
    for(int t = 0; t < MAX_EDGE_POINT_NUM; t++) jw_keep_mid[t] = -1;

#if CROSSING_REPAIR_ENABLE
    /* 方案 A：调用外部 Crossing_Repair（新版 image.cpp 主路径） */
    {
        const int count = MIN(edge_num_l, edge_num_r);
        int left[MAX_VIDEO_LINE], right[MAX_VIDEO_LINE];
        for(int i = 0; i < count; ++i) { left[i] = edge_l[i].y; right[i] = edge_r[i].y; }
        if(g_obstacle_status.active) Crossing_Reset();
        else g_crossing_status = Crossing_Repair(IMG, binary_threshold, left, right, count);
        for(int i = 0; i < count; ++i) { edge_l[i].y = (int16_t)left[i]; edge_r[i].y = (int16_t)right[i]; }
    }
#else
    /* 方案 B：内联实现（旧版 image(3).cpp 迁移，含黑隙检测 + 贴边补线 + 中线保持） */
    {
        const int   JW_RUN_MIN = 3;
        const int   JW_FIT_N   = 8;
        const int   JW_FIT_MIN = 3;
        const int   JW_NEAR_MAX= 12;
        const float JW_K_MAX   = 3.0f;

        for(int side = 0; side < 2; side++)
        {
            ImagePoint *e   = (side == 0) ? edge_l : edge_r;
            const int   num = (side == 0) ? edge_num_l : edge_num_r;
            for(int i = 0; i < num; )
            {
                if(!((side == 0) ? (e[i].y <= 1) : (e[i].y >= IMG_W - 2))) { i++; continue; }
                int a = i;
                while(i < num && ((side == 0) ? (e[i].y <= 1) : (e[i].y >= IMG_W - 2))) i++;
                int b = i - 1;
                if(b - a + 1 < JW_RUN_MIN) continue;
                if(b >= MAX_EDGE_POINT_NUM || b >= edge_num_l || b >= edge_num_r) continue;

                int white_cnt = 0;
                for(int t = a; t <= b; t++)
                    if(edge_l[t].y <= 1 && edge_r[t].y >= IMG_W - 2) white_cnt++;
                if(white_cnt < JW_RUN_MIN || white_cnt * 2 < (b - a + 1)) continue;

                /* 中线保持：用段外最近可靠行的中线均值 */
                {
                    int sum = 0, cnt = 0;
                    for(int t = a - 1; t >= 0 && t >= a - JW_NEAR_MAX && cnt < JW_FIT_N; t--)
                        if(edge_l[t].y >= 2 && edge_r[t].y <= IMG_W - 3)
                            { sum += (edge_l[t].y + edge_r[t].y) / 2; cnt++; }
                    if(cnt < JW_FIT_MIN)
                    {
                        sum = 0; cnt = 0;
                        for(int t = b + 1; t < edge_num_l && t < edge_num_r
                            && t <= b + JW_NEAR_MAX && cnt < JW_FIT_N; t++)
                            if(edge_l[t].y >= 2 && edge_r[t].y <= IMG_W - 3)
                                { sum += (edge_l[t].y + edge_r[t].y) / 2; cnt++; }
                    }
                    if(cnt >= JW_FIT_MIN)
                        for(int t = a; t <= b; t++)
                            if(t < black_skip_from) jw_keep_mid[t] = sum / cnt;
                }

                /* 边沿：段外可见点拟合直线 → 延长到段内 */
                for(int s = 0; s < 2; s++)
                {
                    ImagePoint *f  = (s == 0) ? edge_l : edge_r;
                    int         fn = (s == 0) ? edge_num_l : edge_num_r;
                    int lx[JW_FIT_N], ly[JW_FIT_N], ln = 0;
                    int ux[JW_FIT_N], uy[JW_FIT_N], un = 0;
                    for(int t = a - 1; t >= 0 && ln < JW_FIT_N; t--)
                        if((s == 0) ? (f[t].y >= 3) : (f[t].y <= IMG_W - 4))
                            { lx[ln] = f[t].x; ly[ln] = f[t].y; ln++; }
                    for(int t = b + 1; t < fn && un < JW_FIT_N; t++)
                        if((s == 0) ? (f[t].y >= 3) : (f[t].y <= IMG_W - 4))
                            { ux[un] = f[t].x; uy[un] = f[t].y; un++; }

                    float k = 0.0f, y0 = 0.0f;
                    bool  ok = false;
                    if(ln >= JW_FIT_MIN && un >= JW_FIT_MIN)
                    {
                        int m1[JW_FIT_N], m2[JW_FIT_N];
                        int n1 = (ln < 3) ? ln : 3, n2 = (un < 3) ? un : 3;
                        for(int t = 0; t < n1; t++) m1[t] = ly[t];
                        for(int t = 0; t < n2; t++) m2[t] = uy[t];
                        for(int p = 0; p < n1; p++) for(int q = p+1; q < n1; q++)
                            if(m1[p] > m1[q]) { int tm = m1[p]; m1[p] = m1[q]; m1[q] = tm; }
                        for(int p = 0; p < n2; p++) for(int q = p+1; q < n2; q++)
                            if(m2[p] > m2[q]) { int tm = m2[p]; m2[p] = m2[q]; m2[q] = tm; }
                        float y1 = (n1 % 2) ? (float)m1[n1/2] : 0.5f * (float)(m1[n1/2-1] + m1[n1/2]);
                        float y2 = (n2 % 2) ? (float)m2[n2/2] : 0.5f * (float)(m2[n2/2-1] + m2[n2/2]);
                        if(ux[0] != lx[0])
                        {
                            k  = (y2 - y1) / (float)(ux[0] - lx[0]);
                            y0 = y1 - k * (float)lx[0];
                            ok = true;
                        }
                    }
                    else if(ln >= JW_FIT_MIN || un >= JW_FIT_MIN)
                    {
                        int  n  = (ln >= JW_FIT_MIN) ? ln : un;
                        int *px = (ln >= JW_FIT_MIN) ? lx : ux;
                        int *py = (ln >= JW_FIT_MIN) ? ly : uy;
                        int  srt[JW_FIT_N];
                        for(int t = 0; t < n; t++) srt[t] = py[t];
                        for(int p = 0; p < n; p++) for(int q = p+1; q < n; q++)
                            if(srt[p] > srt[q]) { int tm = srt[p]; srt[p] = srt[q]; srt[q] = tm; }
                        float med = (n % 2) ? (float)srt[n/2] : 0.5f * (float)(srt[n/2-1] + srt[n/2]);
                        float sx=0, sy=0, sxx=0, sxy=0; int cnt = 0;
                        for(int t = 0; t < n; t++)
                        {
                            if(py[t] > med + 8 || py[t] < med - 8) continue;
                            float X = (float)px[t], Y = (float)py[t];
                            sx += X; sy += Y; sxx += X*X; sxy += X*Y; cnt++;
                        }
                        if(cnt >= JW_FIT_MIN)
                        {
                            float den = (float)cnt * sxx - sx * sx;
                            if(den != 0.0f) { k = ((float)cnt * sxy - sx * sy) / den; y0 = (sy - k*sx) / (float)cnt; ok = true; }
                        }
                    }
                    if(!ok || k > JW_K_MAX || k < -JW_K_MAX) continue;
                    for(int t = a; t <= b; t++)
                    {
                        int ny = (int)(k * (float)f[t].x + y0 + 0.5f);
                        if(ny < 0) ny = 0;
                        if(ny > IMG_W - 1) ny = IMG_W - 1;
                        f[t].y = (int16_t)ny;
                    }
                }
            }
        }

        /* 拐点二次修正（旧版保留） */
        int left_inflection_row = -1, right_inflection_row = -1;
        const int jump_threshold = 10;
        for(int i = 1; i < edge_num_l - 1; i++)
            if(edge_l[i-1].y - edge_l[i].y > jump_threshold) { left_inflection_row = i - 1; break; }
        for(int i = 1; i < edge_num_r - 1; i++)
            if(edge_r[i].y - edge_r[i-1].y > jump_threshold) { right_inflection_row = i - 1; break; }

        if(left_inflection_row != -1 && right_inflection_row != -1)
        {
            const int JW_SLOPE_N = 6;
            for(int side = 0; side < 2; side++)
            {
                ImagePoint *e  = (side == 0) ? edge_l : edge_r;
                const int   num = (side == 0) ? edge_num_l : edge_num_r;
                const int   i0  = (side == 0) ? left_inflection_row : right_inflection_row;
                if(i0 < 0 || i0 >= num - 1) continue;
                int px[JW_SLOPE_N], py[JW_SLOPE_N], n = 0;
                for(int i = i0; i >= 0 && n < JW_SLOPE_N; i--) { px[n] = e[i].x; py[n] = e[i].y; n++; }
                if(n < 3) continue;
                float sx=0, sy=0, sxx=0, sxy=0;
                for(int t = 0; t < n; t++) { float X=(float)px[t], Y=(float)py[t]; sx+=X; sy+=Y; sxx+=X*X; sxy+=X*Y; }
                float den = (float)n * sxx - sx * sx;
                if(den == 0.0f) continue;
                float k  = ((float)n * sxy - sx * sy) / den;
                float y0 = (sy - k * sx) / (float)n;
                if(k > 3.0f || k < -3.0f) continue;
                for(int i = i0 + 1; i < num; i++)
                {
                    int ny = (int)(k * (float)e[i].x + y0 + 0.5f);
                    if(ny < 0) ny = 0;
                    if(ny > IMG_W - 1) ny = IMG_W - 1;
                    e[i].y = (int16_t)ny;
                }
            }
        }

        /* 给绘制层反馈"哪些行被内联修复"（用于洋红中线的调试色） */
        int rep_start = -1, rep_end = -1;
        for(int t = 0; t < MAX_EDGE_POINT_NUM; t++)
            if(jw_keep_mid[t] >= 0) { if(rep_start < 0) rep_start = t; rep_end = t; }
        if(rep_start >= 0) { g_crossing_status.repaired_rows = rep_end - rep_start + 1;
                             g_crossing_status.start_row = rep_start;
                             g_crossing_status.end_row   = rep_end; }
    }
#endif

    /* ---------- 中线计算 + 平滑 + 钳制 ---------- */
    mid_point_num = edge_num_l;
    for(int i = 0; i < mid_point_num; i++)
    {
        mid_points[i].x = edge_l[i].x;
        mid_points[i].y = (edge_l[i].y + edge_r[i].y) / 2;
        if(jw_keep_mid[i] >= 0) mid_points[i].y = jw_keep_mid[i];
    }

    const int window_size = 5;
    const int half_window = window_size / 2;
    int smoothed_y[MAX_MID_POINT_NUM] = {0};
    for(int i = 0; i < mid_point_num; i++)
    {
        int sum_y = 0, count = 0;
        for(int j = i - half_window; j <= i + half_window; j++)
            if(j >= 0 && j < mid_point_num) { sum_y += mid_points[j].y; count++; }
        if(count > 0) smoothed_y[i] = sum_y / count;
    }
    for(int i = 0; i < mid_point_num; i++)
    {
        /* 平滑后钳制回 [左, 右]，防止补线/平滑把中线推到路外 */
        mid_points[i].y = MAX(edge_l[i].y, MIN(edge_r[i].y, smoothed_y[i]));
    }

#if !PARKING_ENABLE
    TargetRing_Detect();
#endif
}

/* ==================== 转向中心 ==================== */

void calcTurningCenter(void)
{
    if(mid_point_num == 0) return;
    int weight_sum = 0, weighted_sum = 0;
    for(int i = 0; i < mid_point_num; i++)
    {
        if(mid_points[i].x > TURN_HEIGHT) break;
        int weight = mid_points[i].x + 1;
        weight_sum += weight;
        weighted_sum += weight * mid_points[i].y;
    }
    if(weight_sum > 0) turning_center = weighted_sum / weight_sum;
}

/* ==================== 调试绘制 / 生命周期 ==================== */

CrossingStatus Image_GetCrossingStatus(void) { return g_crossing_status; }
ObstacleStatus Image_GetObstacleStatus(void) { return g_obstacle_status; }

#ifndef IMAGE_ALGORITHM_ONLY
void Image_DrawOverlay(void)
{
    cv::Mat display;
    cv::cvtColor(g_gray_frame, display, cv::COLOR_GRAY2BGR);

    const cv::Scalar red(0,0,255), green(0,255,0), blue(255,0,0);

    for(int i = 0; i < edge_num_l; i++)
    {
        int px = edge_l[i].y, py = MAX_VIDEO_LINE - 1 - edge_l[i].x;
        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
            cv::circle(display, cv::Point(px, py), 1, red, -1);
    }
    for(int i = 0; i < edge_num_r; i++)
    {
        int px = edge_r[i].y, py = MAX_VIDEO_LINE - 1 - edge_r[i].x;
        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
            cv::circle(display, cv::Point(px, py), 1, green, -1);
    }
    for(int i = 0; i < mid_point_num; i++)
    {
        int px = mid_points[i].y, py = MAX_VIDEO_LINE - 1 - mid_points[i].x;
        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
            cv::circle(display, cv::Point(px, py), 1, blue, -1);
    }
    if(g_crossing_status.repaired_rows > 0)
    {
        const cv::Scalar magenta(255,0,255);
        for(int i = 0; i < mid_point_num; ++i)
            if(mid_points[i].x >= g_crossing_status.start_row
               && mid_points[i].x <= g_crossing_status.end_row)
                cv::circle(display, cv::Point(mid_points[i].y, MAX_VIDEO_LINE - 1 - mid_points[i].x),
                           1, magenta, -1);
    }
    if(target_ring_found)
    {
        const cv::Scalar yellow(0,255,255);
        int px = target_ring_center.y, py = MAX_VIDEO_LINE - 1 - target_ring_center.x;
        cv::circle(display, cv::Point(px, py), target_ring_radius, yellow, 1);
        cv::circle(display, cv::Point(px, py), 1, yellow, -1);
    }
    g_overlay_frame = display;
}

const cv::Mat *Image_GetOverlayFrame(void) { return &g_overlay_frame; }

int Image_Init(void)
{
    Crossing_Reset();
    Obstacle_Reset();
    if(Camera_Init() != 0) return -1;
    turning_center = IMAGE_CENTER_X;
    return 0;
}

int Image_Update(void)
{
#if PARKING_ENABLE
    g_parking_vision = ParkingVision{};
#endif
    if(Camera_ReadFrame(&g_raw_frame) != 0 || g_raw_frame.empty()) return -1;
#if PARKING_ENABLE
    g_parking_vision.timestamp_ms = Parking_MonotonicMs();
    g_parking_vision.frame_id = ++g_parking_frame_id;
#endif

    cv::Rect roi(CAMERA_ROI_X, CAMERA_ROI_Y, CAMERA_ROI_WIDTH, CAMERA_ROI_HEIGHT);
    if(roi.x < 0 || roi.y < 0 || roi.x + roi.width > g_raw_frame.cols
       || roi.y + roi.height > g_raw_frame.rows) return -1;

    cv::Mat roi_image = g_raw_frame(roi);
    cv::cvtColor(roi_image, g_gray_frame, cv::COLOR_BGR2GRAY);
    cv::flip(g_gray_frame, g_gray_frame, -1);
    cv::resize(g_gray_frame, g_gray_frame, cv::Size(MAX_VIDEO_POINT, MAX_VIDEO_LINE));

    double threshold = cv::threshold(g_gray_frame, g_binary_frame, 0, 255,
                                     cv::THRESH_BINARY | cv::THRESH_OTSU);
    binary_threshold = (uint8_t)threshold;

    for(int i = 0; i < MAX_VIDEO_LINE; i++)
    {
        const uint8_t *row = g_gray_frame.ptr<uchar>(MAX_VIDEO_LINE - 1 - i);
        for(int j = 0; j < MAX_VIDEO_POINT; j++) g_VideoImageData[i][j] = row[j];
    }

#if PARKING_ENABLE
    TargetRing_Detect();
    Parking_DetectZebra();
    g_parking_vision.ring_found  = target_ring_found != 0;
    g_parking_vision.ring_row    = target_ring_center.x;
    g_parking_vision.ring_col    = target_ring_center.y;
    g_parking_vision.ring_radius = target_ring_radius;
#endif

    Search();
    calcTurningCenter();

#if PARKING_ENABLE
    g_parking_vision.cross_candidate     = g_crossing_status.candidate;
    g_parking_vision.cross_active        = g_crossing_status.active;
    g_parking_vision.cross_repaired_rows = g_crossing_status.repaired_rows;
#endif
    return 0;
}

int Image_GetTurningCenter(void) { return turning_center; }

#if PARKING_ENABLE
void Image_GetParkingVision(ParkingVision *vision)
{
    if(vision != NULL) *vision = g_parking_vision;
}
#endif

const cv::Mat *Image_GetGrayFrame(void)   { return &g_gray_frame; }
const cv::Mat *Image_GetBinaryFrame(void) { return &g_binary_frame; }

void Image_Release(void)
{
    Camera_Release();
    g_raw_frame.release();
    g_gray_frame.release();
    g_binary_frame.release();
    g_overlay_frame.release();
}
#endif // IMAGE_ALGORITHM_ONLY
