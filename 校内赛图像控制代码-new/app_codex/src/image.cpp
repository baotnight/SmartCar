#include "image.h"
#include "lane_tracking.h"
#include <string.h>
#include <opencv2/imgproc.hpp>
#include "board_config.h"
#include "camera_driver.h"
#include <math.h>
#include <iostream>
#include <cstdio>

uint8_t g_VideoImageData[MAX_VIDEO_LINE][MAX_VIDEO_POINT]; // 灰度图像数组
uint8_t binary_threshold = 130; // OTSU 阈值


int edge_num_l = 0; // 左边沿点数
ImagePoint edge_l[MAX_EDGE_POINT_NUM]; // 左边沿点数组
int edge_num_r = 0; // 右边沿点数
ImagePoint edge_r[MAX_EDGE_POINT_NUM]; // 右边沿点数组
int mid_point_num = 0; // 中线点数
ImagePoint mid_points[MAX_MID_POINT_NUM]; // 中线点数组

int turning_center = IMAGE_CENTER_X; // 转向中心，默认在图像正中间

static cv::Mat g_raw_frame; // 摄像头原始 BGR 图像
static cv::Mat g_gray_frame; // 灰度图
static cv::Mat g_binary_frame; // OTSU 二值化图像
static cv::Mat g_overlay_frame; // 带算法标注的调试图
static LaneTrackingResult g_lane_result;
static_assert(MAX_VIDEO_POINT == LANE_IMAGE_WIDTH && MAX_VIDEO_LINE == LANE_IMAGE_HEIGHT,
              "lane tracking dimensions must match camera ROI");

// 为了代码简短的重命名宏定义
#define IMG g_VideoImageData        // 灰度图像数组
#define IMG_H MAX_VIDEO_LINE         // 图像高度
#define IMG_W MAX_VIDEO_POINT         // 图像宽度
#define MAX_WB_NUM MAX_WHITE_BLOCK_NUM     // 每行最大白块数量
#define TURN_HEIGHT TURNING_CALC_HEIGHT     // 转向中心计算高度

// 实用宏定义函数
#define IS_WHITE(x, y)      (IMG[(x)][(y)] > binary_threshold)
#ifndef MIN
#define MIN(a, b)           ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b)           ((a) > (b) ? (a) : (b))
#endif

/**
 * @brief 图像处理初始化，清空上一轮的遗留变量
 */
static void variable_init(void)
{
    edge_num_l = 0;
    edge_num_r = 0;
    mid_point_num = 0;
}

/**
 * @brief 图像处理主函数。
 */

/* ==================== 靶环识别 ==================== */

int target_ring_found = 0;              // 1 = 本帧识别到了靶环
ImagePoint target_ring_center = {0, 0}; // 靶环圆心：x = 行号(0 为图像最下面一行)，y = 列号
int target_ring_radius = 0;             // 靶环半径(像素)
int target_ring_reached = 0;            // 1 = 车已经开到靶环里（给控制端做停车判据）

#define RING_LINE_MAX_W   6     // 环线的最大线宽：长度 <= 6 的黑段才算环线（斑马线黑条/障碍块都更宽）
#define RING_INNER_MIN_W  2     // 环内白段最小长度
#define RING_INNER_MAX_W  40    // 环内白段最大长度
#define RING_MAX_SECTION  128   // 最多记录多少个“环截面”
#define RING_ROW_GAP      8     // 相邻截面行号差 <= 8 才算同一簇
#define RING_MIN_ROWS     4     // 一簇里至少要有 4 行截面才认可是环
#define RING_MIN_RADIUS   2     // 识别出的环最小/最大半径
#define RING_MAX_RADIUS   35
#define RING_MAX_RES      2.0f  // 圆拟合允许的最大残差(像素)
#define RING_MAX_RES2     2.0f  // 二维圆拟合允许的最大残差(像素)：专门用来排除斑马线的平行黑条
#define RING_OUTER_CHECK  3     // 环外侧检查多远是白路面
#define RING_OUTER_RATIO  7     // 至少 70% 的截面外侧是白路面
#define RING_REACHED_RADIUS  20 // 半径 >= 这个值 且 环心已对准 -> 认为车压在环上（阈值要在车上标定）
#define RING_REACHED_COL_TOL 10 // 环心列与图像中列的偏差容差

// 一行的 (细黑段, 白段, 细黑段) 三明治结构 = 圆环的一个“截面”
typedef struct {
    int16_t row;       // 行号
    int16_t col_l;     // 左侧黑段起点
    int16_t col_r;     // 右侧黑段终点
    float   half_w;    // 截面半宽(环的外半径在这一行的值)
    float   mid_col;   // 截面中心列(圆心的列)
} RingSection;

typedef struct {
    float center_row;  // 圆心行号（可能为负：环被图像下边界裁掉）
    float center_col;  // 圆心列号
    float radius;      // 半径
    float rms;         // 拟合残差
    int   sec_num;     // 参与拟合的截面数
} RingResult;

static RingSection g_ring_sec[RING_MAX_SECTION];

/**
 * @brief 逐行提取“环截面”：一行里 (细黑段, 白段, 细黑段) 的结构
 * @retval 记录到的截面个数
 * @note  靶环的圆线很细，所以左边一段黑、右边一段黑，中间夹着一块白色；
 *        斑马线的黑条和障碍块都比 RING_LINE_MAX_W 宽，会被直接排除。
 */
static int ring_collect_section(void)
{
    int num = 0;
    for(int row = LANE_SEARCH_START_ROW; row < IMG_H; row++)
    {
        const LaneRowResult &road = g_lane_result.rows[row];
        if(road.confidence < 55 || road.source == LANE_POINT_PREDICTED) continue;
        const int road_left = MAX(0, road.left + 3);
        const int road_right = MIN(IMG_W - 1, road.right - 3);
        int prev_start = -1;   // 本行上一个“细黑段”的起点
        int prev_end   = -1;   // 本行上一个“细黑段”的终点
        int col = road_left;

        while(col <= road_right)
        {
            if(IS_WHITE(row, col))
            {
                col++;
                continue;
            }

            int start = col;
            while(col <= road_right && !IS_WHITE(row, col)) col++;
            int end = col - 1;

            if(end - start + 1 <= RING_LINE_MAX_W)   // 细黑段：可能是环线
            {
                if(prev_start >= 0)
                {
                    int inner = start - prev_end - 1;   // 两段黑之间夹着的白 = 环内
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
                prev_start = start;
                prev_end   = end;
            }
            else   // 粗黑段(斑马线黑条、障碍块、背景)：三明治结构被打断
            {
                prev_start = -1;
                prev_end   = -1;
            }
        }
    }
    return num;
}

/**
 * @brief 用“截面行号 + 截面半宽”做最小二乘圆拟合
 * @note  圆的每行半宽满足：(row - cy)^2 + w^2 = R^2
 *        整理成：w^2 + row^2 = 2*cy*row + (R^2 - cy^2)
 *        令 u = w^2 + row^2，就是 u 关于 row 的直线拟合，斜率 k = 2*cy
 * @retval 0 成功，-1 失败
 */
static int ring_fit(const RingSection *sec, int num, RingResult *out)
{
    if(num < RING_MIN_ROWS)
    {
        return -1;
    }

    double sum_y = 0.0, sum_u = 0.0, sum_yy = 0.0, sum_yu = 0.0;
    for(int i = 0; i < num; i++)
    {
        double y = (double)sec[i].row;
        double w = (double)sec[i].half_w;
        double u = w * w + y * y;
        sum_y  += y;
        sum_u  += u;
        sum_yy += y * y;
        sum_yu += y * u;
    }

    double den = (double)num * sum_yy - sum_y * sum_y;
    if(fabs(den) < 1e-6)   // 所有截面都在同一行，拟合不出圆
    {
        return -1;
    }

    double k = ((double)num * sum_yu - sum_y * sum_u) / den;
    double b = (sum_u - k * sum_y) / (double)num;

    out->center_row = (float)(k * 0.5);
    double r2 = b + (double)out->center_row * out->center_row;
    if(r2 <= 0.0)
    {
        return -1;
    }
    out->radius = (float)sqrt(r2);

    double err = 0.0;
    for(int i = 0; i < num; i++)
    {
        double dy = (double)sec[i].row - (double)out->center_row;
        double d  = sqrt((double)sec[i].half_w * (double)sec[i].half_w + dy * dy) - (double)out->radius;
        err += d * d;
    }
    out->rms     = (float)sqrt(err / (double)num);
    out->sec_num = num;
    return 0;
}

/**
 * @brief 用黑线上的真实像素点 (列, 行) 做二维最小二乘圆拟合，返回拟合残差
 * @note  一维拟合只看 (行号, 半宽)，而斑马线的平行黑条在半宽上也“像”小圆；
 *        二维拟合要求这些黑点本身确实落在一个圆上，直线的黑条会残差很大。
 * @retval 0 成功（残差写入 rms_out），-1 失败
 */
static int ring_fit_points(const float *px, const float *py, int num, float *rms_out)
{
    if(num < 6)
    {
        return -1;
    }

    double Sx = 0.0, Sy = 0.0, Sxx = 0.0, Syy = 0.0, Sxy = 0.0, Sz = 0.0, Sxz = 0.0, Syz = 0.0;
    for(int i = 0; i < num; i++)
    {
        double x = (double)px[i];
        double y = (double)py[i];
        double z = x * x + y * y;
        Sx += x;  Sy += y;
        Sxx += x * x;  Syy += y * y;  Sxy += x * y;
        Sz += z;  Sxz += x * z;  Syz += y * z;
    }

    // 最小二乘：x^2 + y^2 + D*x + E*y + F = 0  ->  M * [D E F]^T = [-Sxz -Syz -Sz]
    double M[3][4];
    M[0][0] = Sxx; M[0][1] = Sxy; M[0][2] = Sx;          M[0][3] = -Sxz;
    M[1][0] = Sxy; M[1][1] = Syy; M[1][2] = Sy;          M[1][3] = -Syz;
    M[2][0] = Sx;  M[2][1] = Sy;  M[2][2] = (double)num; M[2][3] = -Sz;

    for(int col = 0; col < 3; col++)
    {
        int piv = col;
        for(int r = col + 1; r < 3; r++)
        {
            if(fabs(M[r][col]) > fabs(M[piv][col])) piv = r;
        }
        if(fabs(M[piv][col]) < 1e-9)
        {
            return -1;
        }
        if(piv != col)
        {
            for(int c = col; c < 4; c++)
            {
                double t = M[col][c];  M[col][c] = M[piv][c];  M[piv][c] = t;
            }
        }
        for(int r = 0; r < 3; r++)
        {
            if(r == col) continue;
            double f = M[r][col] / M[col][col];
            for(int c = col; c < 4; c++)
            {
                M[r][c] -= f * M[col][c];
            }
        }
    }

    double D = M[0][3] / M[0][0];
    double E = M[1][3] / M[1][1];
    double F = M[2][3] / M[2][2];

    double cx = -D * 0.5;
    double cy = -E * 0.5;
    double r2 = cx * cx + cy * cy - F;
    if(r2 <= 0.0)
    {
        return -1;
    }
    double R = sqrt(r2);
    double err = 0.0;
    for(int i = 0; i < num; i++)
    {
        double dx = (double)px[i] - cx;
        double dy = (double)py[i] - cy;
        double d  = sqrt(dx * dx + dy * dy) - R;
        err += d * d;
    }
    *rms_out = (float)sqrt(err / (double)num);
    return 0;
}

/**
 * @brief 对一簇截面做“拟合 -> 剔除离群 -> 再拟合”，并检查是否真的像靶环
 * @retval 0 成功（结果写入 out），-1 不是靶环
 */
static int ring_eval_cluster(const RingSection *sec, int num, RingResult *out)
{
    static RingSection cur[RING_MAX_SECTION];
    int cur_num = (num < RING_MAX_SECTION) ? num : RING_MAX_SECTION;
    for(int i = 0; i < cur_num; i++)
    {
        cur[i] = sec[i];
    }

    RingResult r;
    for(int iter = 0; iter < 5; iter++)
    {
        if(ring_fit(cur, cur_num, &r) != 0)
        {
            return -1;
        }

        // 按残差剔除离群截面（背景花纹、远处杂物的干扰）
        int keep = 0;
        for(int i = 0; i < cur_num; i++)
        {
            double dy = (double)cur[i].row - (double)r.center_row;
            double d  = sqrt((double)cur[i].half_w * (double)cur[i].half_w + dy * dy);
            if(fabs(d - (double)r.radius) <= (double)RING_MAX_RES)
            {
                cur[keep] = cur[i];
                keep++;
            }
        }
        if(keep == cur_num)
        {
            break;   // 已经没有离群点
        }
        cur_num = keep;
        if(cur_num < RING_MIN_ROWS)
        {
            return -1;
        }
    }

    if(ring_fit(cur, cur_num, &r) != 0 || r.rms > RING_MAX_RES)
    {
        return -1;
    }
    if(r.radius < (float)RING_MIN_RADIUS || r.radius > (float)RING_MAX_RADIUS)
    {
        return -1;
    }

    float w_min = cur[0].half_w;
    float w_max = cur[0].half_w;
    float col_sum = 0.0f;
    int   outer_ok = 0;

    for(int i = 0; i < cur_num; i++)
    {
        if(cur[i].half_w < w_min) w_min = cur[i].half_w;
        if(cur[i].half_w > w_max) w_max = cur[i].half_w;
        col_sum += cur[i].mid_col;

        // 环的外侧必须是白色路面，防止把背景/图像上方的花纹当成环
        int row  = cur[i].row;
        int lcol = cur[i].col_l - RING_OUTER_CHECK;
        int rcol = cur[i].col_r + RING_OUTER_CHECK;
        if(lcol >= 0 && rcol < IMG_W && IS_WHITE(row, lcol) && IS_WHITE(row, rcol))
        {
            outer_ok++;
        }
    }

    if(w_max - w_min < 2.0f)                                   // 半宽不变 -> 是斑马线/竖直条纹，不是圆
    {
        return -1;
    }
    if(outer_ok * 10 < cur_num * RING_OUTER_RATIO)              // 环外面不是路面
    {
        return -1;
    }

        // 复核：把黑线上的点做一次真正的二维圆拟合，斑马线的平行黑条会被这一步排除
    {
        static float px[2 * RING_MAX_SECTION];
        static float py[2 * RING_MAX_SECTION];
        int pnum = 0;
        for(int i = 0; i < cur_num; i++)
        {
            px[pnum] = (float)cur[i].col_l;  py[pnum] = (float)cur[i].row;  pnum++;
            px[pnum] = (float)cur[i].col_r;  py[pnum] = (float)cur[i].row;  pnum++;
        }
        float rms2 = 0.0f;
        if(ring_fit_points(px, py, pnum, &rms2) != 0 || rms2 > RING_MAX_RES2)
        {
            return -1;
        }
    }

    r.center_col = col_sum / (float)cur_num;
    *out = r;
    return 0;
}

/**
 * @brief 靶环识别主函数
 * @note  应在搜线之后调用（只用二值图，不改变左右边沿和中线）
 */
static void TargetRing_Detect(void)
{
    target_ring_found   = 0;
    target_ring_radius  = 0;
    target_ring_reached = 0;

    int num = ring_collect_section();
    if(num < RING_MIN_ROWS)
    {
        return;
    }

    // 按行号把截面分成几簇：相邻截面行号差 <= RING_ROW_GAP 算同一簇
    RingResult best;
    int has_best = 0;
    int i = 0;
    while(i < num)
    {
        int j = i + 1;
        while(j < num && (g_ring_sec[j].row - g_ring_sec[j - 1].row) <= RING_ROW_GAP)
        {
            j++;
        }

        RingResult r;
        if(ring_eval_cluster(&g_ring_sec[i], j - i, &r) == 0)
        {
            // 取截面最多的那一簇；数量一样时取拟合更好的
            if(!has_best || r.sec_num > best.sec_num ||
               (r.sec_num == best.sec_num && r.rms < best.rms))
            {
                best = r;
                has_best = 1;
            }
        }
        i = j;
    }

    if(!has_best)
    {
        return;
    }

    target_ring_found    = 1;
    target_ring_center.x = (int16_t)(best.center_row + 0.5f);   // 行号，可能为负（环被下边界裁掉）
    target_ring_center.y = (int16_t)(best.center_col + 0.5f);   // 列号
    target_ring_radius   = (int)(best.radius + 0.5f);

    /* 车是否已经开到靶环里：环已经很大（说明很近），而且环心基本对着图像中间（车已对准环心）。
       控制端可以直接用这个标志决定停车；两个阈值请在车上用实际视频标定。
       注意：车完全进环后，环的内白段会宽到超过 RING_INNER_MAX_W，识别会“消失”，
       这是正常的，控制端不要把识别丢失当成故障。*/
    if(target_ring_radius >= RING_REACHED_RADIUS &&
       abs(target_ring_center.y - IMAGE_CENTER_X) <= RING_REACHED_COL_TOL)
    {
        target_ring_reached = 1;
    }
}


void Search()
{
    variable_init();
    target_ring_found = 0;
    target_ring_radius = 0;
    target_ring_reached = 0;
    LaneTracking_Process(g_VideoImageData, binary_threshold, &g_lane_result);
    for(int row = LANE_SEARCH_START_ROW; row < MAX_VIDEO_LINE; ++row)
    {
        const LaneRowResult &point = g_lane_result.rows[row];
        if(point.confidence == 0) continue;
        const int index = edge_num_l;
        if(index >= MAX_EDGE_POINT_NUM || index >= MAX_MID_POINT_NUM) break;
        edge_l[index] = {(int16_t)row, point.left};
        edge_r[index] = {(int16_t)row, point.right};
        mid_points[index] = {(int16_t)row, (int16_t)((point.left + point.right) / 2)};
        ++edge_num_l;
        ++edge_num_r;
        ++mid_point_num;
    }
    if(g_lane_result.valid) TargetRing_Detect();
}

void calcTurningCenter(void)
{
    turning_center = g_lane_result.turning_center;
}

int Image_IsLaneValid(void) { return g_lane_result.valid; }
int Image_GetLaneConfidence(void) { return g_lane_result.confidence; }
int Image_IsZebraCrossing(void) { return g_lane_result.zebra; }
int Image_IsCrossroad(void) { return g_lane_result.cross; }

void Image_ResetTracking(void)
{
    LaneTracking_Reset();
    memset(&g_lane_result, 0, sizeof(g_lane_result));
    g_lane_result.turning_center = IMAGE_CENTER_X;
    turning_center = IMAGE_CENTER_X;
    variable_init();
    target_ring_found = target_ring_radius = target_ring_reached = 0;
}

/**
 * @brief 绘制图像算法运行信息。
 * @note 应在 Search() 和 calcTurningCenter() 之后调用。
 */
void Image_DrawOverlay(void)
{
    cv::Mat display;
    #ifdef DEBUG
    // cv::cvtColor(binaryFrame, display, cv::COLOR_GRAY2BGR); // 在二值化图像上绘制
    cv::cvtColor(grayFrame, display, cv::COLOR_GRAY2BGR); // 在灰度图上绘制
    #else
    // cv::cvtColor(g_binary_frame, display, cv::COLOR_GRAY2BGR); // 在二值化图像上绘制
    cv::cvtColor(g_gray_frame, display, cv::COLOR_GRAY2BGR); // 在灰度图上绘制
    #endif

    const cv::Scalar red(0, 0, 255);
    const cv::Scalar green(0, 255, 0);
    const cv::Scalar blue(255, 0, 0);

    // 绘制左边沿
    for(int i = 0; i < edge_num_l; i++)
    {
        const int px = edge_l[i].y;
        const int py = MAX_VIDEO_LINE - 1 - edge_l[i].x;

        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
        {
            cv::circle(display, cv::Point(px, py), 1, red, -1);
        }
    }

    // 绘制右边沿
    for(int i = 0; i < edge_num_r; i++)
    {
        const int px = edge_r[i].y;
        const int py = MAX_VIDEO_LINE - 1 - edge_r[i].x;

        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
        {
            cv::circle(display, cv::Point(px, py), 1, green, -1);
        }
    }

    // 绘制中线
    for(int i = 0; i < mid_point_num; i++)
    {
        const int px = mid_points[i].y;
        const int py = MAX_VIDEO_LINE - 1 - mid_points[i].x;

        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
        {
            const LaneRowResult &row = g_lane_result.rows[mid_points[i].x];
            const cv::Scalar color = row.source == LANE_POINT_PREDICTED ? cv::Scalar(128, 128, 128) :
                (row.source >= LANE_POINT_SINGLE_EDGE ? cv::Scalar(0, 165, 255) : blue);
            cv::circle(display, cv::Point(px, py), 1, color, -1);
        }
    }

        // 绘制识别到的靶环（黄色圆圈 + 圆心）
    if(target_ring_found)
    {
        const cv::Scalar yellow(0, 255, 255);
        const int px = target_ring_center.y;
        const int py = MAX_VIDEO_LINE - 1 - target_ring_center.x;

        cv::circle(display, cv::Point(px, py), target_ring_radius, yellow, 1);
        cv::circle(display, cv::Point(px, py), 1, yellow, -1);
    }

    char status[80];
    snprintf(status, sizeof(status), "lane:%s c:%d Z:%d X:%d", g_lane_result.valid ? "OK" : "LOST",
             g_lane_result.confidence, g_lane_result.zebra, g_lane_result.cross);
    cv::putText(display, status, cv::Point(2, 9), cv::FONT_HERSHEY_SIMPLEX, 0.25,
                g_lane_result.valid ? cv::Scalar(255, 255, 255) : cv::Scalar(0, 0, 255), 1);
    g_overlay_frame = display;
}

/**
 * @brief 获取绘制了算法运行信息的图像。
 * @retval 带标注的 BGR 图像指针，调用者只读使用，不要手动 release。
 */
const cv::Mat *Image_GetOverlayFrame(void)
{
    return &g_overlay_frame;
}

/**
 * @brief 初始化摄像头。
 * @retval 0 成功。
 * @retval -1 失败。
 */
int Image_Init(void)
{
    if(Camera_Init() != 0)
    {
        return -1;
    }
    Image_ResetTracking();
    return 0;
}

/**
 * @brief 采集一帧图像并完成图像处理。
 * @retval 0 成功。
 * @retval -1 失败。
 */
int Image_Update(void)
{
    // 采集图像
    if(Camera_ReadFrame(&g_raw_frame) != 0 || g_raw_frame.empty())
    {
        return -1;
    }

    // 定义 ROI，裁剪图像
    cv::Rect roi(CAMERA_ROI_X, CAMERA_ROI_Y, CAMERA_ROI_WIDTH, CAMERA_ROI_HEIGHT);

    // 范围检查，防止越界
    if(roi.x < 0 || roi.y < 0 || roi.x + roi.width > g_raw_frame.cols || roi.y + roi.height > g_raw_frame.rows)
    {
        return -1;
    }

    cv::Mat roi_image = g_raw_frame(roi);

    // 转换成灰度图
    cv::cvtColor(roi_image, g_gray_frame, cv::COLOR_BGR2GRAY);

    // 如果摄像头装反了可以取消下面的注释，用代码翻转图像
    cv::flip(g_gray_frame, g_gray_frame, -1);

    // OTSU 二值化
    double threshold = cv::threshold(g_gray_frame, g_binary_frame, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    binary_threshold = (uint8_t)threshold;

    // 将灰度图像写入数组 g_VideoImageData
    for(int i = 0; i < MAX_VIDEO_LINE; i++)
    {
        const uint8_t *row = g_gray_frame.ptr<uchar>(MAX_VIDEO_LINE - 1 - i);
        for(int j = 0; j < MAX_VIDEO_POINT; j++)
        {
            g_VideoImageData[i][j] = row[j];
        }
    }
    // 调用图像处理算法
    Search();
    // 计算控制中心
    calcTurningCenter();
    return 0;
}

/**
 * @brief 获取当前转向中心。
 * @retval 转向中心。
 */
int Image_GetTurningCenter(void)
{
    return turning_center;
}

/**
 * @brief 获取灰度图像。
 * @retval 灰度图像指针，调用者只读使用，不要手动 delete 或 release
 */
const cv::Mat *Image_GetGrayFrame(void)
{
    return &g_gray_frame;
}

/**
 * @brief 获取二值图像。
 * @retval 二值图像指针，调用者只读使用，不要手动 delete 或 release
 */
const cv::Mat *Image_GetBinaryFrame(void)
{
    return &g_binary_frame;
}

/**
 * @brief 释放摄像头和图像缓存。
 * @retval 无。
 */
void Image_Release(void)
{
    Camera_Release();
    g_raw_frame.release();
    g_gray_frame.release();
    g_binary_frame.release();
    g_overlay_frame.release();
}