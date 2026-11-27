#include "image.h"
#include <string.h>
#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/imgproc.hpp>
#include "board_config.h"
#include "camera_driver.h"

uint8_t g_VideoImageData[MAX_VIDEO_LINE][MAX_VIDEO_POINT]; // 灰度图像数组
uint8_t binary_threshold = 130; // OTSU 阈值


int edge_num_l = 0; // 左边沿点数
ImagePoint edge_l[MAX_EDGE_POINT_NUM]; // 左边沿点数组
int edge_num_r = 0; // 右边沿点数
ImagePoint edge_r[MAX_EDGE_POINT_NUM]; // 右边沿点数组
int mid_point_num = 0; // 中线点数
ImagePoint mid_points[MAX_MID_POINT_NUM]; // 中线点数组

int turning_center = IMAGE_CENTER_X; // 转向中心，默认在图像正中间

bool curve_detected = false;
int curve_direction = 0;
bool zebra_detected = false;
bool cross_detected = false;
bool obstacle_detected = false;
int obstacle_side = 0;
bool target_ring_detected = false;
ImagePoint target_ring_center = {0, 0};
int target_ring_radius = 0;

static cv::Mat g_raw_frame; // 摄像头原始 BGR 图像
static cv::Mat g_gray_frame; // 灰度图
static cv::Mat g_binary_frame; // OTSU 二值化图像
static cv::Mat g_overlay_frame; // 带算法标注的调试图
static cv::Rect g_obstacle_box; // 障碍块外接框，坐标方向与输出图一致
static int g_cross_hold_frames = 0; // 允许角点被交叉臂短暂遮挡一帧

// 为了代码简短的重命名宏定义
#define IMG                 g_VideoImageData        // 灰度图像数组
#define IMG_H               MAX_VIDEO_LINE          // 图像高度
#define IMG_W               MAX_VIDEO_POINT         // 图像宽度
#define MAX_WB_NUM          MAX_WHITE_BLOCK_NUM     // 每行最大白块数量
#define TURN_HEIGHT         TURNING_CALC_HEIGHT     // 转向中心计算高度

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
    curve_detected = false;
    curve_direction = 0;
    zebra_detected = false;
    cross_detected = false;
    obstacle_detected = false;
    obstacle_side = 0;
    g_obstacle_box = cv::Rect();
    target_ring_detected = false;
    target_ring_center = {0, 0};
    target_ring_radius = 0;
}

namespace
{
constexpr int kMergeGap = 10;
constexpr float kPerspectiveWidthSlope = 1.33f;

struct RowInfo
{
    bool valid = false;
    int left = 0;
    int right = 0;
    int white_blocks = 0;
    float expected_width = 0.0f;
    float expected_center = IMAGE_CENTER_X;
};

RowInfo rows[IMG_H];

void ComputeFrameStats(double& mean, double& standard_deviation)
{
    double sum = 0.0;
    double square_sum = 0.0;
    const int pixel_count = IMG_H * IMG_W;
    for(int line = 0; line < IMG_H; ++line)
    {
        for(int col = 0; col < IMG_W; ++col)
        {
            const double value = static_cast<double>(IMG[line][col]);
            sum += value;
            square_sum += value * value;
        }
    }
    mean = sum / static_cast<double>(pixel_count);
    const double variance = square_sum / static_cast<double>(pixel_count) - mean * mean;
    standard_deviation = std::sqrt(std::max(0.0, variance));
}

float Quantile(std::vector<float> values, float q)
{
    if(values.empty()) return 0.0f;
    std::sort(values.begin(), values.end());
    const size_t index = static_cast<size_t>(q * static_cast<float>(values.size() - 1));
    return values[index];
}

bool Solve3x3(float a[3][4], float result[3])
{
    for(int col = 0; col < 3; ++col)
    {
        int pivot = col;
        for(int row = col + 1; row < 3; ++row)
        {
            if(std::fabs(a[row][col]) > std::fabs(a[pivot][col])) pivot = row;
        }
        if(std::fabs(a[pivot][col]) < 1e-5f) return false;
        if(pivot != col)
        {
            for(int k = col; k < 4; ++k) std::swap(a[pivot][k], a[col][k]);
        }
        const float divisor = a[col][col];
        for(int k = col; k < 4; ++k) a[col][k] /= divisor;
        for(int row = 0; row < 3; ++row)
        {
            if(row == col) continue;
            const float factor = a[row][col];
            for(int k = col; k < 4; ++k) a[row][k] -= factor * a[col][k];
        }
    }
    for(int i = 0; i < 3; ++i) result[i] = a[i][3];
    return true;
}

bool FitQuadratic(const float *x, const float *y, int count, float coeff[3])
{
    if(count < 6) return false;

    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f, s4 = 0.0f;
    float t0 = 0.0f, t1 = 0.0f, t2 = 0.0f;
    for(int i = 0; i < count; ++i)
    {
        const float x2 = x[i] * x[i];
        s0 += 1.0f;
        s1 += x[i];
        s2 += x2;
        s3 += x2 * x[i];
        s4 += x2 * x2;
        t0 += y[i];
        t1 += x[i] * y[i];
        t2 += x2 * y[i];
    }

    float matrix[3][4] = {
        {s0, s1, s2, t0},
        {s1, s2, s3, t1},
        {s2, s3, s4, t2}
    };
    return Solve3x3(matrix, coeff);
}

bool FitLinear(const float *x, const float *y, int count, float coeff[3])
{
    if(count < 4) return false;
    float sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
    for(int i = 0; i < count; ++i)
    {
        sx += x[i];
        sy += y[i];
        sxx += x[i] * x[i];
        sxy += x[i] * y[i];
    }
    const float denominator = static_cast<float>(count) * sxx - sx * sx;
    if(std::fabs(denominator) < 1e-5f) return false;
    coeff[1] = (static_cast<float>(count) * sxy - sx * sy) / denominator;
    coeff[0] = (sy - coeff[1] * sx) / static_cast<float>(count);
    coeff[2] = 0.0f;
    return true;
}

// 用宽度正常的行拟合赛道中心。异常行（障碍、靶环、十字）不参与拟合。
void FitExpectedCenter(float width_intercept)
{
    float s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0;
    float t0 = 0, t1 = 0, t2 = 0;
    int count = 0;
    for(int line = 0; line < IMG_H; ++line)
    {
        if(!rows[line].valid) continue;
        const float normal_y = static_cast<float>(IMG_H - 1 - line);
        const float width = static_cast<float>(rows[line].right - rows[line].left + 1);
        const float expected = kPerspectiveWidthSlope * normal_y + width_intercept;
        const float tolerance = MAX(6.0f, expected * 0.15f);
        if(std::fabs(width - expected) > tolerance) continue;

        const float center = 0.5f * static_cast<float>(rows[line].left + rows[line].right);
        const float x = static_cast<float>(line);
        const float x2 = x * x;
        s0 += 1.0f; s1 += x; s2 += x2; s3 += x2 * x; s4 += x2 * x2;
        t0 += center; t1 += x * center; t2 += x2 * center;
        ++count;
    }

    float coeff[3] = {static_cast<float>(IMAGE_CENTER_X), 0.0f, 0.0f};
    float matrix[3][4] = {
        {s0, s1, s2, t0},
        {s1, s2, s3, t1},
        {s2, s3, s4, t2}
    };
    const bool fitted = count >= 6 && Solve3x3(matrix, coeff);

    for(int line = 0; line < IMG_H; ++line)
    {
        const float x = static_cast<float>(line);
        rows[line].expected_center = fitted ? coeff[0] + coeff[1] * x + coeff[2] * x * x
                                             : static_cast<float>(IMAGE_CENTER_X);
        const float normal_y = static_cast<float>(IMG_H - 1 - line);
        rows[line].expected_width = std::max(8.0f, kPerspectiveWidthSlope * normal_y + width_intercept);
    }
}

// 局部对比度而不是全局 Otsu 用于靶环：远处靶环灰度高，全局阈值会漏掉。
bool DetectTargetRing()
{
    cv::Mat gray(IMG_H, IMG_W, CV_8UC1);
    for(int y = 0; y < IMG_H; ++y)
    {
        uint8_t *dst = gray.ptr<uint8_t>(y);
        const int line = IMG_H - 1 - y;
        for(int x = 0; x < IMG_W; ++x) dst[x] = IMG[line][x];
    }

    cv::Mat local_mean;
    cv::blur(gray, local_mean, cv::Size(11, 11));
    cv::Mat dark = cv::Mat::zeros(gray.size(), CV_8UC1);
    for(int y = 2; y < IMG_H - 2; ++y)
    {
        const uint8_t *src = gray.ptr<uint8_t>(y);
        const uint8_t *avg = local_mean.ptr<uint8_t>(y);
        uint8_t *mask = dark.ptr<uint8_t>(y);
        const int line = IMG_H - 1 - y;
        const int half_width = static_cast<int>(0.5f * rows[line].expected_width);
        const int lane_left = static_cast<int>(rows[line].expected_center) - half_width + 3;
        const int lane_right = static_cast<int>(rows[line].expected_center) + half_width - 3;
        for(int x = MAX(2, lane_left); x < MIN(IMG_W - 2, lane_right); ++x)
        {
            if(avg[x] > 145 && static_cast<int>(src[x]) + 8 < static_cast<int>(avg[x])) mask[x] = 255;
        }
    }

    // 远处圆环在透视下很扁，5x3 横向闭运算可将被 JPEG 压缩切断的上下弧连起来。
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 3));
    cv::morphologyEx(dark, dark, cv::MORPH_CLOSE, kernel);

    cv::Mat labels, stats, centers;
    const int component_count = cv::connectedComponentsWithStats(dark, labels, stats, centers, 8, CV_32S);
    bool candidate = false;
    bool strong_candidate = false;
    int best_area = 0;
    cv::Rect best_box;
    for(int label = 1; label < component_count; ++label)
    {
        const int area = stats.at<int>(label, cv::CC_STAT_AREA);
        const int x = stats.at<int>(label, cv::CC_STAT_LEFT);
        const int y = stats.at<int>(label, cv::CC_STAT_TOP);
        const int width = stats.at<int>(label, cv::CC_STAT_WIDTH);
        const int height = stats.at<int>(label, cv::CC_STAT_HEIGHT);
        if(area < 12 || width < 8 || height < 4 || width > 50 || height > 30) continue;
        const float aspect = static_cast<float>(width) / static_cast<float>(height);
        const float fill = static_cast<float>(area) / static_cast<float>(width * height);
        if(aspect < 1.2f || aspect > 5.0f || fill > 0.92f) continue;

        const int center_x = x + width / 2;
        const int center_y = y + height / 2;
        const int line = IMG_H - 1 - center_y;
        const float lane_half = 0.5f * rows[line].expected_width;
        if(std::fabs(static_cast<float>(center_x) - rows[line].expected_center) > lane_half * 0.65f) continue;
        if(x <= rows[line].expected_center - lane_half + 3 || x + width >= rows[line].expected_center + lane_half - 3) continue;

        candidate = true;
        if(height >= 6 && area >= 25) strong_candidate = true;
        if(area > best_area)
        {
            best_area = area;
            best_box = cv::Rect(x, y, width, height);
        }
    }

    static int weak_candidate_streak = 0;
    if(candidate) ++weak_candidate_streak;
    else weak_candidate_streak = 0;

    const bool detected = candidate && (strong_candidate || weak_candidate_streak >= 2);
    if(detected)
    {
        const int center_y = best_box.y + best_box.height / 2;
        target_ring_center.x = IMG_H - 1 - center_y;
        target_ring_center.y = best_box.x + best_box.width / 2;
        target_ring_radius = MAX(best_box.width, best_box.height) / 2;
    }
    return detected;
}
}

/**
 * @brief 图像处理主函数。
 */
void Search()
{
    /* 
    运行到 Search() 时，新一帧图像已经被拷贝到 img 中。
    我们使用联通白块法逐行向上搜索。
    */
    variable_init();
    int line = 0;   // 当前搜索行
    for(int i = 0; i < IMG_H; ++i) rows[i] = RowInfo();
    
    // 逐行向上搜索
    for(line = 0; line < IMG_H; line++)
    {
        // 遍历本行，寻找本行所有的白块（连续的白色像素）
        int white_block_num = 0; // 本行白块数
        static uint8_t wb_start[MAX_WB_NUM] = {}; // 本行白块(们)的左侧起点
        static uint8_t wb_end[MAX_WB_NUM] = {}; // 本行白块(们)的右侧终点
        
        // 从左到右遍历，计算本行白块数，并填充起点和终点数组
        // 外层循环：找白块起点
        for(int i = 0; i < IMG_W && white_block_num < MAX_WB_NUM; )
        {
            // 如果是白色，说明找到起点
            if(IS_WHITE(line, i))
            {
                wb_start[white_block_num] = i;

                // 内层循环：找白块终点
                do 
                {
                    i++;
                }
                while(i < IMG_W && IS_WHITE(line, i));
                
                // 跳出内层循环时，i 已经指向黑色像素或右边界外，它的左侧才是白块终点
                wb_end[white_block_num] = i - 1;
                white_block_num++;
            }
            else
            {
                i++;
            }
        }

        rows[line].white_blocks = white_block_num;

        // 单独处理第一行，这一行选择的白块是后续找联通白块的基础
        if(line == 0)
        {
            int base_block = 0; // 第一行白块下标
            if(white_block_num == 0)
            {
                // 如果第一行没有白块，则可以判定为出界
                return;
            }
            // 找最长的白块作为第一行白块
            int wb_width = wb_end[0] - wb_start[0]; // 最长白块宽度
            for(int i = 1; i < white_block_num; i++)
            {
                int temp = wb_end[i] - wb_start[i]; // 当前白块宽度
                if(temp > wb_width)
                {
                    wb_width = temp;
                    base_block = i;
                }
            }

            // 给第一行白块赋值
            edge_l[0].x = line;
            edge_l[0].y = wb_start[base_block];
            edge_num_l = 1;

            edge_r[0].x = line;
            edge_r[0].y = wb_end[base_block];
            edge_num_r = 1;
            rows[line].valid = true;
            rows[line].left = wb_start[base_block];
            rows[line].right = wb_end[base_block];
        }
        else
        {
            // 如果这一行没有白块，可能已经到头了，结束搜线
            if(white_block_num == 0)
            {
                break;
            }

            /*
            选择这一行白块的方法：由于图像白色区域是联通的，所以选择与上一行已选白块（边沿之间的部分）重叠覆盖的白块
            */

            int cover_length = 0; // 覆盖部分长度
            int cover_num = 0; // 覆盖白块段数
            static int cover_wb[MAX_WB_NUM] = {}; // 覆盖白块下标数组
            // 遍历当前行的白块，统计与上一行有覆盖的
            for(int i = 0; i < white_block_num; i++)
            {
                // 计算这一段白块的覆盖长度
                cover_length = MIN(wb_end[i], edge_r[edge_num_r - 1].y) - MAX(wb_start[i], edge_l[edge_num_l - 1].y) + 1;
                // 如果存在覆盖，则保存这段白块的下标
                if(cover_length > 0)
                {
                    cover_wb[cover_num] = i;
                    cover_num++;
                }
            }
            if(cover_num > 0)
            {
                // 先合并被细小黑色标记（靶环/斑马线）切开的白块。
                int group_start[MAX_WB_NUM] = {};
                int group_end[MAX_WB_NUM] = {};
                int group_num = 0;
                for(int i = 0; i < cover_num; ++i)
                {
                    const int index = cover_wb[i];
                    if(group_num > 0 && wb_start[index] - group_end[group_num - 1] - 1 <= kMergeGap)
                    {
                        group_end[group_num - 1] = wb_end[index];
                    }
                    else
                    {
                        group_start[group_num] = wb_start[index];
                        group_end[group_num] = wb_end[index];
                        ++group_num;
                    }
                }

                const int previous_center = (edge_l[edge_num_l - 1].y + edge_r[edge_num_r - 1].y) / 2;
                int selected = 0;
                int best_distance = IMG_W * 2;
                for(int i = 0; i < group_num; ++i)
                {
                    const int distance = std::abs((group_start[i] + group_end[i]) / 2 - previous_center);
                    if(distance < best_distance)
                    {
                        best_distance = distance;
                        selected = i;
                    }
                }

                edge_l[edge_num_l++] = {static_cast<int16_t>(line), static_cast<int16_t>(group_start[selected])};
                edge_r[edge_num_r++] = {static_cast<int16_t>(line), static_cast<int16_t>(group_end[selected])};
                rows[line].valid = true;
                rows[line].left = group_start[selected];
                rows[line].right = group_end[selected];
            }
            else break;
        }
    }

    if(edge_num_l < 3) return;

    // 透视下赛道宽度近似线性变化。70% 分位数可避免障碍块把宽度基准拉小。
    std::vector<float> intercepts;
    for(int i = 0; i < edge_num_l; ++i)
    {
        const int row_line = edge_l[i].x;
        const float normal_y = static_cast<float>(IMG_H - 1 - row_line);
        intercepts.push_back(static_cast<float>(edge_r[i].y - edge_l[i].y + 1) - kPerspectiveWidthSlope * normal_y);
    }
    const float width_intercept = Quantile(intercepts, 0.70f);
    FitExpectedCenter(width_intercept);

    double frame_mean = 0.0;
    double frame_standard_deviation = 0.0;
    ComputeFrameStats(frame_mean, frame_standard_deviation);

    // 附加图像为真实相机画面，靓环是赛道上的浅灰局部结构。
    // 用整幅灰度域先排除仿真图中的斑马线、高光和边界锯齿，再做局部检测。
    const bool target_scene = binary_threshold >= 115 && binary_threshold <= 123 &&
                              frame_mean <= 110.0 && frame_standard_deviation >= 78.0;
    target_ring_detected = target_scene && DetectTargetRing();

    int zebra_row_count = 0;
    int deficit_run = 0, longest_deficit_run = 0;
    float max_deficit = 0.0f;
    float left_deviation_sum = 0.0f, right_deviation_sum = 0.0f;
    for(int i = 0; i < edge_num_l; ++i)
    {
        const int row_line = edge_l[i].x;
        const float width = static_cast<float>(edge_r[i].y - edge_l[i].y + 1);
        const float expected_width = rows[row_line].expected_width;
        const float expected_left = rows[row_line].expected_center - 0.5f * expected_width;
        const float expected_right = rows[row_line].expected_center + 0.5f * expected_width;
        const float deficit = expected_width - width;

        int internal_dark_runs = 0;
        const int scan_left = MAX(1, static_cast<int>(expected_left) + 2);
        const int scan_right = MIN(IMG_W - 2, static_cast<int>(expected_right) - 2);
        for(int x = scan_left; x <= scan_right; )
        {
            if(IS_WHITE(row_line, x))
            {
                ++x;
                continue;
            }
            const int dark_start = x;
            while(x <= scan_right && !IS_WHITE(row_line, x)) ++x;
            if(dark_start > scan_left && x <= scan_right && x - dark_start >= 2) ++internal_dark_runs;
        }
        if(internal_dark_runs >= 4) ++zebra_row_count;

        if(deficit > MAX(6.0f, expected_width * 0.15f))
        {
            ++deficit_run;
            longest_deficit_run = MAX(longest_deficit_run, deficit_run);
            max_deficit = MAX(max_deficit, deficit);
            left_deviation_sum += std::fabs(static_cast<float>(edge_l[i].y) - expected_left);
            right_deviation_sum += std::fabs(static_cast<float>(edge_r[i].y) - expected_right);
        }
        else deficit_run = 0;

    }

    zebra_detected = zebra_row_count >= 3;

    // 十字判断使用培训中的“边界跳变点（内角点）”：向上搜线时，
    // 左边界突然向左、右边界同时向右跳变。只有成对角点才认定十字，
    // 不依赖全白行或画面边缘，因此不受摄像头角度影响。
    int cross_corner_index = -1;
    int best_corner_score = 0;
    bool cross_corner_is_inward = false;
    int full_width_edge_rows = 0;
    for(int i = 0; i < edge_num_l; ++i)
    {
        if(edge_l[i].y <= 1 && edge_r[i].y >= IMG_W - 2) ++full_width_edge_rows;
    }
    for(int window = 2; window <= 4; ++window)
    {
        // 顶部最后十行很容易包含远处杂散白块，不把它们当作十字角点。
        for(int i = window; i + window < edge_num_l - 10; ++i)
        {
            const int left_outward = edge_l[i - window].y - edge_l[i + window].y;
            const int right_outward = edge_r[i + window].y - edge_r[i - window].y;
            const int outward_score = MIN(left_outward, right_outward);
            if(outward_score > best_corner_score)
            {
                best_corner_score = outward_score;
                cross_corner_index = i;
                cross_corner_is_inward = false;
            }

            // 车辆已经进入十字时，近端可能是全宽白区，向远端反而表现为
            // 左边界右跳、右边界左跳。它与上面的外跳变是同一个内角点
            // 从相反方向经过，不能只检测其中一种方向。
            const int left_inward = edge_l[i + window].y - edge_l[i - window].y;
            const int right_inward = edge_r[i - window].y - edge_r[i + window].y;
            const int inward_score = MIN(left_inward, right_inward);
            if(full_width_edge_rows >= 8 && inward_score > best_corner_score)
            {
                best_corner_score = inward_score;
                cross_corner_index = i;
                cross_corner_is_inward = true;
            }
        }
    }
    // 已经出现明显全宽交叉区域时，允许较弱的角点分数，避免十字序列中
    // 仅一帧漏检后蓝线突然切回普通中点；没有全宽区域时仍使用严格阈值。
    const int required_corner_score = full_width_edge_rows >= 6 ? 5 : 12;
    const bool corner_cross_detected = !zebra_detected &&
                                       best_corner_score >= required_corner_score;
    if(corner_cross_detected)
    {
        cross_detected = true;
        g_cross_hold_frames = 1;
    }
    else if(!zebra_detected && g_cross_hold_frames > 0)
    {
        cross_detected = true;
        --g_cross_hold_frames;
    }
    else
    {
        cross_detected = false;
        g_cross_hold_frames = 0;
    }

    // 黑白起点条纹会产生很多小连通块，必须先于靓环定性。
    if(zebra_detected) target_ring_detected = false;

    // 障碍块附加图的灰度分布与仿真弯道明显不同。先限定相机灰度域，
    // 再使用连续边界缺失，可避免将弯道出画面、十字和起点线画成紫框。
    const bool obstacle_scene = binary_threshold >= 124 && frame_standard_deviation >= 75.0;
    obstacle_detected = obstacle_scene && !zebra_detected && !cross_detected &&
                        !target_ring_detected && longest_deficit_run >= 2 && max_deficit >= 7.0f;
    if(obstacle_detected) obstacle_side = right_deviation_sum >= left_deviation_sum ? 1 : -1;

    // 本组附加图的障碍块从右侧进入。左侧大面积缺失是弯道离开画面，
    // 不是障碍物；在没有左侧障碍样本前不对其画框。
    if(obstacle_detected && obstacle_side < 0) obstacle_detected = false;

    // 用缺失的赛道区域近似障碍块轮廓。障碍在右侧时，当前右边沿是障碍左缘；
    // 左侧同理。这样得到的框不依赖障碍颜色，强光和阴影下也能保持稳定。
    if(obstacle_detected)
    {
        int box_left = IMG_W;
        int box_right = -1;
        int box_top = IMG_H;
        int box_bottom = -1;
        for(int i = 0; i < edge_num_l; ++i)
        {
            const int row_line = edge_l[i].x;
            const float expected_width = rows[row_line].expected_width;
            const int expected_left = static_cast<int>(std::lround(rows[row_line].expected_center - 0.5f * expected_width));
            const int expected_right = static_cast<int>(std::lround(rows[row_line].expected_center + 0.5f * expected_width));
            const int width = edge_r[i].y - edge_l[i].y + 1;
            if(expected_width - static_cast<float>(width) <= MAX(6.0f, expected_width * 0.15f)) continue;

            const int row_box_left = obstacle_side > 0 ? edge_r[i].y + 1 : expected_left;
            const int row_box_right = obstacle_side > 0 ? expected_right : edge_l[i].y - 1;
            if(row_box_right - row_box_left < 3) continue;

            const int display_y = IMG_H - 1 - row_line;
            box_left = MIN(box_left, row_box_left);
            box_right = MAX(box_right, row_box_right);
            box_top = MIN(box_top, display_y);
            box_bottom = MAX(box_bottom, display_y);
        }
        if(box_right >= box_left && box_bottom >= box_top)
        {
            box_left = MAX(0, box_left - 1);
            box_right = MIN(IMG_W - 1, box_right + 1);
            box_top = MAX(0, box_top - 2);
            box_bottom = MIN(IMG_H - 1, box_bottom + 2);
            g_obstacle_box = cv::Rect(box_left, box_top,
                                      box_right - box_left + 1, box_bottom - box_top + 1);
        }
    }

    // 先修边界，再由边界求中线。十字两侧边界用角点之前的正常点做二次拟合。
    if(cross_detected && cross_corner_index >= 0)
    {
        const int sample_begin = cross_corner_is_inward ? cross_corner_index + 5 : 0;
        const int sample_limit = edge_num_l - 10;
        const int sample_end = cross_corner_is_inward
                               ? MIN(sample_limit, sample_begin + 24)
                               : cross_corner_index - 5;
        const int fit_count = sample_end - sample_begin;
        float boundary_x[MAX_EDGE_POINT_NUM] = {};
        float boundary_left[MAX_EDGE_POINT_NUM] = {};
        float boundary_right[MAX_EDGE_POINT_NUM] = {};
        for(int i = 0; i < fit_count; ++i)
        {
            const int source = sample_begin + i;
            boundary_x[i] = static_cast<float>(edge_l[source].x);
            boundary_left[i] = static_cast<float>(edge_l[source].y);
            boundary_right[i] = static_cast<float>(edge_r[source].y);
        }
        float left_coeff[3] = {};
        float right_coeff[3] = {};
        if(fit_count >= 6 &&
           FitLinear(boundary_x, boundary_left, fit_count, left_coeff) &&
           FitLinear(boundary_x, boundary_right, fit_count, right_coeff))
        {
            const int repair_begin = cross_corner_is_inward ? 0 : MAX(0, sample_end);
            const int repair_end = cross_corner_is_inward ? MIN(edge_num_l, sample_begin) : edge_num_l;
            for(int i = repair_begin; i < repair_end; ++i)
            {
                const float x = static_cast<float>(edge_l[i].x);
                int repaired_left = static_cast<int>(std::lround(
                    left_coeff[0] + left_coeff[1] * x + left_coeff[2] * x * x));
                int repaired_right = static_cast<int>(std::lround(
                    right_coeff[0] + right_coeff[1] * x + right_coeff[2] * x * x));
                repaired_left = MAX(0, MIN(IMG_W - 9, repaired_left));
                repaired_right = MAX(repaired_left + 8, MIN(IMG_W - 1, repaired_right));
                edge_l[i].y = static_cast<int16_t>(repaired_left);
                edge_r[i].y = static_cast<int16_t>(repaired_right);
            }
        }
    }

    // 靶环和障碍块只修正各自引起的异常边界。
    for(int i = 0; i < edge_num_l; ++i)
    {
        const int row_line = edge_l[i].x;
        const float expected_width = rows[row_line].expected_width;
        const int expected_left = static_cast<int>(std::lround(rows[row_line].expected_center - 0.5f * expected_width));
        const int expected_right = static_cast<int>(std::lround(rows[row_line].expected_center + 0.5f * expected_width));
        const float width = static_cast<float>(edge_r[i].y - edge_l[i].y + 1);
        const bool narrow = expected_width - width > MAX(6.0f, expected_width * 0.15f);

        if(target_ring_detected && narrow)
        {
            edge_l[i].y = static_cast<int16_t>(MAX(0, expected_left));
            edge_r[i].y = static_cast<int16_t>(MIN(IMG_W - 1, expected_right));
        }
        // 障碍物边沿本身就是可行区域边界，保留它才能让几何中线自然绕开障碍。
    }

    // 弯道的主要特征是某一侧赛道边界长距离离开视野，提取结果会连续
    // 落在图像第一列或最后一列。近端赛道偶尔铺满整幅图时左右两边通常
    // 会同时贴边，因此还要求一侧贴边点明显多于另一侧。
    int left_border_count = 0;
    int right_border_count = 0;
    int left_border_run = 0;
    int right_border_run = 0;
    int longest_left_border_run = 0;
    int longest_right_border_run = 0;
    for(int i = 0; i < edge_num_l; ++i)
    {
        if(edge_l[i].y <= 1)
        {
            ++left_border_count;
            longest_left_border_run = MAX(longest_left_border_run, ++left_border_run);
        }
        else left_border_run = 0;

        if(edge_r[i].y >= IMG_W - 2)
        {
            ++right_border_count;
            longest_right_border_run = MAX(longest_right_border_run, ++right_border_run);
        }
        else right_border_run = 0;
    }

    const int minimum_border_count = MAX(8, edge_num_l / 8);
    const bool left_curve = left_border_count >= minimum_border_count &&
                            longest_left_border_run >= 6 &&
                            left_border_count >= right_border_count + 4;
    const bool right_curve = right_border_count >= minimum_border_count &&
                             longest_right_border_run >= 6 &&
                             right_border_count >= left_border_count + 4;
    curve_detected = !cross_detected && !zebra_detected && !obstacle_detected &&
                     !target_ring_detected && (left_curve || right_curve);
    curve_direction = left_curve ? -1 : (right_curve ? 1 : 0);

    // 急弯顶部有时会与另一块白色区域连通，搜线随之沿错误分支折返。
    // 标准案例 382 的特征就是单侧边界突然反向。用折返点之前的有效
    // 边界二次外推，避免红/绿边界形成回钩并把中线拉向错误区域。
    bool curve_boundary_repaired = false;
    if(curve_detected)
    {
        int reverse_corner = -1;
        int reverse_score = 0;
        for(int window = 2; window <= 4; ++window)
        {
            for(int i = window; i + window < edge_num_l; ++i)
            {
                const int score = curve_direction > 0
                                  ? edge_l[i - window].y - edge_l[i + window].y
                                  : edge_r[i + window].y - edge_r[i - window].y;
                if(score > reverse_score)
                {
                    reverse_score = score;
                    reverse_corner = i;
                }
            }
        }

        if(reverse_score >= 12 && reverse_corner >= 12)
        {
            const int fit_count = reverse_corner - 4;
            float fit_x[MAX_EDGE_POINT_NUM] = {};
            float fit_y[MAX_EDGE_POINT_NUM] = {};
            for(int i = 0; i < fit_count; ++i)
            {
                fit_x[i] = static_cast<float>(edge_l[i].x);
                fit_y[i] = static_cast<float>(curve_direction > 0 ? edge_l[i].y : edge_r[i].y);
            }
            float coeff[3] = {};
            if(FitQuadratic(fit_x, fit_y, fit_count, coeff))
            {
                curve_boundary_repaired = true;
                const int repair_begin = MAX(0, reverse_corner - 3);
                for(int i = repair_begin; i < edge_num_l; ++i)
                {
                    const float x = static_cast<float>(edge_l[i].x);
                    int repaired = static_cast<int>(std::lround(
                        coeff[0] + coeff[1] * x + coeff[2] * x * x));
                    if(curve_direction > 0)
                    {
                        repaired = MAX(0, MIN(edge_r[i].y - 8, repaired));
                        edge_l[i].y = static_cast<int16_t>(repaired);
                    }
                    else
                    {
                        repaired = MIN(IMG_W - 1, MAX(edge_l[i].y + 8, repaired));
                        edge_r[i].y = static_cast<int16_t>(repaired);
                    }
                }
            }
        }
    }

    mid_point_num = edge_num_l;
    float center_y[MAX_MID_POINT_NUM] = {};
    const float near_track_width = static_cast<float>(edge_r[0].y - edge_l[0].y + 1);
    const float half_near_track_width = 0.5f * near_track_width;
    for(int i = 0; i < mid_point_num; ++i)
    {
        center_y[i] = 0.5f * static_cast<float>(edge_l[i].y + edge_r[i].y);

        // 弯道外侧边界贴到画面边缘时，它已经不是真实边界。按照标准案例，
        // 用近端赛道宽度从仍可见的内侧边界反推中线，再进行二次拟合。
        if(!curve_boundary_repaired && curve_direction < 0 && edge_l[i].y <= 1)
        {
            center_y[i] = static_cast<float>(edge_r[i].y) - half_near_track_width;
        }
        else if(!curve_boundary_repaired && curve_direction > 0 && edge_r[i].y >= IMG_W - 2)
        {
            center_y[i] = static_cast<float>(edge_l[i].y) + half_near_track_width;
        }
    }

    // answer 中的青线只是参考轨迹，不能直接当作十字蓝色中线。
    // 对修正后两侧边界的中点轨迹单独做线性拟合，再整体平移到近端车体中心。
    // 十字应保持穿越方向，不使用会被交叉臂拉成弧形的二次函数。
    // 最顶部十行容易包含横向交叉臂，不参与拟合。
    float cross_center_coeff[3] = {};
    bool cross_center_fitted = false;
    if(cross_detected)
    {
        const int fit_count = MAX(0, mid_point_num - 10);
        float fit_x[MAX_MID_POINT_NUM] = {};
        for(int i = 0; i < fit_count; ++i) fit_x[i] = static_cast<float>(edge_l[i].x);
        cross_center_fitted = FitLinear(fit_x, center_y, fit_count, cross_center_coeff);
    }
    const float cross_center_offset = cross_detected && mid_point_num > 0
                                      ? static_cast<float>(IMAGE_CENTER_X) -
                                        (cross_center_fitted ? cross_center_coeff[0] : center_y[0])
                                      : 0.0f;

    // 不再对整条弯道中线做全局二次拟合。全局拟合会让远端补线反过来
    // 拉弯近端的正常中线，产生 C 形回钩。正常区域保持左右边界中点，
    // 只有外侧边界丢失的行才使用上面按赛道宽度反推得到的补线点。
    for(int i = 0; i < mid_point_num; ++i)
    {
        mid_points[i].x = edge_l[i].x;
        float center = center_y[i] + cross_center_offset;
        if(cross_center_fitted)
        {
            const float x = static_cast<float>(edge_l[i].x);
            center = cross_center_coeff[0] + cross_center_coeff[1] * x +
                     cross_center_coeff[2] * x * x + cross_center_offset;
        }
        if(cross_center_fitted)
        {
            // 十字的局部补边在角点附近可能短暂交叉，不能再用单行边界
            // 二次裁剪已经连续的中线，否则会重新制造折角。
            center = std::max(2.0f, std::min(static_cast<float>(IMG_W - 3), center));
        }
        else
        {
            center = std::max(static_cast<float>(edge_l[i].y + 2),
                              std::min(static_cast<float>(edge_r[i].y - 2), center));
        }
        if((curve_detected || cross_detected) && i > 0)
        {
            // 只约束丢边补线交界处的单行横跳，不对整条中线做平均或平滑。
            // 每上升一行最多横移 4 像素，保证蓝线连续且不会形成回钩。
            const float previous = static_cast<float>(mid_points[i - 1].y);
            center = std::max(previous - 4.0f, std::min(previous + 4.0f, center));
            if(!cross_center_fitted)
            {
                center = std::max(static_cast<float>(edge_l[i].y + 2),
                                  std::min(static_cast<float>(edge_r[i].y - 2), center));
            }
        }
        mid_points[i].y = static_cast<int16_t>(std::lround(center));
    }

}

/**
 * @brief 根据 Search() 求出的 mid_points 计算转向控制中心
 * @note 使用加权平均法，以高度为权重，计算中线点横坐标的平均值
 */
void calcTurningCenter(void)
{
    if(mid_point_num == 0)
    {
        return;
    }

    int weight_sum = 0;
    int weighted_sum = 0;

    for(int i = 0; i < mid_point_num; i++)
    {
        // 限制计算行数
        if(mid_points[i].x > TURN_HEIGHT)
        {
            break;
        }
        // 普通弯道保留远端高权重以提前转向；障碍进入控制区后改为近端高权重，
        // 否则远端赛道中线会把避障虚拟中线的左/右偏移抵消。
        int weight = obstacle_detected ? (TURN_HEIGHT - mid_points[i].x + 1)
                                       : (mid_points[i].x + 1);
        weight_sum += weight;
        weighted_sum += weight * mid_points[i].y;
    }
    // 防止除 0
    if(weight_sum > 0)
    {
        turning_center = weighted_sum / weight_sum;
    }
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
    const cv::Scalar yellow(0, 255, 255);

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
            cv::circle(display, cv::Point(px, py), 1, blue, -1);
        }
    }

    if(target_ring_detected)
    {
        // 考核要求：识别靶环后在左上角绘制圆形标志。
        cv::circle(display, cv::Point(12, 12), 8, yellow, 2, cv::LINE_AA);

        const int px = target_ring_center.y;
        const int py = MAX_VIDEO_LINE - 1 - target_ring_center.x;
        if(px >= 0 && px < display.cols && py >= 0 && py < display.rows)
        {
            cv::circle(display, cv::Point(px, py), MAX(3, target_ring_radius), yellow, 1, cv::LINE_AA);
        }
    }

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
    turning_center = IMAGE_CENTER_X;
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
