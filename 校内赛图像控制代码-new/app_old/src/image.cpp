#include "image.h"
#include <string.h>
#include <opencv2/imgproc.hpp>
#include "board_config.h"
#include "camera_driver.h"
#include <math.h>
#include <iostream>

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

// 为了代码简短的重命名宏定义
#define IMG g_VideoImageData        // 灰度图像数组
#define IMG_H MAX_VIDEO_LINE         // 图像高度
#define IMG_W MAX_VIDEO_POINT         // 图像宽度
#define MAX_WB_NUM MAX_WHITE_BLOCK_NUM     // 每行最大白块数量
#define TURN_HEIGHT TURNING_CALC_HEIGHT     // 转向中心计算高度
#define WB_MERGE_GAP_MAX 3   // 允许合并的最大白块缝隙(像素)：用来跨过靶环的细黑线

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
#define RING_MAX_RES      3.0f  // 圆拟合允许的最大残差(像素)
#define RING_MAX_RES2     3.0f  // 二维圆拟合允许的最大残差(像素)：专门用来排除斑马线的平行黑条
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
    for(int row = 0; row < IMG_H; row++)
    {
        int prev_start = -1;   // 本行上一个“细黑段”的起点
        int prev_end   = -1;   // 本行上一个“细黑段”的终点
        int col = 0;

        while(col < IMG_W)
        {
            if(IS_WHITE(row, col))
            {
                col++;
                continue;
            }

            int start = col;
            while(col < IMG_W && !IS_WHITE(row, col)) col++;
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
    /* 
    运行到 Search() 时，新一帧图像已经被拷贝到 img 中。
    我们使用联通白块法逐行向上搜索。
    */
    variable_init();
    int line = 0;   // 当前搜索行

    //记录每一行的白块数量，用于后续判定斑马线区域并精准拉线
    uint8_t row_wb_num[MAX_VIDEO_LINE] = {0};
    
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

        //row_wb_num[line] = white_block_num; //把这一行的白块数量记下来

        /* 【新增】窄缝合并：
           靶环的黑圈很细，会把一整条白色路面切成 3 段（左路面 / 环内 / 右路面），
           不合并的话，"取最宽白块当地基"就只能取到其中一段，右边界会贴到圆环的
           左弧线上，整条中线被拉向一边。这里把缝隙 <= WB_MERGE_GAP_MAX 的两段合并。
           斑马线的黑条比这个阈值宽得多，不会被误合并。*/
        int raw_wb_num = white_block_num; // 合并前的白块数（斑马线判定仍然用它）
        if(white_block_num > 1)
        {
            int merged_num = 1;
            for(int i = 1; i < white_block_num; i++)
            {
                if(wb_start[i] - wb_end[merged_num - 1] - 1 <= WB_MERGE_GAP_MAX)
                {
                    wb_end[merged_num - 1] = wb_end[i]; // 缝隙很窄，视作同一段
                }
                else
                {
                    wb_start[merged_num] = wb_start[i];
                    wb_end[merged_num] = wb_end[i];
                    merged_num++;
                }
            }
            white_block_num = merged_num;
        }

        // 注意：斑马线统计用合并前的段数
        row_wb_num[line] = raw_wb_num;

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
            // 【核心修正：斑马线地基特判】
            if (white_block_num >= 4) 
            {
                // 如果底线被切碎（压到斑马线），直接霸道地取最左和最右两端作为地基
                edge_l[0].x = line;
                edge_l[0].y = wb_start[0];
                edge_num_l = 1;

                edge_r[0].x = line;
                edge_r[0].y = wb_end[white_block_num - 1];
                edge_num_r = 1;
            } 
            else 
            {
                // 正常路面，依然找最宽的白块作为地基，过滤噪点
                int wb_width = wb_end[0] - wb_start[0]; 
                for(int i = 1; i < white_block_num; i++)
                {
                    int temp = wb_end[i] - wb_start[i]; 
                    if(temp > wb_width)
                    {
                        wb_width = temp;
                        base_block = i;
                    }
                }

                edge_l[0].x = line;
                edge_l[0].y = wb_start[base_block];
                edge_num_l = 1;

                edge_r[0].x = line;
                edge_r[0].y = wb_end[base_block];
                edge_num_r = 1;
            }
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
            // 情况一：只有一个重叠白块，那这一行的边沿就用它
            if(cover_num == 1)
            {
                edge_l[edge_num_l].x = line;
                edge_l[edge_num_l].y = wb_start[cover_wb[0]];
                edge_num_l++;
                edge_r[edge_num_r].x = line;
                edge_r[edge_num_r].y = wb_end[cover_wb[0]];
                edge_num_r++;
            }
            // 情况二：没有重叠白块，说明已经找到头了，结束搜线
            else if(cover_num == 0)
            {
                break;
            }
            // 情况三：有多段重叠白块，需要取舍
            else
            {
                // TODO: 请自己实现一套取舍逻辑，此处仅简单取第一段重叠白块
                int last_left_y = edge_l[edge_num_l - 1].y;
                int last_right_y = edge_r[edge_num_r - 1].y;

                int best_left_idx = cover_wb[0];
                int min_left_dist = 10000;

                int best_right_idx = cover_wb[0];
                int min_right_dist = 10000;

                for (int i = 0; i < cover_num; i++) {
                    int wb_index = cover_wb[i];
                    
                    // 独立寻找离上一行左边沿最近的白块起点
                    int left_dist = abs(wb_start[wb_index] - last_left_y);
                    if (left_dist < min_left_dist) {
                        min_left_dist = left_dist;
                        best_left_idx = wb_index;
                    }

                    // 独立寻找离上一行右边沿最近的白块终点
                    int right_dist = abs(wb_end[wb_index] - last_right_y);
                    if (right_dist < min_right_dist) {
                        min_right_dist = right_dist;
                        best_right_idx = wb_index;
                    }
                }

                edge_l[edge_num_l].x = line;
                edge_l[edge_num_l].y = wb_start[best_left_idx];
                edge_num_l++;

                edge_r[edge_num_r].x = line;
                edge_r[edge_num_r].y = wb_end[best_right_idx];
                edge_num_r++;
            }
        }
    }
    
    // TODO: 斑马线识别
    // 提示: 白块段数
    // 斑马线识别与拉线处理
    bool is_zebra_crossing = false; 
    int check_start_line = 5;
    int check_end_line = 20;
    int required_zebra_lines = 3; 
    int zebra_line_count = 0;     

    // 直接查咱们刚才建的 row_wb_num 数组
    for (int check_line = check_start_line; check_line <= check_end_line && check_line < IMG_H; check_line++) 
    {
        if (row_wb_num[check_line] >= 5) 
        {
            zebra_line_count++;
        }
    }

    if (zebra_line_count >= required_zebra_lines) 
    {
        is_zebra_crossing = true;
        std::cout << ">>> 触发斑马线识别! 准备执行拉线抹平" << std::endl;
        
        // 斑马线强制直线覆盖
        int start_idx = -1;
        int end_idx = -1;
        
        // 找斑马线的起止点
        for (int i = 0; i < edge_num_l; i++) {
            if (row_wb_num[edge_l[i].x] >= 4) {
                start_idx = i;
                break;
            }
        }
        
        if (start_idx != -1) {
            end_idx = start_idx;
            for (int i = start_idx; i < edge_num_l; i++) {
                if (row_wb_num[edge_l[i].x] >= 4) {
                    end_idx = i;
                }
            }
            
            start_idx = MAX(0, start_idx - 2);
            end_idx = MIN(edge_num_l - 1, end_idx + 2);
            
            if (end_idx > start_idx) {
                // 左侧拉直
                ImagePoint left_start = edge_l[start_idx];
                ImagePoint left_end = edge_l[end_idx];
                float left_k = 0.0f;
                if (left_end.x != left_start.x) {
                    left_k = (float)(left_end.y - left_start.y) / (left_end.x - left_start.x);
                }
                for (int i = start_idx + 1; i < end_idx; i++) {
                    edge_l[i].y = left_start.y + (int)(left_k * (edge_l[i].x - left_start.x));
                }

                // 右侧拉直
                ImagePoint right_start = edge_r[start_idx];
                ImagePoint right_end = edge_r[end_idx];
                float right_k = 0.0f;
                if (right_end.x != right_start.x) {
                    right_k = (float)(right_end.y - right_start.y) / (right_end.x - right_start.x);
                }
                for (int i = start_idx + 1; i < end_idx; i++) {
                    edge_r[i].y = right_start.y + (int)(right_k * (edge_r[i].x - right_start.x));
                }
            }
        }
    }

    // TODO: 十字路口识别及处理
    // 提示: 将边沿横坐标跳变大的点当作十字路口拐点，通过拐点来判定、处理十字路口
    int left_inflection_row = -1;  // 左侧拐点所在数组的索引
    int right_inflection_row = -1; // 右侧拐点所在数组的索引
    int jump_threshold = 10;       // 跳变阈值(像素)，即向两边突然裂开的程度

    // 1. 寻找左侧拐点（从下往上扫）
    for (int i = 1; i < edge_num_l - 1; i++) {
        // 如果当前行的边沿，比上一行突然向左(横坐标变小)跳变了很多
        if (edge_l[i - 1].y - edge_l[i].y > jump_threshold) {
            left_inflection_row = i - 1; // 记录跳变前的那点为拐点
            break;
        }
    }

    // 2. 寻找右侧拐点
    for (int i = 1; i < edge_num_r - 1; i++) {
        // 如果当前行的边沿，比上一行突然向右(横坐标变大)跳变了很多
        if (edge_r[i].y - edge_r[i - 1].y > jump_threshold) {
            right_inflection_row = i - 1;
            break;
        }
    }

    /* ================= 十字路口：贴到图像边界/整行白区域的边沿补线 =================
       思路：只在“边沿被顶到图像边界”的行上补线，其余行（弯道/障碍块/斑马线/靶环）一律不碰。
       为什么会出现需要补线的情况：过路口时赛道两侧的边沿会同时跑到图像外面（x=0 / x=IMG_W-1），
       这时边沿被硬钳在图像边界上，路面前方就“看不见”了，中线跟着被拽歪、弯道口还会突然拐一个直角。
       怎么补：
       1) 标出“被顶到图像边界”的行：左边沿 y<=1 或 右边沿 y>=IMG_W-2；连续 >=3 行才算一段。
          并且这一段里至少一半的行是「整行白」（左右边沿同时贴边）——只有路口会这样，
          障碍块的白块是有边界的，弯道/斑马线/靶环都不会出现这种整行白。
       2) 对每一段：用段外最近的若干行“看得见”的边沿点（左 y>=3，右 y<=IMG_W-4）做最小二乘直线，
          再把直线延长到段内各行；两边都有就各补各的，只有一边就只补那一边；
          斜率太野（|k|>3）就放弃、不改动，宁可不动也不要补歪。
       3) 中线：段内的中线不能再用（贴边的/补出来的）边沿去算，否则路口中线会出现一个「横折」。
          改成取段外最近若干行“可靠”中线（左右边沿都在图像内）的平均值，段内统一用这个值，
          这样中线是直的、连续的，和官方样例一致。 */
    int jw_keep_mid[MAX_EDGE_POINT_NUM];   // 补线区段内中线要用的取值
    for(int t = 0; t < MAX_EDGE_POINT_NUM; t++) jw_keep_mid[t] = -1;
    {
        const int   JW_RUN_MIN = 3;      // 连续多少行才当成一段
        const int   JW_FIT_N   = 8;      // 取段外最近多少行做拟合/取中线
        const int   JW_FIT_MIN = 3;      // 至少要有几行才能拟合
        const int   JW_NEAR_MAX= 12;     // 取参考行时最多往两边找多少行，避免取到很远的地方
        const float JW_K_MAX   = 3.0f;   // 斜率上限，太野就不补

        for(int side = 0; side < 2; side++)
        {
            ImagePoint *e   = (side == 0) ? edge_l : edge_r;
            const int   num = (side == 0) ? edge_num_l : edge_num_r;

            for(int i = 0; i < num; )
            {
                // 找一段“贴到图像边界”的行
                if(!((side == 0) ? (e[i].y <= 1) : (e[i].y >= IMG_W - 2))) { i++; continue; }
                int a = i;
                while(i < num && ((side == 0) ? (e[i].y <= 1) : (e[i].y >= IMG_W - 2))) i++;
                int b = i - 1;
                if(b - a + 1 < JW_RUN_MIN) continue;
                if(b >= MAX_EDGE_POINT_NUM || b >= edge_num_l || b >= edge_num_r) continue;

                // 段内至少一半的行是「整行白」才当路口处理（otherwise 不动）
                int white_cnt = 0;
                for(int t = a; t <= b; t++)
                    if(edge_l[t].y <= 1 && edge_r[t].y >= IMG_W - 2) white_cnt++;
                if(white_cnt < JW_RUN_MIN || white_cnt * 2 < (b - a + 1)) continue;

                // ---- 中线：取段外最近的“可靠”行的中线平均值 ----
                {
                    int sum = 0, cnt = 0;
                    for(int t = a - 1; t >= 0 && t >= a - JW_NEAR_MAX && cnt < JW_FIT_N; t--)  // 先看靠近车的一侧
                        if(edge_l[t].y >= 2 && edge_r[t].y <= IMG_W - 3)
                            { sum += (edge_l[t].y + edge_r[t].y) / 2; cnt++; }
                    if(cnt < JW_FIT_MIN)                                                       // 不够再看远处一侧
                    {
                        sum = 0; cnt = 0;
                        for(int t = b + 1; t < edge_num_l && t < edge_num_r && t <= b + JW_NEAR_MAX && cnt < JW_FIT_N; t++)
                            if(edge_l[t].y >= 2 && edge_r[t].y <= IMG_W - 3)
                                { sum += (edge_l[t].y + edge_r[t].y) / 2; cnt++; }
                    }
                    if(cnt >= JW_FIT_MIN)
                        for(int t = a; t <= b; t++) jw_keep_mid[t] = sum / cnt;
                }

                // ---- 边沿：用段外“看得见”的点拟合直线，再延长到段内 ----
                for(int s = 0; s < 2; s++)
                {
                    ImagePoint *f   = (s == 0) ? edge_l : edge_r;
                    int         fn  = (s == 0) ? edge_num_l : edge_num_r;
                    int lx[JW_FIT_N], ly[JW_FIT_N], ln = 0;   // 靠近车的一侧
                    int ux[JW_FIT_N], uy[JW_FIT_N], un = 0;   // 远处的一侧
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
                        // 两边都看得见：各取最近 3 点的中位数，连成一条直线（抗单点跳变）
                        int m1[JW_FIT_N], m2[JW_FIT_N];
                        int n1 = (ln < 3) ? ln : 3, n2 = (un < 3) ? un : 3;
                        for(int t = 0; t < n1; t++) m1[t] = ly[t];
                        for(int t = 0; t < n2; t++) m2[t] = uy[t];
                        for(int p = 0; p < n1; p++)
                            for(int q = p + 1; q < n1; q++)
                                if(m1[p] > m1[q]) { int tm = m1[p]; m1[p] = m1[q]; m1[q] = tm; }
                        for(int p = 0; p < n2; p++)
                            for(int q = p + 1; q < n2; q++)
                                if(m2[p] > m2[q]) { int tm = m2[p]; m2[p] = m2[q]; m2[q] = tm; }
                        float y1 = (n1 % 2) ? (float)m1[n1 / 2] : 0.5f * (float)(m1[n1 / 2 - 1] + m1[n1 / 2]);
                        float y2 = (n2 % 2) ? (float)m2[n2 / 2] : 0.5f * (float)(m2[n2 / 2 - 1] + m2[n2 / 2]);
                        if(ux[0] != lx[0])
                        {
                            k  = (y2 - y1) / (float)(ux[0] - lx[0]);
                            y0 = y1 - k * (float)lx[0];
                            ok = true;
                        }
                    }
                    else if(ln >= JW_FIT_MIN || un >= JW_FIT_MIN)
                    {
                        // 只有一侧：去掉偏离中位数太远的点后做最小二乘，再延长
                        int   n  = (ln >= JW_FIT_MIN) ? ln : un;
                        int  *px = (ln >= JW_FIT_MIN) ? lx : ux;
                        int  *py = (ln >= JW_FIT_MIN) ? ly : uy;
                        int   srt[JW_FIT_N];
                        for(int t = 0; t < n; t++) srt[t] = py[t];
                        for(int p = 0; p < n; p++)
                            for(int q = p + 1; q < n; q++)
                                if(srt[p] > srt[q]) { int tm = srt[p]; srt[p] = srt[q]; srt[q] = tm; }
                        float med = (n % 2) ? (float)srt[n / 2] : 0.5f * (float)(srt[n / 2 - 1] + srt[n / 2]);
                        float sx = 0, sy = 0, sxx = 0, sxy = 0; int cnt = 0;
                        for(int t = 0; t < n; t++)
                        {
                            if(py[t] > med + 8 || py[t] < med - 8) continue;
                            float X = (float)px[t], Y = (float)py[t];
                            sx += X; sy += Y; sxx += X * X; sxy += X * Y; cnt++;
                        }
                        if(cnt >= JW_FIT_MIN)
                        {
                            float den = (float)cnt * sxx - sx * sx;
                            if(den != 0.0f)
                            {
                                k  = ((float)cnt * sxy - sx * sy) / den;
                                y0 = (sy - k * sx) / (float)cnt;
                                ok = true;
                            }
                        }
                    }
                    if(!ok) continue;
                    if(k > JW_K_MAX || k < -JW_K_MAX) continue;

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
    }

    // 3. 判定正入十字并执行拉线覆盖
    // 只有当左右两边同时找到明显的向外突变的拐点，才确认是十字路口
    if (left_inflection_row != -1 && right_inflection_row != -1) {

        /* 补线策略（按老师的第二条）：不连“边界最远点”。
           十字后面一般跟的是弯道，画面“最远点”不在十字正前方，会被后面的弯道带偏。
           改成：用下角点靠车这一侧几行拟合出一条直线的斜率，从下角点往上延长边界。 */
        const int JW_SLOPE_N = 6;   // 取靠车这一侧几行来拟合斜率

        for (int side = 0; side < 2; side++)
        {
            ImagePoint *e   = (side == 0) ? edge_l : edge_r;
            const int   num = (side == 0) ? edge_num_l : edge_num_r;
            const int   i0  = (side == 0) ? left_inflection_row : right_inflection_row;
            if (i0 < 0 || i0 >= num - 1) continue;

            // 取下角点以及靠车这一侧的几行
            int px[JW_SLOPE_N], py[JW_SLOPE_N], n = 0;
            for (int i = i0; i >= 0 && n < JW_SLOPE_N; i--) { px[n] = e[i].x; py[n] = e[i].y; n++; }
            if (n < 3) continue;

            // 最小二乘拟合直线
            float sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
            for (int t = 0; t < n; t++)
            {
                float X = (float)px[t], Y = (float)py[t];
                sx += X; sy += Y; sxx += X * X; sxy += X * Y;
            }
            float den = (float)n * sxx - sx * sx;
            if (den == 0.0f) continue;
            float k  = ((float)n * sxy - sx * sy) / den;
            float y0 = (sy - k * sx) / (float)n;
            if (k > 3.0f || k < -3.0f) continue;                   // 斜率太野就宁可不动

            // 从下角点往上延长
            for (int i = i0 + 1; i < num; i++)
            {
                int ny = (int)(k * (float)e[i].x + y0 + 0.5f);
                if (ny < 0) ny = 0;
                if (ny > IMG_W - 1) ny = IMG_W - 1;
                e[i].y = (int16_t)ny;
            }
        }
    }

        
     

    
    // 赛道中线计算
    // TODO: 请自行实现弯道优化等更优算法，此处仅简单取左右边沿中点

    mid_point_num = edge_num_l;
    //第一次计算原始中心点
    for(int i = 0; i < mid_point_num; i++)
    {
        mid_points[i].x = edge_l[i].x;
        mid_points[i].y = (edge_l[i].y + edge_r[i].y) / 2;
        // 【新增】路口“整行白”那几行的边沿是补出来的，中线仍旧用补线前的取值
        if(jw_keep_mid[i] >= 0) mid_points[i].y = jw_keep_mid[i];
    }

    // 2. 第二遍：滑动平均滤波 (平滑中线)
    // 设定滤波窗口大小 (奇数比较好，比如 5 或者 7，太大会导致转弯迟钝，太小滤不掉噪点)
    int window_size = 5; 
    int half_window = window_size / 2;

    // 创建一个临时数组来存平滑后的 y 坐标，避免在计算时污染后续数据
    int smoothed_y[MAX_MID_POINT_NUM] = {0};

    for(int i = 0; i < mid_point_num; i++)
    {
        int sum_y = 0;
        int count = 0;

        // 在当前点的上下 half_window 范围内取点
        for(int j = i - half_window; j <= i + half_window; j++)
        {
            // 防止越界：只计算真正存在的中线点
            if (j >= 0 && j < mid_point_num)
            {
                sum_y += mid_points[j].y;
                count++;
            }
        }

        // 求平均值存入临时数组
        if (count > 0)
        {
            smoothed_y[i] = sum_y / count;
        }
    }

    // 3. 把平滑后的 y 坐标更新回 mid_points 数组
    for(int i = 0; i < mid_point_num; i++)
    {
        mid_points[i].y = smoothed_y[i];
    }
    
    TargetRing_Detect();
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
        // 以高度为权重，加一是为了在只有一个点时仍能求出有效转向中心
        int weight = mid_points[i].x + 1;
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

        // 绘制识别到的靶环（黄色圆圈 + 圆心）
    if(target_ring_found)
    {
        const cv::Scalar yellow(0, 255, 255);
        const int px = target_ring_center.y;
        const int py = MAX_VIDEO_LINE - 1 - target_ring_center.x;

        cv::circle(display, cv::Point(px, py), target_ring_radius, yellow, 1);
        cv::circle(display, cv::Point(px, py), 1, yellow, -1);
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

    // 【新增这一行】将裁剪出的 120x73 中心视野等比例放大回 160x97
    cv::resize(g_gray_frame, g_gray_frame, cv::Size(MAX_VIDEO_POINT, MAX_VIDEO_LINE));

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