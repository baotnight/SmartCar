#ifndef APP_CROSSING_H
#define APP_CROSSING_H
#include <stdint.h>

struct CrossingStatus {
    bool candidate = false, active = false;
    int start_row = -1, end_row = -1, repaired_rows = 0;
};
void Crossing_Reset();
// 行0在图像底部；输入边界必须来自同一白块。只修复受入口/出口约束的局部白区。
CrossingStatus Crossing_Repair(const uint8_t image[97][160], uint8_t threshold,
                               int *left, int *right, int count);
#endif
