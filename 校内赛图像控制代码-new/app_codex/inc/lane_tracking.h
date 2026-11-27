#ifndef APP_LANE_TRACKING_H
#define APP_LANE_TRACKING_H

#include <stdint.h>

// 与车端 ROI 保持一致；本模块不依赖 OpenCV，可在电脑上直接回放。
#define LANE_IMAGE_WIDTH       160
#define LANE_IMAGE_HEIGHT      97
#define LANE_SEARCH_START_ROW  6
#define LANE_CONTROL_END_ROW   50
#define LANE_MIN_CONFIDENCE    55

enum LanePointSource {
    LANE_POINT_NONE = 0,
    LANE_POINT_OBSERVED,
    LANE_POINT_MERGED,
    LANE_POINT_SINGLE_EDGE,
    LANE_POINT_ZEBRA,
    LANE_POINT_CROSS,
    LANE_POINT_PREDICTED
};

struct LaneRowResult {
    int16_t left;
    int16_t right;
    uint8_t confidence;
    uint8_t source;
};

struct LaneTrackingResult {
    LaneRowResult rows[LANE_IMAGE_HEIGHT];
    int turning_center;
    int confidence;  // 0～100，持续低可信时由控制线程停车
    int valid;
    int zebra;
    int cross;
};

void LaneTracking_Reset(void);
void LaneTracking_Process(
    const uint8_t image[LANE_IMAGE_HEIGHT][LANE_IMAGE_WIDTH],
    uint8_t threshold, LaneTrackingResult *result);

#endif
