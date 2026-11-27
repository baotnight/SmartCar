#ifndef APP_OBSTACLE_H
#define APP_OBSTACLE_H
#include <stdint.h>
struct ObstacleStatus {
    bool candidate=false,active=false,blocked=false;
    int side=0; // -1从左侧通过，+1从右侧通过。
    int left=0,right=0,near_row=0,far_row=0;
    int repaired_rows=0;
};
void Obstacle_Reset();
ObstacleStatus Obstacle_Update(const uint8_t image[97][160],uint8_t threshold,
                               int *left,int *right,int count);
#endif
