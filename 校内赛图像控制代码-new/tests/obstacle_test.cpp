#include "image.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static void Road() {
    std::memset(g_VideoImageData,0,sizeof(g_VideoImageData));
    for(int r=0;r<97;++r) for(int c=20;c<=139;++c) g_VideoImageData[r][c]=255;
    binary_threshold=127;Crossing_Reset();Obstacle_Reset();
}
static void Block(int left,int right,int near,int far) {
    for(int r=near;r<=far;++r) for(int c=left;c<=right;++c) g_VideoImageData[r][c]=0;
}
static void Frame() {Search();calcTurningCenter();}
static void AssertWhite() {
    for(int i=0;i<mid_point_num;++i) CHECK(g_VideoImageData[mid_points[i].x][mid_points[i].y]>binary_threshold);
}
int main() {
    Road();Block(35,62,25,43);Frame();CHECK(!Image_GetObstacleStatus().active);
    Frame();auto right=Image_GetObstacleStatus();CHECK(right.active && right.side==1 && !right.blocked);
    CHECK(turning_center>80 && right.repaired_rows>0);AssertWhite();CHECK(!Image_GetCrossingStatus().active);
    Road();Block(96,125,25,43);Frame();Frame();auto left=Image_GetObstacleStatus();
    CHECK(left.active && left.side==-1 && turning_center<80);AssertWhite();
    Road();Block(50,110,25,44);Frame();Frame();CHECK(Image_GetObstacleStatus().blocked);
    Road(); // 空心圆环不能被当成实心障碍。
    for(int r=20;r<=42;++r) for(int c=65;c<=87;++c) {
        int d=(r-31)*(r-31)+(c-76)*(c-76);if(d>=70 && d<=120) g_VideoImageData[r][c]=0;
    }
    Frame();Frame();CHECK(!Image_GetObstacleStatus().active);
    Road(); // 斑马线不能触发障碍绕行。
    for(int c=32;c<130;c+=16) Block(c,c+6,15,35);
    Frame();Frame();CHECK(!Image_GetObstacleStatus().active);
    Road();Frame();Frame();CHECK(!Image_GetObstacleStatus().active);AssertWhite();
    std::puts("PASS: real image pipeline avoids left/right blocks and excludes rings, zebra and plain road");
}
