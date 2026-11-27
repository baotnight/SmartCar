#include "crossing.h"
#include "image.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#define CHECK(c) do {if(!(c)){std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#c);std::exit(1);}}while(0)
static uint8_t pixels[97][160];
static int left[97],right[97];
static void Paint() {
    std::memset(pixels,0,sizeof(pixels));
    for(int row=0;row<97;++row) for(int col=left[row];col<=right[row];++col) pixels[row][col]=220;
}
static void Road() {for(int row=0;row<97;++row){left[row]=40;right[row]=120;}Paint();}
static void Open() {Road();for(int row=25;row<=40;++row){left[row]=10;right[row]=150;}Paint();}
static CrossingStatus Pass() {return Crossing_Repair(pixels,100,left,right,97);}
static void LocalCross() {
    Crossing_Reset();Open();CHECK(Pass().candidate);
    Open();auto result=Pass();CHECK(result.active && result.repaired_rows==16);
    CHECK(result.start_row==25 && result.end_row==40);
    for(int row=25;row<=40;++row) CHECK(left[row]==40 && right[row]==120);
    for(int row=41;row<97;++row) CHECK(left[row]==40 && right[row]==120);
    for(int i=0;i<3;++i){Road();Pass();}
    Open();Pass();Open();CHECK(Pass().active);
}
static void NegativeAndExit() {
    Crossing_Reset();Road();for(int row=25;row<=45;++row)left[row]=10;
    for(int row=50;row<=70;++row)right[row]=150;
    Paint();CHECK(!Pass().candidate);
    Crossing_Reset();for(int row=0;row<97;++row){left[row]=0;right[row]=std::max(20,159-row*2);}Paint();
    CHECK(!Pass().candidate);CHECK(!Pass().active);
    Crossing_Reset();for(int row=0;row<97;++row){left[row]=0;right[row]=159;}Paint();
    CHECK(!Pass().candidate);
    Crossing_Reset();Open();Pass();Open();Pass();
    for(int i=0;i<3;++i) Crossing_Repair(pixels,100,left,right,0);
    Open();CHECK(!Pass().active);
}
static void ClippedAndIsland() {
    Crossing_Reset();Road();Pass();
    for(int attempt=0;attempt<2;++attempt) {
        for(int row=0;row<97;++row){left[row]=55;right[row]=105;if(row<60){left[row]=0;right[row]=159;}}
        Paint();auto result=Pass();CHECK(result.candidate);if(attempt) CHECK(result.repaired_rows==60);
    }
    Crossing_Reset();Road();Pass();
    for(int row=0;row<97;++row){left[row]=55;right[row]=105;if(row<60){left[row]=0;right[row]=159;}}
    Paint();for(int row=25;row<=45;++row)for(int col=65;col<=95;++col)pixels[row][col]=0;
    CHECK(!Pass().candidate);
}
static void CurvedExit() {
    Crossing_Reset();
    for(int attempt=0;attempt<2;++attempt) {
        Open();
        for(int row=41;row<97;++row) {left[row]+=(row-40)/2;right[row]+=(row-40)/2;}
        Paint();const auto status=Pass();
        if(attempt) CHECK(status.active && status.end_row==40);
        for(int row=41;row<97;++row)
            CHECK(left[row]==40+(row-40)/2 && right[row]==120+(row-40)/2);
    }
    Crossing_Reset();
    for(int attempt=0;attempt<3;++attempt) {
        for(int row=0;row<97;++row) {
            left[row]=row<45 ? 0 : 40;
            right[row]=row<45 ? 159 : 120;
        }
        Paint();CHECK(!Pass().candidate); // 启动时只有白区、没有入口历史，不凭空编造方向
    }
}
static void ActualSearch() {
    Crossing_Reset();std::memset(g_VideoImageData,220,sizeof(g_VideoImageData));binary_threshold=100;
    for(int row=20;row<80;++row)for(int col=50;col<=110;++col)g_VideoImageData[row][col]=0;
    Search();calcTurningCenter();CHECK(mid_point_num>40);
    for(int i=25;i<70;++i) {
        CHECK(edge_r[i].y<50 || edge_l[i].y>110);
        CHECK(mid_points[i].y>=edge_l[i].y && mid_points[i].y<=edge_r[i].y);
    }
}
int main(){LocalCross();NegativeAndExit();ClippedAndIsland();CurvedExit();ActualSearch();
    std::puts("PASS: local cross repair, clipped entrance, exit preservation, consecutive crosses, negatives and real Search pairing");}
