#include "obstacle.h"
#include "board_config.h"
#include <algorithm>
#include <array>
#include <cmath>

static ObstacleStatus g_previous;
static int g_hits=0,g_clear=0;
void Obstacle_Reset() {g_previous=ObstacleStatus{};g_hits=g_clear=0;}

ObstacleStatus Obstacle_Update(const uint8_t image[97][160],uint8_t threshold,int *left,int *right,int count)
{
#if OBSTACLE_AVOID_ENABLE
    if(!image || !left || !right || count<10) {Obstacle_Reset();return g_previous;}
    std::array<uint8_t,97*160> visited{};
    std::array<uint16_t,97*160> queue{};
    ObstacleStatus detected;int best_area=0,reference_l=0,reference_r=159;
    // 背景与图像边界相连；只寻找赛道内部、实心且有足够尺寸的黑块。
    for(int r=0;r<97;++r) for(int c=0;c<160;++c) {
        const int first=r*160+c;
        if(visited[first] || image[r][c]>threshold) continue;
        int head=0,tail=1,area=0,minr=r,maxr=r,minc=c,maxc=c;
        bool touches=false;queue[0]=(uint16_t)first;visited[first]=1;
        while(head<tail) {
            const int p=queue[head++],y=p/160,x=p%160;++area;
            minr=std::min(minr,y);maxr=std::max(maxr,y);minc=std::min(minc,x);maxc=std::max(maxc,x);
            touches=touches || x==0 || x==159 || y==0 || y==96;
            const int dy[]={-1,1,0,0},dx[]={0,0,-1,1};
            for(int k=0;k<4;++k) {
                const int ny=y+dy[k],nx=x+dx[k];
                if(ny<0 || ny>=97 || nx<0 || nx>=160) continue;
                const int next=ny*160+nx;
                if(!visited[next] && image[ny][nx]<=threshold) {
                    visited[next]=1;queue[tail++]=(uint16_t)next;
                }
            }
        }
        const int width=maxc-minc+1,height=maxr-minr+1;
        // 圆环为空心，斑马线为窄条；不会仅凭“看到黑色”就触发避障。
        if(touches || minr<12 || maxr>82 || width<10 || width>75 || height<6 || height>65 ||
           area<OBSTACLE_MIN_AREA || area*100<width*height*65 || width>height*5) continue;
        const int reference=minr-4;
        if(reference>=count) continue;
        const int lane_l=left[reference],lane_r=right[reference],lane_width=lane_r-lane_l+1;
        if(lane_width<35 || minc<=lane_l+2 || maxc>=lane_r-2 || width*100<lane_width*10) continue;
        if(area<=best_area) continue;
        const int free_l=minc-lane_l-OBSTACLE_MARGIN_PX,free_r=lane_r-maxc-OBSTACLE_MARGIN_PX;
        detected=ObstacleStatus{};detected.candidate=true;
        detected.left=minc;detected.right=maxc;detected.near_row=minr;detected.far_row=maxr;
        detected.side=free_l>=free_r ? -1 : 1;
        // 锁定同一侧，避免连续帧在两个白色通道之间摇摆。
        if(g_previous.active && g_previous.side && std::abs(minc-g_previous.left)<25 &&
           (g_previous.side<0 ? free_l : free_r)>=lane_width*.4f) detected.side=g_previous.side;
        detected.blocked=std::max(free_l,free_r)<lane_width*.4f;
        reference_l=lane_l;reference_r=lane_r;best_area=area;
    }
    if(!detected.candidate) {
        g_hits=0;
        if(++g_clear>=OBSTACLE_CLEAR_FRAMES) g_previous=ObstacleStatus{};
        ObstacleStatus held=g_previous;held.candidate=false;held.repaired_rows=0;return held;
    }
    const bool same=g_previous.candidate && std::abs(detected.left-g_previous.left)<25 &&
                    std::abs(detected.near_row-g_previous.near_row)<25;
    g_hits=same ? g_hits+1 : 1;g_clear=0;
    detected.active=g_hits>=OBSTACLE_CONFIRM_FRAMES || (same && g_previous.active);
    if(detected.active && !detected.blocked) {
        const int begin=std::max(3,detected.near_row-16),end=std::min(count-1,detected.far_row+8);
        const int seed=detected.side<0 ? (reference_l+detected.left-OBSTACLE_MARGIN_PX)/2 :
                                      (reference_r+detected.right+OBSTACLE_MARGIN_PX)/2;
        for(int row=begin;row<=end;++row) {
            int col=std::max(0,std::min(159,seed));
            const int direction=detected.side<0 ? -1 : 1;
            while(col>=0 && col<160 && image[row][col]<=threshold) col+=direction;
            if(col<0 || col>=160) continue;
            int l=col,rr=col;
            while(l>0 && image[row][l-1]>threshold) --l;
            while(rr<159 && image[row][rr+1]>threshold) ++rr;
            float blend=1;
            if(row<detected.near_row) blend=float(row-begin+1)/(detected.near_row-begin+1);
            if(row>detected.far_row) blend=float(end-row+1)/(end-detected.far_row+1);
            // 在前后方连续偏移；黑块所在行只使用选定一侧的真实白色通道。
            if(detected.side<0) rr=std::min(rr,(int)std::lround(rr*(1-blend)+(detected.left-OBSTACLE_MARGIN_PX)*blend));
            else l=std::max(l,(int)std::lround(l*(1-blend)+(detected.right+OBSTACLE_MARGIN_PX)*blend));
            if(rr-l<8) continue;
            left[row]=l;right[row]=rr;++detected.repaired_rows;
        }
    }
    g_previous=detected;return detected;
#else
    return ObstacleStatus{};
#endif
}
