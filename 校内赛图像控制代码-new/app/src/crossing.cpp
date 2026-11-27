#include "crossing.h"
#include "board_config.h"
#include <algorithm>
#include <cmath>

namespace {
int hits = 0, clear_frames = 0, age = 0;
bool active = false;
bool previous_entrance_valid = false;
float previous_entrance_center = 80, previous_entrance_width = 160;
struct Line { float slope, intercept; };
Line Fit(const int *values, int first, int last)
{
    float sx=0, sy=0, sxx=0, sxy=0;
    const int n=last-first+1;
    for(int row=first; row<=last; ++row) {
        sx+=row; sy+=values[row]; sxx+=row*row; sxy+=row*values[row];
    }
    const float den=n*sxx-sx*sx;
    const float k=den>0 ? (n*sxy-sx*sy)/den : 0;
    return {k,(sy-k*sx)/n};
}
float At(Line line, int row) { return line.slope*row+line.intercept; }
bool CorridorWhite(const uint8_t *pixels, uint8_t threshold, int left, int right)
{
    if(left<0 || right>=160 || right-left<10) return false;
    int white=0;
    for(int x=left; x<=right; ++x) if(pixels[x]>threshold) ++white;
    return white*100 >= (right-left+1)*90;
}
}
void Crossing_Reset() {
    hits=clear_frames=age=0; active=false;previous_entrance_valid=false;
    previous_entrance_center=80;previous_entrance_width=160;
}

CrossingStatus Crossing_Repair(const uint8_t image[97][160], uint8_t threshold,
                               int *left, int *right, int count)
{
    CrossingStatus result;
    if(!image || !left || !right || count<10 || count>97) {
        if(++clear_frames>=3) {active=false;age=hits=0;}
        return result;
    }
    int begin=-1, end=-1;
    Line model_l{},model_r{};
    // 近景一侧仍可见时缓存入口，进入十字中央后不把0/159误当成真实边界。
    for(int row=0;row<std::min(20,count-4);++row) {
        if(left[row]<=1 && right[row]>=158) continue;
        bool stable=true;
        for(int r=row+1;r<=row+3;++r)
            if(std::abs(left[r]-left[r-1])>4 || std::abs(right[r]-right[r-1])>4) stable=false;
        if(!stable || right[row]-left[row]<35) continue;
        const Line l=Fit(left,row,row+3),r=Fit(right,row,row+3);
        const float c=(At(l,0)+At(r,0))*0.5f;
        if(c<15 || c>145) continue;
        previous_entrance_center=c;
        previous_entrance_width=std::max(50.0f,std::min(180.0f,At(r,0)-At(l,0)));
        previous_entrance_valid=true;break;
    }
    // 实车ROI较窄，十字时常有一侧提前出画。此时要求大面积整行白区
    // 和同一路向的可靠出口同时存在，而不是仅凭单边贴画面就拉直。
    for(int first=0;first<count && begin<0;) {
        if(left[first]>1 || right[first]<158) {++first;continue;}
        int last=first;
        while(last+1<count && left[last+1]<=1 && right[last+1]>=158) ++last;
        const int next=last+1;
        if(last-first+1>=5 && last>=32 && previous_entrance_valid) {
            for(int exit=next;exit<std::min(count-3,next+20);++exit) {
                bool reliable=true;
                for(int y=exit;y<exit+3;++y) {
                    if(left[y]<2 || right[y]>157 || right[y]-left[y]<15 || right[y]-left[y]>110)
                        reliable=false;
                    if(y>exit && (std::abs(left[y]-left[y-1])>5 || std::abs(right[y]-right[y-1])>5))
                        reliable=false;
                }
                if(!reliable || exit-first>CROSSING_MAX_BRIDGE_ROWS) continue;
                const int entry_row=first>0 ? first-1 : 0;
                const float entry_c=first>0 ? (left[entry_row]+right[entry_row])*0.5f : previous_entrance_center;
                const float entry_w=first>0 ? right[entry_row]-left[entry_row] : previous_entrance_width;
                const float exit_c=(left[exit]+right[exit])*0.5f;
                const float exit_w=right[exit]-left[exit];
                // 只连接进入方向附近的出口；横向支路不构成直穿出口。
                if(std::fabs(exit_c-entry_c)>35 || exit-entry_row<3) continue;
                const float lc=entry_c-entry_w*0.5f, rc=entry_c+entry_w*0.5f;
                const float k_l=(left[exit]-lc)/(exit-entry_row), k_r=(right[exit]-rc)/(exit-entry_row);
                const Line l{k_l,lc-k_l*entry_row},r{k_r,rc-k_r*entry_row};
                bool corridor=true;
                for(int y=first;y<exit;++y) {
                    const int lo=std::max(0,(int)std::lround(At(l,y)));
                    const int hi=std::min(159,(int)std::lround(At(r,y)));
                    if(!CorridorWhite(image[y],threshold,lo,hi)) {corridor=false;break;}
                }
                if(!corridor || exit_w<12) continue;
                begin=first;end=exit-1;model_l=l;model_r=r;break;
            }
        }
        first=next;
    }
    for(int row=6; begin<0 && row<count-2; ++row) {
        // 同一高度、同一白块同时向两侧外扩，排除左右不同位置的弯道拐点。
        if(left[row-2]-left[row]<CROSSING_CORNER_JUMP ||
           right[row]-right[row-2]<CROSSING_CORNER_JUMP) continue;
        const int fit_first=std::max(0,row-8), fit_last=row-2;
        if(fit_last-fit_first<3) continue;
        bool reliable=true;
        for(int r=fit_first;r<=fit_last;++r)
            if(left[r]<2 || right[r]>157 || right[r]-left[r]<14) reliable=false;
        if(!reliable) continue;
        const Line l=Fit(left,fit_first,fit_last), r=Fit(right,fit_first,fit_last);
        if(std::fabs(l.slope)>2.5f || std::fabs(r.slope)>2.5f) continue;
        int last=row-1;
        for(int y=row; y<count && y<row+CROSSING_MAX_BRIDGE_ROWS; ++y) {
            const float expected_l=At(l,y), expected_r=At(r,y);
            const float width=expected_r-expected_l;
            if(width<12 || width>155) break;
            // 观察到正常出口边界就结束补线，不覆盖十字之后的真实弯道。
            const bool widened=left[y]<expected_l-5 && right[y]>expected_r+5;
            const int lo=std::max(0,(int)std::lround(expected_l));
            const int hi=std::min(159,(int)std::lround(expected_r));
            if(!widened || !CorridorWhite(image[y],threshold,lo,hi)) break;
            last=y;
        }
        if(last-row+1<3) continue;
        begin=row;end=last;model_l=l;model_r=r;break;
    }
    result.candidate=begin>=0;
    hits=result.candidate ? std::min(hits+1,3) : 0;
    clear_frames=result.candidate ? 0 : std::min(clear_frames+1,3);
    if(hits>=2 && age<CROSSING_MAX_ACTIVE_FRAMES) active=true;
    if(active) ++age;
    if(clear_frames>=3) {active=false;age=0;}
    if(age>=CROSSING_MAX_ACTIVE_FRAMES) active=false;
    result.active=active;
    if(!result.candidate || !active) return result;
    result.start_row=begin;result.end_row=end;
    for(int row=begin;row<=end;++row) {
        left[row]=std::max(0,std::min(159,(int)std::lround(At(model_l,row))));
        right[row]=std::max(0,std::min(159,(int)std::lround(At(model_r,row))));
        ++result.repaired_rows;
    }
    return result;
}
