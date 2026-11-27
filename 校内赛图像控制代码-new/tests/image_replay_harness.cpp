#include "image.h"
#include <cstdio>
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
int main() {
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY);
#endif
    Crossing_Reset();uint32_t id,threshold;
    while(std::fread(&id,4,1,stdin)==1) {
        if(std::fread(&threshold,4,1,stdin)!=1 ||
           std::fread(g_VideoImageData,1,sizeof(g_VideoImageData),stdin)!=sizeof(g_VideoImageData))return 2;
        binary_threshold=(uint8_t)threshold;Search();calcTurningCenter();
        std::printf("FRAME %u %d %d",id,turning_center,mid_point_num);
        for(int i=0;i<mid_point_num;++i)
            std::printf(" %d %d %d %d",mid_points[i].x,edge_l[i].y,edge_r[i].y,mid_points[i].y);
        const auto cross=Image_GetCrossingStatus();
        std::printf("\nCROSS %u %d %d %d %d %d\n",id,cross.candidate,cross.active,cross.repaired_rows,cross.start_row,cross.end_row);
        const auto obstacle=Image_GetObstacleStatus();
        std::printf("OBS %u %d %d %d %d %d\n",id,obstacle.candidate,obstacle.active,obstacle.blocked,obstacle.side,obstacle.repaired_rows);
    }
}
