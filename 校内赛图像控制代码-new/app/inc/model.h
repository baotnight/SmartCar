#ifndef APP_MODEL_H
#define APP_MODEL_H
#include "board_config.h"

struct ModelResult {
    unsigned run=0, ring=0;
    int image_index=0, category=-1;
    float confidence=0;
    bool ok=false;
    unsigned elapsed_ms=0;
};
// 兼容官方Model_Init/Model_Infer接口；类别固定0武器、1物资、2交通工具。
int Model_Init();
int Model_Infer(int index);
bool Model_ImagesReady();
ModelResult Model_InferTask(unsigned run,unsigned ring);
const char *Model_CategoryName(int category);
#endif
