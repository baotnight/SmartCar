#include "model.h"
#include "lq_ncnn.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <filesystem>
#include <cmath>
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
int main() {
    CHECK(Model_Init()==-1 && fake_model::loads==0);
    {std::ofstream f("model.ncnn.param");f<<"test parameter";}
    CHECK(Model_Init()==-1 && fake_model::loads==0);
    {std::ofstream f("model.ncnn.bin");}
    CHECK(Model_Init()==-1 && fake_model::loads==0); // 空权重同样不能启动。
    {std::ofstream f("model.ncnn.bin");f<<"test weights";}
    CHECK(Model_Init()==-1 && fake_model::loads==1);
    fake_model::load=true;CHECK(Model_Init()==0);
    CHECK(fake_model::width==64 && fake_model::height==64);
    CHECK(std::fabs(fake_model::norm-1/(255*.229f))<1e-7f);
    CHECK(!Model_ImagesReady());std::filesystem::create_directory("model_image_receive");
    for(int i=1;i<=2;++i) {
        std::ofstream f("model_image_receive/model_image_"+std::to_string(i)+".jpg",std::ios::binary);
        f<<std::string(100,'J');
    }
    CHECK(Model_ImagesReady());auto r=Model_InferTask(9,1);
    CHECK(r.ok && r.category==1 && r.image_index==1 && r.run==9);
    CHECK(std::strcmp(Model_CategoryName(1),"物资")==0);
    fake_model::label="2";CHECK(Model_Infer(2)==2);
    fake_model::label="garbage";CHECK(!Model_InferTask(9,1).ok);
    fake_model::label="9";CHECK(!Model_InferTask(9,1).ok);
    CHECK(!Model_InferTask(9,0).ok && !Model_InferTask(9,3).ok);
    const auto assets=std::filesystem::current_path();
    CHECK(std::filesystem::path(fake_model::param_path)==assets/"model.ncnn.param");
    std::filesystem::create_directory("another_working_directory");
    std::filesystem::current_path("another_working_directory");
    CHECK(Model_ImagesReady());fake_model::label="0";CHECK(Model_InferTask(9,1).ok);
    std::filesystem::current_path(assets);
    std::filesystem::remove("model_image_receive/model_image_2.jpg");CHECK(!Model_ImagesReady());
    CHECK(!Model_InferTask(9,2).ok);
    std::puts("PASS: model preflight, absolute asset paths, working-directory independence and inference errors");
}
