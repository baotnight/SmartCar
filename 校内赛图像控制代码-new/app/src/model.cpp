#include "model.h"
#if ROUND2_MODEL_ENABLE
#include "lq_ncnn.h"
#include <chrono>
#include <fstream>
#include <mutex>
#include <cstdlib>
#include <cmath>
#include <unistd.h>

static LQ_NCNN g_model;
static bool g_ready=false;
static std::mutex g_infer_mutex;
static std::string g_asset_directory;

static bool AbsolutePath(const std::string &path)
{return !path.empty() && (path[0]=='/' || (path.size()>1 && path[1]==':'));}
static std::string WorkingDirectory()
{
    char buffer[4096];
    return getcwd(buffer,sizeof(buffer)) ? std::string(buffer) : std::string(".");
}
static std::string AssetDirectory()
{
    const char *override_dir=std::getenv("CAR_ASSET_DIR");
    if(override_dir && *override_dir) {
        const std::string path=override_dir;
        return AbsolutePath(path) ? path : WorkingDirectory()+"/"+path;
    }
#if defined(__linux__)
    char buffer[4096];
    const ssize_t length=readlink("/proc/self/exe",buffer,sizeof(buffer)-1);
    if(length>0 && (size_t)length<sizeof(buffer)-1) {
        const std::string executable(buffer,(size_t)length);
        const auto slash=executable.find_last_of('/');
        if(slash!=std::string::npos) return slash==0 ? "/" : executable.substr(0,slash);
    }
#endif
    return WorkingDirectory();
}
static std::string AssetPath(const std::string &path)
{return AbsolutePath(path) ? path : g_asset_directory+"/"+path;}
static bool ReadableModel(const std::string &path)
{
    std::ifstream file(path,std::ios::binary|std::ios::ate);
    if(file && file.tellg()>0) return true;
    printf("[Model] missing, unreadable or empty model file: %s\n",path.c_str());
    return false;
}
const char *Model_CategoryName(int category)
{
    const char *names[]={"武器","物资","交通工具"};
    return category>=0 && category<3 ? names[category] : "识别失败";
}
static std::string ImagePath(int index)
{return AssetPath(std::string(MODEL_IMAGE_PATH)+std::to_string(index)+".jpg");}
int Model_Init()
{
    if(g_ready) return 0;
    g_asset_directory=AssetDirectory();
    const std::string param=AssetPath(MODEL_NCNN_PARAM_PATH),bin=AssetPath(MODEL_NCNN_BIN_PATH);
    printf("[Model] asset_dir=%s\n",g_asset_directory.c_str());
    const bool param_ready=ReadableModel(param),bin_ready=ReadableModel(bin);
    if(!param_ready || !bin_ready) {
        printf("[Model] upload BOTH model.ncnn.param and model.ncnn.bin to asset_dir, "
               "or set CAR_ASSET_DIR to their directory\n");
        return -1;
    }
    g_model.SetInputSize(MODEL_IMAGE_WIDTH,MODEL_IMAGE_HEIGHT);
    const float mean[]={123.675f,116.28f,103.53f};
    const float norm[]={1.0f/(255*.229f),1.0f/(255*.224f),1.0f/(255*.225f)};
    g_model.SetNormalize(mean,norm);
    g_ready=g_model.LoadModel(param.c_str(),bin.c_str());
    return g_ready ? 0 : -1;
}
bool Model_ImagesReady()
{
    // 接收程序在赛前写入图片；解码检查避免空文件/未写完的JPEG允许发车。
    for(int i=1;i<=ROUND2_MODEL_TASK_COUNT;++i) {
        std::ifstream file(ImagePath(i),std::ios::binary|std::ios::ate);
        if(!file || file.tellg()<64 || cv::imread(ImagePath(i),cv::IMREAD_COLOR).empty()) return false;
    }
    return g_ready;
}
ModelResult Model_InferTask(unsigned run,unsigned ring)
{
    ModelResult result;result.run=run;result.ring=ring;result.image_index=(int)ring;
    const auto started=std::chrono::steady_clock::now();
    if(!g_ready || ring<1 || ring>ROUND2_MODEL_TASK_COUNT) return result;
    std::lock_guard<std::mutex> lock(g_infer_mutex);
    try {
        cv::Mat image=cv::imread(ImagePath((int)ring),cv::IMREAD_COLOR);
        if(image.empty()) return result;
        std::string label=g_model.Infer(image,result.confidence);
        char *end=nullptr;const long category=strtol(label.c_str(),&end,10);
        result.ok=!label.empty() && end && !*end && category>=0 && category<3 &&
            std::isfinite(result.confidence) && result.confidence>0;
        if(result.ok) result.category=(int)category;
    } catch(const std::exception &error) {
        printf("[Model] inference error: %s\n",error.what());
    }
    result.elapsed_ms=(unsigned)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now()-started).count();
    return result;
}
int Model_Infer(int index)
{return Model_InferTask(0,(unsigned)index).category;}
#endif
