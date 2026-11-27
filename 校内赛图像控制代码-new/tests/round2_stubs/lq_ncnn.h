#pragma once
#include <opencv2/opencv.hpp>
#include <string>
namespace fake_model {
inline bool load=false;
inline int width=0,height=0;
inline float norm=0;
inline std::string label="1";
inline int loads=0;
inline std::string param_path,bin_path;
}
class LQ_NCNN {
public:
    void SetInputSize(int w,int h) {fake_model::width=w;fake_model::height=h;}
    void SetNormalize(const float *,const float *norm) {fake_model::norm=norm[0];}
    bool LoadModel(const char *param,const char *bin) {
        ++fake_model::loads;fake_model::param_path=param;fake_model::bin_path=bin;return fake_model::load;
    }
    std::string Infer(const cv::Mat &,float &confidence) {confidence=.9f;return fake_model::label;}
};
