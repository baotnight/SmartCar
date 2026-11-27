#pragma once
#include <fstream>
#include <string>
#include <vector>
namespace cv {
class Mat {
public:
    bool present=false;
    int rows=64,cols=64;
    bool empty() const {return !present;}
};
static constexpr int IMREAD_COLOR=1;
inline Mat imread(const std::string &path,int=1) {
    std::ifstream f(path,std::ios::binary);char first=0;f.get(first);
    Mat m;m.present=f.good() && first!='?';return m;
}
inline bool imencode(const char *,const Mat &,std::vector<unsigned char> &) {return true;}
}
