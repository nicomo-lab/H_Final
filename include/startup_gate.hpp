
#pragma once
#include "lane_vision.hpp"
namespace lanevision {
class StartupGate {
    int count_=0;
    double near_=0,far_=0;
public:
    bool observe(const Result& r,bool fresh) {
        if(!fresh || !r.valid || r.inferred || r.curve_recovery) {count_=0;return false;}
        if(count_ && (std::abs(r.near_center-near_)>12 || std::abs(r.far_center-far_)>20)) count_=0;
        near_=r.near_center;far_=r.far_center;
        count_=std::min(5,count_+1);
        return count_>=5;
    }
    int count() const{return count_;}
};
}
