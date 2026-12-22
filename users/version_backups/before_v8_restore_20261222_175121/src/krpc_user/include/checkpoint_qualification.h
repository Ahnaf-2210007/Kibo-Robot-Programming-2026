#pragma once
#include <array>
#include <algorithm>
#include <cmath>
namespace wrench_control {
struct Qualification {
    std::array<const char*,11> names{{"stale_estimator","position","centering","roll","attitude","roll_conditioning",
        "linear_velocity","angular_velocity","predicted_position","predicted_centering","predicted_roll"}};
    std::array<double,11> margins{};
    void set(unsigned i,double error,double limit){margins[i]=std::isfinite(error)&&limit>0?(limit-error)/limit:-1;}
    const char* reason()const{for(unsigned i=0;i<margins.size();++i)if(margins[i]<0)return names[i];return "ok";}
    bool valid()const{return minimum()>=0;}
    double minimum()const{return *std::min_element(margins.begin(),margins.end());}
};
}
