#pragma once
#include "robot_state.h"
#include <string>
#include <vector>
namespace wrench_control {
struct Calibration {
    int schema=0,samples=0,validation_samples=0;
    bool verified=false,limits_verified=false,wrench_verified=false;
    double mass=0,mass_uncertainty=0,acceleration=0,braking=0,speed=0,delay=0,error=0;
    std::string source,validation;
    std::vector<double> directional_braking,directional_samples;
    bool valid()const{
        for(double x:{mass,mass_uncertainty,acceleration,braking,speed,delay,error})if(!std::isfinite(x))return false;
        if(directional_braking.size()!=12||directional_samples.size()!=12)return false;
        for(size_t i=0;i<12;++i)if(!std::isfinite(directional_braking[i])||directional_braking[i]<braking||
            !std::isfinite(directional_samples[i])||directional_samples[i]<20)return false;
        return schema==1&&verified&&limits_verified&&wrench_verified&&samples>=100&&validation_samples>=50&&
            !source.empty()&&!validation.empty()&&source!=validation&&mass>=2&&mass<=6&&mass_uncertainty>=0&&
            mass_uncertainty<=.2*mass&&acceleration>0&&braking>0&&speed>0&&speed<=.22&&delay>=.05&&delay<=1&&
            error>=0&&error<=.005&&(mass+mass_uncertainty)*acceleration<=.12&&(mass+mass_uncertainty)*braking<=.12;
    }
};
}
