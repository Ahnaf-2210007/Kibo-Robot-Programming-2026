#pragma once
#include "robot_state.h"
namespace wrench_control {
struct StoppingResult {
    double safe_speed=0,reference_speed=0,required_force=0,reserved_force=0,stopping_distance=0;
    bool active=false,feasible=true;
};
inline StoppingResult stoppingEnvelope(double distance,double closing,double position_uncertainty,
        double velocity_uncertainty,double delay,double braking,double margin,double mass,double force){
    StoppingResult r;
    for(double x:{distance,closing,position_uncertainty,velocity_uncertainty,delay,braking,margin,mass,force})
        if(!std::isfinite(x))throw std::runtime_error("Nonfinite stopping input");
    if(braking<=0||mass<=0||force<=0||delay<0)throw std::runtime_error("Invalid stopping capability");
    const double available=std::max(0.0,distance-margin-position_uncertainty);
    const double speed=std::max(0.0,closing)+std::max(0.0,velocity_uncertainty);
    r.safe_speed=std::max(0.0,std::sqrt(braking*braking*delay*delay+2*braking*available)-braking*delay);
    r.reference_speed=std::max(0.0,r.safe_speed-std::max(0.0,velocity_uncertainty));
    r.stopping_distance=speed*delay+speed*speed/(2*braking)+margin+position_uncertainty;
    r.active=closing>1e-6&&speed>r.safe_speed;
    if(!r.active)return r;
    double remaining=available-speed*delay;
    r.required_force=remaining>1e-8?mass*std::max(braking,speed*speed/(2*remaining)):force;
    r.feasible=remaining>1e-8&&r.required_force<=force;
    // At near-zero measured motion use bounded damping instead of a full-force
    // reversal driven only by uncertainty. Keep infeasibility visible separately.
    r.reserved_force=std::min(force,r.required_force);
    if(closing<=.005)r.reserved_force=std::min(r.reserved_force,mass*closing/.20);
    return r;
}
}
