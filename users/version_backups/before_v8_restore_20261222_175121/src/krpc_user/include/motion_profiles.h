#pragma once
#include "robot_state.h"
namespace wrench_control {
inline Config activeProfile(const Config& verified,const RobotState& s,double distance,double torque_fraction=0){
    Config c=verified;
    // A short leg cannot reach even the conservative cruise speed before braking.
    // Select once by initial leg length so the profile stays stable on approach.
    const double rampDistance=.5*.18*.18*(1/c.acceleration+1/c.braking);
    const bool shortTrial=c.simulator_fast && distance<rampDistance;
    if(shortTrial||(!c.simulator_fast&&(!c.profile_verified||!c.boundary_verified))||!s.valid||s.confidence<.7||s.navigation_age>.15){
        c.speed=std::min(.18,c.speed);c.acceleration=std::min(.025,c.acceleration);c.braking=std::min(.015,c.braking);
    }
    // Braking keeps its hard reservation; acceleration gets the remaining budget.
    if(c.profile_verified)c.acceleration=std::min(c.acceleration,
        c.force*std::max(.05,1-std::max(0.0,std::min(1.0,torque_fraction)))/c.mass);
    return c;
}
inline const char* profileName(const Config& c){return c.speed>.2001?"fast":c.speed>.1801?"balanced_or_intermediate":"conservative";}
}
